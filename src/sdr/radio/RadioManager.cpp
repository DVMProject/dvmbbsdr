// SPDX-License-Identifier: GPL-2.0-only
/*
 * Digital Voice Modem - Baseband SDR RF Runtime
 * GPLv2 Open Source. Use is subject to license terms.
 * DO NOT ALTER OR REMOVE COPYRIGHT NOTICES OR THIS FILE HEADER.
 *
 * Copyright (C) 2026 Bryan Biedenkapp, N2PLL
 */
#include "radio/RadioManager.h"

#include "common/Log.h"

#include <gnuradio/blocks/add_blk.h>
#include <gnuradio/blocks/multiply_const.h>
#include <gnuradio/blocks/rotator_cc.h>
#include <gnuradio/filter/firdes.h>
#include <gnuradio/filter/freq_xlating_fir_filter.h>
#include <gnuradio/filter/rational_resampler.h>
#include <gnuradio/io_signature.h>
#include <gnuradio/sync_block.h>
#include <gnuradio/top_block.h>

#include <SoapySDR/Device.hpp>
#include <SoapySDR/Logger.hpp>
#include <memory>
#include <utility>

#if defined(HAS_GNURADIO_ZEROMQ)
#include <zmq.h>
#endif

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <numeric>
#include <sstream>

#include <osmosdr/sink.h>
#include <osmosdr/source.h>

using namespace radio;

// ---------------------------------------------------------------------------
//  Constants
// ---------------------------------------------------------------------------

#define MAX_CHANNEL_RX_QUEUE_BYTES 96000U
#define MAX_CHANNEL_TX_QUEUE_BYTES 96000U
#define RX_POP_BURST_SAMPLES 480U
#define STATUS_PUBLISH_INTERVAL_MS 500U
#define DIAGNOSTICS_LOG_INTERVAL_MS 5000U

#define MODEM_SAMPLE_RATE 24000.0
#define CHANNELIZER_TARGET_RATE 96000.0
#define RX_DISCRIMINATOR_INPUT_RATE MODEM_SAMPLE_RATE
#define RX_DISCRIMINATOR_DECIMATION 1U

#define C4FM_DEVIATION_HZ 2880.0
#define RX_CHANNEL_LPF_CUTOFF_HZ 14400.0
#define RX_CHANNEL_LPF_TRANSITION_HZ 2880.0
#define RX_DISCRIMINATOR_TARGET_PEAK 1152.0f
#define RX_DISCRIMINATOR_DC_ALPHA 0.0005f
#define RX_RSSI_SCALE 100000000.0f
#define RX_DISCRIMINATOR_BASELINE 1.5f  // Bridge-only gain trim for I/Q discriminator drive into modem RX path

#define AFC_UPDATE_SAMPLES 38400U
#define AFC_DEADBAND_HZ 50.0
#define AFC_CARRIER_MIN_RSSI 2000.0f

#define TX_FM_DEVIATION 550000

#define CONTROL_DELAY_SAMPLES 96U

#define CHANNEL_MARK_NONE 0x00U

#define IQ_TAP_WIDEBAND_TOPIC "wb-iq"
#define IQ_TAP_MODEM_TOPIC_PREFIX "modem-iq-"

#define RADIO_STATUS_TOPIC_FIXED "radio-state"

// ---------------------------------------------------------------------------
//  Struct Definitions and helpers
// ---------------------------------------------------------------------------

/* Struct defining a batch of retune operations to be performed during periodic status updates */

struct radio::RetuneBatch {
    std::vector<std::pair<osmosdr::source::sptr, double>> sources;
    std::vector<std::pair<osmosdr::sink::sptr, double>> sinks;
    std::vector<std::pair<gr::filter::freq_xlating_fir_filter_ccf::sptr, double>> xlates;
    std::vector<std::pair<gr::blocks::rotator_cc::sptr, double>> rotators;
};

/**
 * @brief Apply the individual frequency tunes inside of a retune batch
 */
static void runRetuneBatch(const RetuneBatch& batch)
{
    for (const auto& source : batch.sources)    source.first->set_center_freq(source.second);
    for (const auto& sink : batch.sinks)    sink.first->set_center_freq(sink.second);
    for (const auto& xlate : batch.xlates)   xlate.first->set_center_freq(xlate.second);
    for (const auto& rotator : batch.rotators) rotator.first->set_phase_inc(rotator.second);
}

// ---------------------------------------------------------------------------
//  Global Functions
// ---------------------------------------------------------------------------

/**
 * @brief Parses a boolean canTx parameter from the device args string, defaulting to true if not specified.
 * @param args Device args string.
 * @return bool Parsed canTx value.
 */
bool parseCanTx(const std::string& args)
{
    if (args.find("canTx=false") != std::string::npos)
        return false;

    if (args.find("canTx=true") != std::string::npos)
        return true;

    if (args.find("driver=rtl") != std::string::npos)
        return false;

    return true;
}

/**
 * @brief Helper to apply a frequency offset in Hz to a base frequency, ensuring that the result is clamped to the valid range of 1 Hz to 4.294967295 GHz.
 * This is used to calculate the adjusted center frequency for an SDR device based on a configured offset, while ensuring that the resulting frequency is valid for the hardware.
 * @param baseHz Base frequency in Hz to which the offset should be applied.
 * @param offsetHz Frequency offset in Hz to apply to the base frequency. This can be positive or negative.
 * @return uint32_t Adjusted frequency in Hz after applying the offset, clamped to the range of 1 Hz to 4.294967295 GHz.
 */
uint32_t applyCenterOffsetHz(uint64_t baseHz, int32_t offsetHz)
{
    int64_t adjusted = static_cast<int64_t>(baseHz) + static_cast<int64_t>(offsetHz);
    if (adjusted < 1LL)
        adjusted = 1LL;

    if (adjusted > static_cast<int64_t>(std::numeric_limits<uint32_t>::max()))
        adjusted = static_cast<int64_t>(std::numeric_limits<uint32_t>::max());

    return static_cast<uint32_t>(adjusted);
}

/**
 * @brief Keeps the current LO center while every active channel still fits inside the usable span,
 * otherwise re-centers on the channel midpoint.
 * @param current Current center frequency in Hz
 * @param minHz minimum tunable frequency in Hz
 * @param maxHz maximum tunable frequency in Hz
 * @param offsetHz frequency offset in Hz to apply to the base frequency calculated
 * @param sampleRate samplerate in Hz, used to calculate nyquist boundaries
 */
uint32_t chooseCenter(uint32_t current, uint32_t minHz, uint32_t maxHz, int32_t offsetHz, double sampleRate)
{
    const double halfSpan = sampleRate * 0.4;   // leaves a 10% guard at each Nyquist edge
    if (current > 0U &&
        static_cast<double>(minHz) >= static_cast<double>(current) - halfSpan &&
        static_cast<double>(maxHz) <= static_cast<double>(current) + halfSpan)
        return current;

    const uint64_t mid = (static_cast<uint64_t>(minHz) + static_cast<uint64_t>(maxHz)) / 2ULL;
    return applyCenterOffsetHz(mid, offsetHz);
}

/**
 * @brief Helper to generate a ZeroMQ topic string for modem IQ taps based on the modem ID. This function constructs a 
 * topic string by concatenating a fixed prefix with the modem ID, which can be used for publishing IQ samples from 
 * specific modem channels to a ZeroMQ PUB socket.
 * @param modemId Modem ID for which to generate the topic string.
 * @return std::string Generated ZeroMQ topic string for the specified modem ID.
 */

std::string modemIqTapTopic(uint8_t modemId)
{
    return std::string(IQ_TAP_MODEM_TOPIC_PREFIX) + std::to_string(static_cast<unsigned>(modemId));
}

#if defined(HAS_GNURADIO_ZEROMQ)
std::mutex g_iqTapPubLock;
void* g_iqTapPubContext = nullptr;
void* g_iqTapPubSocket = nullptr;
std::string g_iqTapPubAddress;

/**
 * @brief Helper to start the IQ tap publisher. This function initializes a ZeroMQ PUB socket bound to the specified address, 
 * which can be used to publish IQ samples for monitoring or debugging purposes. If the publisher is already running with the 
 * same address, it does nothing. If a different address is specified, it restarts the publisher with the new address.
 * @param address ZeroMQ address to which the PUB socket should be bound (e.g., "tcp://127.0.0.1:5555").
 * @return bool True if the publisher was started successfully or is already running with the specified address, false otherwise.
 */
bool startIqTapPublisher(const std::string& address)
{
    std::lock_guard<std::mutex> lock(g_iqTapPubLock);

    if (address.empty())
        return false;

    if (g_iqTapPubSocket != nullptr && g_iqTapPubAddress == address)
        return true;

    if (g_iqTapPubSocket != nullptr) {
        ::zmq_close(g_iqTapPubSocket);
        g_iqTapPubSocket = nullptr;
    }

    if (g_iqTapPubContext != nullptr) {
        ::zmq_ctx_term(g_iqTapPubContext);
        g_iqTapPubContext = nullptr;
    }

    g_iqTapPubContext = ::zmq_ctx_new();
    if (g_iqTapPubContext == nullptr)
        return false;

    g_iqTapPubSocket = ::zmq_socket(g_iqTapPubContext, ZMQ_PUB);
    if (g_iqTapPubSocket == nullptr) {
        ::zmq_ctx_term(g_iqTapPubContext);
        g_iqTapPubContext = nullptr;
        return false;
    }

    const int sndHwm = 16;
    const int linger = 0;
    (void)::zmq_setsockopt(g_iqTapPubSocket, ZMQ_SNDHWM, &sndHwm, sizeof(sndHwm));
    (void)::zmq_setsockopt(g_iqTapPubSocket, ZMQ_LINGER, &linger, sizeof(linger));

    if (::zmq_bind(g_iqTapPubSocket, address.c_str()) != 0) {
        ::zmq_close(g_iqTapPubSocket);
        g_iqTapPubSocket = nullptr;
        ::zmq_ctx_term(g_iqTapPubContext);
        g_iqTapPubContext = nullptr;
        return false;
    }

    g_iqTapPubAddress = address;
    return true;
}

/**
 * @brief Helper to stop the IQ tap publisher. This function closes the ZeroMQ PUB socket and terminates the context, 
 * effectively stopping the publisher and releasing all associated resources. It also clears the stored address to 
 * indicate that the publisher is no longer running.
 */
void stopIqTapPublisher()
{
    std::lock_guard<std::mutex> lock(g_iqTapPubLock);

    if (g_iqTapPubSocket != nullptr) {
        ::zmq_close(g_iqTapPubSocket);
        g_iqTapPubSocket = nullptr;
    }

    if (g_iqTapPubContext != nullptr) {
        ::zmq_ctx_term(g_iqTapPubContext);
        g_iqTapPubContext = nullptr;
    }

    g_iqTapPubAddress.clear();
}

/**
 * @brief Helper to publish IQ samples to the IQ tap publisher. This function sends a multipart ZeroMQ message containing the topic and the IQ samples,
 * allowing for real-time monitoring of the IQ data from the SDR. The first part of the message is the topic string, and the second part is the raw IQ sample data.
 * The function checks if the publisher is running and if the input parameters are valid before attempting to send the message.
 * @param topic ZeroMQ topic string to which the IQ samples should be published (e.g., "modem-iq-1").
 * @param samples Buffer containing the complex IQ samples to publish.
 * @param sampleCount Number of IQ samples in the buffer to publish.
 */
void publishIqTapSamples(const std::string& topic, const gr_complex* samples, size_t sampleCount)
{
    if (topic.empty() || samples == nullptr || sampleCount == 0U)
        return;

    std::lock_guard<std::mutex> lock(g_iqTapPubLock);
    if (g_iqTapPubSocket == nullptr)
        return;

    const int flags = ZMQ_DONTWAIT;
    if (::zmq_send(g_iqTapPubSocket, topic.data(), topic.size(), ZMQ_SNDMORE | flags) < 0)
        return;

    (void)::zmq_send(g_iqTapPubSocket, samples, sampleCount * sizeof(gr_complex), flags);
}
#endif

/**
 * @brief Safely computes a phase increment for a given frequency and sample rate, returning 0.0 for non-positive 
 * sample rates.
 * @param frequencyHz Frequency in Hz for which to compute the phase increment.
 * @param sampleRate Sample rate in samples per second.
 * @return double Phase increment in radians per sample, or 0.0 if the sample
 */
double safePhaseInc(double frequencyHz, double sampleRate)
{
    if (sampleRate <= 0.0)
        return 0.0;

    return (2.0 * M_PI * frequencyHz) / sampleRate;
}

/**
 * @brief Apply a PPM correction to a frequency in Hz
 * @param frequencyHz the frequency to correct
 * @param ppm the parts-per-million value to correct by
 * @returns the corrected frequency in Hz
 */
static double applyFreqCorrPpm(double frequencyHz, double ppm)
{
    return frequencyHz * (1.0 + (ppm * 1.0e-6));
}

/**
 * @brief Safely converts a floating-point sample rate to an unsigned integer, returning a fallback value for 
 * non-positive rates.
 * @param rate Sample rate in samples per second.
 * @param fallback Fallback value to return if the rate is non-positive or rounds to less than 1.0.
 * @return unsigned Sample rate as an unsigned integer, or the fallback
 */
unsigned asUnsignedRate(double rate, unsigned fallback)
{
    if (rate < 1.0)
        return fallback;

    const double rounded = std::round(rate);
    if (rounded < 1.0)
        return fallback;

    return static_cast<unsigned>(rounded);
}

/**
 * @brief Helper to clamp a floating-point RSSI value to the valid range of 0.0 to 65535.0, which corresponds to 
 * the range of a uint16_t.
 * @param v RSSI value to clamp.
 * @return float Clamped RSSI value.
 */
float clampRssi(float v)
{
    if (v < 0.0f)
        return 0.0f;
    if (v > 65535.0f)
        return 65535.0f;
    return v;
}

/**
 * @brief Helper to clamp a long value to the valid range of int16_t, incrementing a counter if clamping occurs.
 * @param v Value to clamp.
 * @param clampCounter Counter to increment if clamping occurs.
 * @return int16_t Clamped value.
 */
int16_t clampToInt16(long v, uint64_t& clampCounter)
{
    if (v > 32767L) {
        clampCounter++;
        return 32767;
    }

    if (v < -32768L) {
        clampCounter++;
        return -32768;
    }

    return static_cast<int16_t>(v);
}

// ---------------------------------------------------------------------------
//  Externs
// ---------------------------------------------------------------------------

extern uint64_t monotonicMs();

// ---------------------------------------------------------------------------
//  Class Definition
// ---------------------------------------------------------------------------

/**
 * @brief GNU Radio source block that provides TX IQ samples to the SDR runtime for a specific modem channel.
 */
class ModemTxIqSource final : public gr::sync_block {
public:
    using sptr = std::shared_ptr<ModemTxIqSource>;

    /**
     * @brief Factory method to create a new instance of the ModemTxIqSource block.
     * @param manager Pointer to the RadioManager instance for sample queue interaction.
     * @param modemId Modem ID associated with this TX source block.
     * @return sptr Shared pointer to the created ModemTxSource instance.
     */
    static sptr make(RadioManager* manager, uint8_t modemId)
    {
        return std::make_shared<ModemTxIqSource>(manager, modemId);
    }

    /**
     * @brief Initializes a new instance of the ModemTxIqSource class.
     * input and output signatures.
     * @param manager Pointer to the RadioManager instance for sample queue interaction.
     * @param modemId Modem ID associated with this TX source block.
     */
    ModemTxIqSource(RadioManager* manager, uint8_t modemId) :
        gr::sync_block("dvmbbsdr_modem_tx_iq_source",
            gr::io_signature::make(0, 0, 0),
            gr::io_signature::make(1, 1, sizeof(gr_complex))),
        m_manager(manager),
        m_modemId(modemId)
    {
        /* stub */
    }

    /**
     * @brief Overrides the work function of the sync_block to provide TX IQ samples.
     * @param noutput_items Number of output items (samples) to produce.
     * @param input_items Vector of input buffers (not used in this block).
     * @param output_items Vector of output buffers where the block should write its output samples.
     * @return int Number of output items produced, which should be equal to noutput_items
     */
    int work(int noutput_items, gr_vector_const_void_star&, gr_vector_void_star& output_items) override
    {
        gr_complex* out = reinterpret_cast<gr_complex*>(output_items[0]);
        if (m_manager == nullptr || out == nullptr || noutput_items <= 0)
            return 0;

        const bool txActive = m_manager->isChannelTxActive(m_modemId);
        if (!txActive) {
            std::fill_n(out, static_cast<size_t>(noutput_items), gr_complex(0.0f, 0.0f));
            return noutput_items;
        }

        const size_t requested = static_cast<size_t>(noutput_items);
        const size_t got = m_manager->dequeueChannelTxIqSamples(m_modemId, out, requested);
        if (got < requested) {
            std::fill(out + got, out + requested, gr_complex(0.0f, 0.0f));
        }

        return noutput_items;
    }

private:
    RadioManager* m_manager;
    uint8_t m_modemId;
};

// ---------------------------------------------------------------------------
//  Class Definition
// ---------------------------------------------------------------------------

/**
 * @brief GNU Radio passthrough block that publishes IQ samples to a fixed-topic
 * ZeroMQ PUB socket while forwarding the stream unchanged.
 */
class IqTapPublisher final : public gr::sync_block {
public:
    using sptr = std::shared_ptr<IqTapPublisher>;

    /**
     * @brief Factory method to create a new instance of the IqTapPublisher block.
     * @param topic ZeroMQ topic string to which the IQ samples should be published (e.g., "modem-iq-1").
     * @return sptr Shared pointer to the created IqTapPublisher instance.
     */
    static sptr make(const std::string& topic)
    {
        return std::make_shared<IqTapPublisher>(topic);
    }

    /**
     * @brief Initializes a new instance of the IqTapPublisher class. Initializing the sync_block with appropriate input and output signatures.
     * The block will publish the input IQ samples to a ZeroMQ PUB socket under the specified topic, while forwarding the samples 
     * unchanged to its output. This allows for real-time monitoring of the IQ data from the SDR without affecting the main signal path.
     * @param topic ZeroMQ topic string to which the IQ samples should be published (e.g., "modem-iq-1").
     */
    IqTapPublisher(const std::string& topic) :
        gr::sync_block("dvmbbsdr_iq_tap_pub",
            gr::io_signature::make(1, 1, sizeof(gr_complex)),
            gr::io_signature::make(1, 1, sizeof(gr_complex))),
        m_topic(topic)
    {
        /* stub */
    }

    /**
     * @brief Overrides the work function of the sync_block to publish IQ samples to a ZeroMQ PUB socket while forwarding 
     * the stream unchanged. The block reads the input IQ samples, publishes them to the configured topic, and then 
     * copies the samples to the output buffer. This allows for real-time monitoring of the IQ data without affecting 
     * the main signal path. The function checks if the input and output buffers are valid and if the number of output 
     * items is positive before processing the samples.
     * @param noutput_items Number of output items (samples) to produce.
     * @param input_items Vector of input buffers containing the IQ samples to publish and forward.
     * @param output_items Vector of output buffers where the block should write its output samples.
     * @return int Number of output items produced, which should be equal to noutput_items
     */
    int work(int noutput_items, gr_vector_const_void_star& input_items, gr_vector_void_star& output_items) override
    {
        const gr_complex* in = reinterpret_cast<const gr_complex*>(input_items[0]);
        gr_complex* out = reinterpret_cast<gr_complex*>(output_items[0]);
        if (in == nullptr || out == nullptr || noutput_items <= 0)
            return 0;

        std::copy_n(in, static_cast<size_t>(noutput_items), out);

#if defined(HAS_GNURADIO_ZEROMQ)
        publishIqTapSamples(m_topic, in, static_cast<size_t>(noutput_items));
#endif

        return noutput_items;
    }

private:
    std::string m_topic;
};

// ---------------------------------------------------------------------------
//  Class Definition
// ---------------------------------------------------------------------------

/**
 * @brief GNU Radio sink block that receives RX IQ samples from the GNU Radio flowgraph for a specific modem channel and
 * queues them in the RadioManager for modem processing.
 */
class ModemRxIqSink final : public gr::sync_block {
public:
    using sptr = std::shared_ptr<ModemRxIqSink>;

    /**
     * @brief Factory method to create a new instance of the ModemRxIqSink block.
     * @param manager Pointer to the RadioManager instance for sample queue interaction.
     * @param modemId Modem ID associated with this RX sink block.
     * @return sptr Shared pointer to the created ModemRxSink instance.
     */
    static sptr make(RadioManager* manager, uint8_t modemId)
    {
        return std::make_shared<ModemRxIqSink>(manager, modemId);
    }

    /**
     * @brief Initializes a new instance of the ModemRxIqSink class.
     * Initializing the sync_block with appropriate input and output signatures.
     * @param manager Pointer to the RadioManager instance for sample queue interaction.
     * @param modemId Modem ID associated with this RX sink block.
     */
    ModemRxIqSink(RadioManager* manager, uint8_t modemId) :
        gr::sync_block("dvmbbsdr_modem_rx_iq_sink",
            gr::io_signature::make(1, 1, sizeof(gr_complex)),
            gr::io_signature::make(0, 0, 0)),
        m_manager(manager),
        m_modemId(modemId)
    {
        /* stub */
    }

    /**
     * @brief Overrides the work function of the sync_block to receive RX IQ samples from the GNU Radio flowgraph.
     * @param noutput_items Number of input items (samples) received.
     * @param input_items Vector of input buffers containing the received samples.
     * @param output_items Vector of output buffers (not used in this block).
     * @return int Number of input items processed, which should be equal to noutput_items
     */
    int work(int noutput_items,
        gr_vector_const_void_star& input_items,
        gr_vector_void_star&) override
    {
        const gr_complex* in = reinterpret_cast<const gr_complex*>(input_items[0]);
        if (m_manager == nullptr || in == nullptr || noutput_items <= 0)
            return 0;

        m_manager->enqueueChannelRxIqSamples(m_modemId, in, static_cast<size_t>(noutput_items));
        return noutput_items;
    }

private:
    RadioManager* m_manager;
    uint8_t m_modemId;
};

// ---------------------------------------------------------------------------
//  Class Definition
// ---------------------------------------------------------------------------

/**
 * @brief GNU Radio gate block that suppresses channel RF output while TX is inactive.
 */
class ModemTxGate final : public gr::sync_block {
public:
    using sptr = std::shared_ptr<ModemTxGate>;

    /**
     * @brief Factory method to create a new instance of the ModemTxGate block.
     * @param manager Pointer to the RadioManager instance for checking channel TX active state.
     * @param modemId Modem ID associated with this TX gate block.
     * @return sptr Shared pointer to the created ModemTxGate instance.
     */
    static sptr make(RadioManager* manager, uint8_t modemId)
    {
        return std::make_shared<ModemTxGate>(manager, modemId);
    }

    /**
     * @brief Initializes a new instance of the ModemTxGate class. Initializing the sync_block with appropriate input and output
     * signatures. The block will output the input samples unchanged when the channel is active for transmission, and will output zeros when the channel is inactive.
     * @param manager Pointer to the RadioManager instance for checking channel TX active state.
     * @param modemId Modem ID associated with this TX gate block.
     */
    ModemTxGate(RadioManager* manager, uint8_t modemId) :
        gr::sync_block("dvmbbsdr_modem_tx_gate",
            gr::io_signature::make(1, 1, sizeof(gr_complex)),
            gr::io_signature::make(1, 1, sizeof(gr_complex))),
        m_manager(manager),
        m_modemId(modemId)
    {
        /* stub */
    }

    /**
     * @brief Overrides the work function of the sync_block to suppress channel RF output when TX is inactive. If the
     * channel is active for transmission, outputs the input samples unchanged. If the channel is inactive, outputs zeros.
     * @param noutput_items Number of input items (samples) received.
     * @param input_items Vector of input buffers containing the samples to gate.
     * @param output_items Vector of output buffers where the gated samples should be written.
     * @return int Number of input items processed, which should be equal to noutput_items
     */
    int work(int noutput_items, gr_vector_const_void_star& input_items, gr_vector_void_star& output_items) override
    {
        const gr_complex* in = reinterpret_cast<const gr_complex*>(input_items[0]);
        gr_complex* out = reinterpret_cast<gr_complex*>(output_items[0]);
        if (in == nullptr || out == nullptr || noutput_items <= 0)
            return 0;

        const bool txActive = (m_manager != nullptr) && m_manager->isChannelTxActive(m_modemId);
        if (!txActive) {
            std::fill_n(out, static_cast<size_t>(noutput_items), gr_complex(0.0f, 0.0f));
            return noutput_items;
        }

        std::copy_n(in, static_cast<size_t>(noutput_items), out);
        return noutput_items;
    }

private:
    RadioManager* m_manager;
    uint8_t m_modemId;
};

// ---------------------------------------------------------------------------
//  Class Definition
// ---------------------------------------------------------------------------

// Threshold of an absolute sample amplitude above which we trigger a clipping alert
static const float RX_CLIP_THRESHOLD = 0.98f;
// How often we measure for/report RX clipping
static const double RX_CLIP_REPORT_SEC = 1.0;

/**
 * @brief GNU Radio sink that detects clipped samples in the IQ stream
 */
class RxClipDetector final : public gr::sync_block {
public:
    using sptr = std::shared_ptr<RxClipDetector>;

    static sptr make(size_t deviceIdx, double sampleRate, bool debug)
    {
        return std::make_shared<RxClipDetector>(deviceIdx, sampleRate, debug);
    }

    RxClipDetector(size_t deviceIdx, double sampleRate, bool debug) :
        gr::sync_block("dvmbbsdr_rx_clip_detector",
            gr::io_signature::make(1, 1, sizeof(gr_complex)),
            gr::io_signature::make(0, 0, 0)),
        m_deviceIdx(deviceIdx),
        m_windowSamples(static_cast<uint64_t>(sampleRate * RX_CLIP_REPORT_SEC)),
        m_debug(debug),
        m_samples(0U),
        m_clipped(0U),
        m_peak(0.0f),
        m_clipping(false)
    {
        /* stub */
    }

    int work(int noutput_items, gr_vector_const_void_star& input_items, gr_vector_void_star&) override
    {
        const gr_complex* in = reinterpret_cast<const gr_complex*>(input_items[0]);
        if (in == nullptr || noutput_items <= 0)
            return noutput_items;

        for (int i = 0; i < noutput_items; i++) {
            const float m = std::max(std::fabs(in[i].real()), std::fabs(in[i].imag()));
            if (m > m_peak)
                m_peak = m;
            if (m >= RX_CLIP_THRESHOLD)
                m_clipped++;
        }

        m_samples += static_cast<uint64_t>(noutput_items);
        if (m_samples >= m_windowSamples)
            report();

        return noutput_items;
    }

private:
    size_t m_deviceIdx;
    uint64_t m_windowSamples;
    bool m_debug;

    uint64_t m_samples;     // samples seen in the current window
    uint64_t m_clipped;     // samples at/above the clip threshold in the current window
    float m_peak;           // largest |I| or |Q| seen in the current window
    bool m_clipping;        // whether the previous window was clipping

    void report()
    {
        const double peakDb = (m_peak > 0.0f) ? 20.0 * std::log10(static_cast<double>(m_peak)) : -120.0;
        const bool clipping = (m_clipped > 0U);

        if (clipping) {
            ::LogWarning(LOG_SDR, "SDR %zu RX CLIPPING (peak %.1f dBFS) in the last %.0f s, reduce rxGain",
                m_deviceIdx, static_cast<unsigned long long>(m_clipped), static_cast<unsigned long long>(m_samples),
                static_cast<double>(RX_CLIP_THRESHOLD) * 100.0, peakDb, RX_CLIP_REPORT_SEC);
        }
        else if (m_clipping) {
            ::LogInfoEx(LOG_SDR, "SDR %zu RX clipping cleared (peak %.1f dBFS)", m_deviceIdx, peakDb);
        }
        else if (m_debug) {
            ::LogInfoEx(LOG_SDR, "SDR %zu RX level, peak %.1f dBFS", m_deviceIdx, peakDb);
        }

        m_clipping = clipping;
        m_samples = 0U;
        m_clipped = 0U;
        m_peak = 0.0f;
    }
};

// ---------------------------------------------------------------------------
//  Structure Definition
// ---------------------------------------------------------------------------

/* Internal runtime context for the RadioManager */

struct RadioManager::RuntimeContext {
    /**
     * @brief Runtime state for a single SDR device, including its GNU Radio flowgraph, source and sink blocks, and channel
     * processing blocks. This structure encapsulates all the GNU Radio components associated with a specific SDR 
     * device, allowing for organized management of the flowgraph and blocks for that device.
     */
    struct ChannelRuntime {
        gr::filter::freq_xlating_fir_filter_ccf::sptr rxXlate;
        gr::blocks::rotator_cc::sptr txRotator;
    };

    /**
     * @brief Runtime state for a single SDR device, including its GNU Radio flowgraph, source and sink blocks, and channel
     * processing blocks. This structure encapsulates all the GNU Radio components associated with a specific SDR 
     * device, allowing for organized management of the flowgraph and blocks for that device.
     */
    struct DeviceRuntime {
        gr::top_block_sptr tb;
        osmosdr::source::sptr source;
        osmosdr::sink::sptr sink;
        std::unordered_map<uint8_t, ChannelRuntime> channels;
        std::vector<gr::basic_block_sptr> keepAlive;
        bool started;

        uint32_t appliedRxCenter;
        uint32_t appliedTxCenter;

        /**
         * @brief Initializes a new instance of the DeviceRuntime structure with default values. The flowgraph and blocks
         * are not created or started in the constructor, as they will be set up later based on the device configuration.
         */
        DeviceRuntime() : tb(), source(), sink(), channels(), keepAlive(), started(false), appliedRxCenter(0U), appliedTxCenter(0U)
        {
            /* stub */
        }
    };

    std::unordered_map<size_t, DeviceRuntime> devices;
};

// ---------------------------------------------------------------------------
//  Public Class Members
// ---------------------------------------------------------------------------

/* Gets the singleton instance of the RadioManager. */

RadioManager& RadioManager::instance()
{
    static RadioManager s_instance;
    return s_instance;
}

/* Initializes the RadioManager with the given configuration.*/

bool RadioManager::initialize(yaml::Node& conf, bool debug)
{
    shutdown();

    std::lock_guard<std::mutex> lock(m_lock);
    m_debug = debug;

    if (!parseConfig(conf))
        return false;

    recomputeDeviceCenters();
    startRadios();
    startRadioStatusPublisher();

    m_initialized = true;

    ::LogInfoEx(LOG_SDR, "RadioManager initialized with %zu SDR device(s), %zu modem channel(s)",
        m_devices.size(), m_channels.size());

    return true;
}

/* Shuts down the RadioManager, stopping all GNU Radio flowgraphs, clearing channel queues, and releasing resources. */

void RadioManager::shutdown()
{
    stopRadioStatusPublisher();

    std::unique_ptr<RuntimeContext> runtime;
    {
        std::lock_guard<std::mutex> lock(m_lock);
        runtime = std::move(m_runtime);
    }

    // GNU Radio work() threads take m_lock, so it must NOT be held while joining them
    stopRuntime(std::move(runtime));

    std::lock_guard<std::mutex> lock(m_lock);
    m_channels.clear();
    m_devices.clear();
    m_radioStatusPubAddress.clear();
    m_lastDiagnosticsLogMs = 0U;
    m_initialized = false;
}

/* Sets the debug mode for the RadioManager. */

void RadioManager::setDebug(bool debug)
{
    std::lock_guard<std::mutex> lock(m_lock);
    m_debug = debug;
}

/* Helper to set the RF channel polarity for a specific modem channel. */

void RadioManager::setChannelPolarity(uint8_t modemId, bool rxInvert, bool txInvert)
{
    std::lock_guard<std::mutex> lock(m_lock);
    ChannelState& ch = ensureChannel(modemId);
    ch.rxInvert = rxInvert;
    ch.txInvert = txInvert;
}

/* Helper to set the RF channel parameters for a specific modem channel. */

void RadioManager::setChannelParams(uint8_t modemId, uint32_t rxFreq, uint32_t txFreq, uint8_t rfPower)
{

    std::lock_guard<std::mutex> retuneGuard(m_retuneLock);

    std::unique_ptr<RetuneBatch> batch;
    {
        std::lock_guard<std::mutex> lock(m_lock);

        ChannelState& ch = ensureChannel(modemId);
        ch.rxFreq = rxFreq;
        ch.txFreq = txFreq;
        ch.rfPower = rfPower;

        recomputeDeviceCenters();
        batch = buildRetuneBatch(true);
    }

    // hardware/filter updates run WITHOUT m_lock so the flowgraph keeps flowing
    if (batch)
        runRetuneBatch(*batch);
}

/* Helper to set AFC state for a specific modem channel. */

void RadioManager::setChannelAFC(uint8_t modemId, bool enable, uint8_t afcKI, uint8_t afcKP, uint8_t afcRange)
{
    std::lock_guard<std::mutex> lock(m_lock);

    ChannelState& ch = ensureChannel(modemId);
    ch.afcEnable = enable;
    ch.afcKI = afcKI;
    ch.afcKP = afcKP;
    ch.afcRange = afcRange;
    ch.afcDirty = false;
    ch.afcErrorAccum = 0.0;
    ch.afcIntegrator = 0.0;
    ch.afcSampleCount = 0U;
    ch.rxAfcOffsetHz = 0;

    if (m_debug) {
        ::LogInfoEx(LOG_SDR, "Modem %u AFC config, enable = %u, afcKI = %u, afcKP = %u, afcRange = %u",
            static_cast<unsigned>(modemId), ch.afcEnable ? 1U : 0U, ch.afcKI, ch.afcKP, ch.afcRange);
    }
}

/* Helper to set the TX active state for a specific modem channel. */

void RadioManager::setChannelTxActive(uint8_t modemId, bool active)
{
    std::lock_guard<std::mutex> lock(m_lock);
    ChannelState& ch = ensureChannel(modemId);
    // If we went from active -> not active, we clear the TX queue
    if (ch.txActive && !active) {
        ch.txSampleQueue.clear();
        ch.txControlQueue.clear();
        ch.txIqQueue.clear();
    }
    // Store the new state
    ch.txActive = active; 
}

/* Convert FM baseband audio samples to modulated IQ samples */

void RadioManager::fmSamplesToIq(uint8_t modemId, const int16_t* samples, std::complex<float>* iq, size_t sampleCount)
{
    if (samples == nullptr || iq == nullptr)
        return;

    std::lock_guard<std::mutex> lock(m_lock);
    ChannelState& ch = ensureChannel(modemId);

    for (size_t i = 0U; i < sampleCount; ++i) {
        int16_t s = samples[i];
        if (ch.txInvert)
            s = static_cast<int16_t>(-s);

        ch.txPhase += static_cast<uint32_t>(static_cast<int64_t>(s) * TX_FM_DEVIATION);
        const float ph = static_cast<float>(ch.txPhase) * static_cast<float>(M_PI / 0x80000000UL);
        iq[i] = std::polar(1.0f, ph);
    }
}

/* Helper to push samples to a channel's TX queue. */

void RadioManager::pushChannelTxSamples(uint8_t modemId, const int16_t* samples, const uint8_t* control, size_t sampleCount, const std::complex<float>* iq)
{
    if (samples == nullptr || sampleCount == 0U)
        return;

    std::lock_guard<std::mutex> lock(m_lock);
    ChannelState& ch = ensureChannel(modemId);

    for (size_t i = 0U; i < sampleCount; ++i) {
        ch.txSampleQueue.push_back(samples[i]);
        ch.txControlQueue.push_back(control != nullptr ? control[i] : CHANNEL_MARK_NONE);
        if (iq != nullptr)
            ch.txIqQueue.push_back(iq[i]);
    }

    while (ch.txSampleQueue.size() > (MAX_CHANNEL_TX_QUEUE_BYTES / sizeof(int16_t))) {
        ch.txSampleQueue.pop_front();
        ch.txControlQueue.pop_front();
        if (!ch.txIqQueue.empty())
            ch.txIqQueue.pop_front();
        ch.droppedTxBytes += sizeof(int16_t);
    }
}

/* Helper to pop samples from a channel's RX queue. */

int RadioManager::popChannelRxSamples(uint8_t modemId, int16_t*& samples, uint8_t*& control, uint16_t*& rssi, std::complex<float>*& iq, size_t maxSamples)
{
    samples = nullptr;
    control = nullptr;
    rssi = nullptr;
    iq = nullptr;

    std::lock_guard<std::mutex> lock(m_lock);
    ChannelState& ch = ensureChannel(modemId);
    if (ch.rxSampleQueue.empty())
        return 0;

    // Get miminum of the current queue size, RX_POP_BURST_SAMPLES, or the provided max sample cap
    const size_t count = std::min({ch.rxSampleQueue.size(), static_cast<size_t>(RX_POP_BURST_SAMPLES), maxSamples });
    if (count == 0U)
        return 0;

    ch.rxSampleScratch.resize(count);
    ch.rxControlScratch.resize(count);
    ch.rxRssiScratch.resize(count);
    ch.rxIqScratch.resize(count);

    for (size_t i = 0U; i < count; ++i) {
        ch.rxSampleScratch[i] = ch.rxSampleQueue.front();
        ch.rxSampleQueue.pop_front();

        ch.rxControlScratch[i] = ch.rxControlQueue.front();
        ch.rxControlQueue.pop_front();

        ch.rxRssiScratch[i] = ch.rxRssiQueue.front();
        ch.rxRssiQueue.pop_front();

        ch.rxIqScratch[i] = ch.rxIqQueue.front();
        ch.rxIqQueue.pop_front();
    }

    samples = ch.rxSampleScratch.data();
    control = ch.rxControlScratch.data();
    rssi = ch.rxRssiScratch.data();
    iq = ch.rxIqScratch.data();
    return static_cast<int>(count);
}

/* Helper to dequeue IQ samples from a channel's TX queue. */

size_t RadioManager::dequeueChannelTxIqSamples(uint8_t modemId, std::complex<float>* dst, size_t sampleCount)
{
    if (dst == nullptr || sampleCount == 0U)
        return 0U;

    std::lock_guard<std::mutex> lock(m_lock);
    ChannelState& ch = ensureChannel(modemId);

    for (size_t i = 0U; i < sampleCount; ++i) {
        int16_t txSample = 0;
        uint8_t txControl = CHANNEL_MARK_NONE;
        std::complex<float> txIq = ch.txLastIq;     // an underrun holds the carrier, like the zero samples of the legacy path

        if (!ch.txSampleQueue.empty()) {
            txSample = ch.txSampleQueue.front();
            ch.txSampleQueue.pop_front();

            txControl = ch.txControlQueue.front();
            ch.txControlQueue.pop_front();
            ch.txInputSamples++;

            if (!ch.legacyMode && !ch.txIqQueue.empty()) {
                txIq = ch.txIqQueue.front();
                ch.txIqQueue.pop_front();
                ch.txLastIq = txIq;
            }
        }
        else {
            ch.txZeroFillSamples++;
        }

        if (ch.legacyMode && ch.txInvert)
            txSample = static_cast<int16_t>(-txSample);

        ch.delayedControl.push_back(txControl);
        ch.maxDelayedControlDepth = std::max(ch.maxDelayedControlDepth, ch.delayedControl.size());
        const size_t maxDelayed = CONTROL_DELAY_SAMPLES + (MAX_CHANNEL_TX_QUEUE_BYTES / sizeof(int16_t));
        while (ch.delayedControl.size() > maxDelayed) {
            ch.delayedControl.pop_front();
        }

        // If we're using new IQ modulation, copy the sample and we're done
        if (!ch.legacyMode) {
            dst[i] = txIq;
            continue;
        }

        // Legacy TX phase code
        ch.txPhase += static_cast<uint32_t>(static_cast<int64_t>(txSample) * TX_FM_DEVIATION);
        const float ph = static_cast<float>(ch.txPhase) * static_cast<float>(M_PI / 0x80000000UL);
        dst[i] = std::polar(1.0f, ph);
    }

    return sampleCount;
}

/* Helper to enqueue IQ samples to a channel's RX queue. */

void RadioManager::enqueueChannelRxIqSamples(uint8_t modemId, const std::complex<float>* src, size_t sampleCount)
{
    if (src == nullptr || sampleCount == 0U)
        return;

    std::lock_guard<std::mutex> lock(m_lock);
    ChannelState& ch = ensureChannel(modemId);

    // Channels without an assigned RX frequency are not active; ignore their
    // incoming stream so inactive modems do not consume RX queue budget.
    if (ch.rxFreq == 0U)
        return;

    const float discrScale = (static_cast<float>(RX_DISCRIMINATOR_INPUT_RATE) /
        (2.0f * static_cast<float>(M_PI) * C4FM_DEVIATION_HZ)) * RX_DISCRIMINATOR_TARGET_PEAK * RX_DISCRIMINATOR_BASELINE;

    for (size_t i = 0U; i < sampleCount; ++i) {
        const std::complex<float> iq = src[i];
        if (!std::isfinite(iq.real()) || !std::isfinite(iq.imag())) {
            ch.rxRssiClampSamples++;
            continue;
        }

        if (!std::isfinite(ch.prevRxIq.real()) || !std::isfinite(ch.prevRxIq.imag()))
            ch.prevRxIq = std::complex<float>(0.0f, 0.0f);

        const std::complex<float> phaseDelta = iq * std::conj(ch.prevRxIq);
        const float d = std::atan2(phaseDelta.imag(), phaseDelta.real());
        ch.prevRxIq = iq;

        const long discr = static_cast<long>(std::lround(d * discrScale));
        ch.rxDiscrAccum += discr;
        ch.rxDiscrDecimCount++;

        if (ch.rxDiscrDecimCount < RX_DISCRIMINATOR_DECIMATION)
            continue;

        const float discrOutF = static_cast<float>(ch.rxDiscrAccum) /
            static_cast<float>(RX_DISCRIMINATOR_DECIMATION);
        ch.rxDiscrAccum = 0L;
        ch.rxDiscrDecimCount = 0U;

        // Remove slow discriminator DC wander from residual carrier error before modem-domain filters/slicing.
        ch.rxDiscrDcEstimate += RX_DISCRIMINATOR_DC_ALPHA * (discrOutF - ch.rxDiscrDcEstimate);
        const long discrOut = static_cast<long>(std::lround(discrOutF - ch.rxDiscrDcEstimate));

        // Calculate raw RSSI first so we can skip AFC if we're below the threshold
        const float rawRssiFloat = RX_RSSI_SCALE * std::norm(iq);

        if (ch.afcEnable && rawRssiFloat >= AFC_CARRIER_MIN_RSSI) {
            // We accumulate AFC error using the pre-DC removed discriminator signal
            ch.afcErrorAccum += static_cast<double>(discrOutF);
            ch.afcSampleCount++;

            if (ch.afcSampleCount >= AFC_UPDATE_SAMPLES) {
                const double avgDiscr = ch.afcErrorAccum / static_cast<double>(ch.afcSampleCount);
                ch.afcErrorAccum = 0.0;
                ch.afcSampleCount = 0U;

                const double hzPerDiscr = static_cast<double>(C4FM_DEVIATION_HZ) /
                    (static_cast<double>(RX_DISCRIMINATOR_TARGET_PEAK) * static_cast<double>(RX_DISCRIMINATOR_BASELINE));
                const double freqErrHz = avgDiscr * hzPerDiscr;

                if (std::abs(freqErrHz) >= AFC_DEADBAND_HZ) {
                    const double afcRangeHz = std::max(100.0, static_cast<double>(ch.afcRange) * 1000.0);
                    const double pGain = static_cast<double>(std::max<uint8_t>(1U, ch.afcKP)) / 32.0;
                    const double iGain = static_cast<double>(ch.afcKI) / 2048.0;

                    ch.afcIntegrator = std::max(-afcRangeHz, std::min(afcRangeHz, ch.afcIntegrator + freqErrHz));

                    double correctionHz = (freqErrHz * pGain) + (ch.afcIntegrator * iGain);
                    correctionHz = std::max(-afcRangeHz, std::min(afcRangeHz, correctionHz));

                    double steppedCorrectionHz = std::max(-50.0, std::min(50.0, correctionHz * 0.0625));
                    const int32_t afcStep = static_cast<int32_t>(std::lround(steppedCorrectionHz));

                    // xlate center = nominal - rxAfcOffsetHz. A carrier ABOVE nominal needs the center to move UP,
                    // so the offset accumulates the NEGATIVE of the step.
                    const int32_t rangeLimit = static_cast<int32_t>(std::lround(afcRangeHz));
                    ch.rxAfcOffsetHz = std::max(-rangeLimit, std::min(rangeLimit, ch.rxAfcOffsetHz - afcStep));
                    ch.afcDirty = true;

                    if (m_debug) {
                        ::LogInfoEx(LOG_SDR, "Modem %u AFC update, avgDiscr = %0.3f, freqErrHz = %0.3f, corrHz = %0.3f, newOffsetHz = %d",
                            static_cast<unsigned>(modemId), avgDiscr, freqErrHz, correctionHz, ch.rxAfcOffsetHz);
                    }
                }
            }
        }

        ch.rxSamples++;

        int16_t sample = clampToInt16(discrOut, ch.rxRssiClampSamples);
        if (ch.rxInvert)
            sample = static_cast<int16_t>(-sample);

        const uint16_t absSample = static_cast<uint16_t>(std::abs(static_cast<int>(sample)));
        if (absSample > ch.rxSampleAbsPeak)
            ch.rxSampleAbsPeak = absSample;

        uint8_t alignedControl = CHANNEL_MARK_NONE;
        if (ch.delayedControl.size() > CONTROL_DELAY_SAMPLES) {
            alignedControl = ch.delayedControl.front();
            ch.delayedControl.pop_front();
            ch.rxControlAlignedSamples++;
        }
        else {
            ch.rxControlDeferredSamples++;
        }

        if (rawRssiFloat > 65535.0f || rawRssiFloat < 0.0f)
            ch.rxRssiClampSamples++;
        const float rawRssiNonNegative = std::max(rawRssiFloat, 0.0f);
        const float rawRssiBounded = std::min(rawRssiNonNegative, static_cast<float>(std::numeric_limits<uint32_t>::max()));
        const uint32_t rawRssi = static_cast<uint32_t>(std::lround(rawRssiBounded));
        if (ch.rxSamples == 1U) {
            ch.rxRawRssiMin = rawRssi;
            ch.rxRawRssiMax = rawRssi;
        }
        else {
            ch.rxRawRssiMin = std::min(ch.rxRawRssiMin, rawRssi);
            ch.rxRawRssiMax = std::max(ch.rxRawRssiMax, rawRssi);
        }
        const float rssiFloat = clampRssi(rawRssiFloat);
        const uint16_t rxRssi = static_cast<uint16_t>(rssiFloat);

        ch.rxSampleQueue.push_back(sample);
        ch.rxControlQueue.push_back(alignedControl);
        ch.rxRssiQueue.push_back(rxRssi);
        ch.rxIqQueue.push_back(iq);
    }

    while (ch.rxSampleQueue.size() > (MAX_CHANNEL_RX_QUEUE_BYTES / sizeof(int16_t))) {
        ch.rxSampleQueue.pop_front();
        ch.rxControlQueue.pop_front();
        ch.rxRssiQueue.pop_front();
        ch.rxIqQueue.pop_front();
        ch.droppedRxBytes += sizeof(int16_t);
    }
}

/* Helper to check if a channel is active for transmission. */

bool RadioManager::isChannelTxActive(uint8_t modemId)
{
    std::lock_guard<std::mutex> lock(m_lock);
    ChannelState& ch = ensureChannel(modemId);
    return ch.txActive;
}

// ---------------------------------------------------------------------------
//  Private Class Members
// ---------------------------------------------------------------------------

/* Initializes a new instance of the RadioManager class.*/

RadioManager::RadioManager() :
    m_lock(),
    m_initialized(false),
    m_debug(false),
    m_channels(),
    m_devices(),
    m_radioStatusPubAddress(),
    m_statusThreadStop(true),
    m_statusThread(),
    m_runtime(nullptr),
    m_lastDiagnosticsLogMs(0U)
#if defined(HAS_GNURADIO_ZEROMQ)
    , m_zmqContext(nullptr)
    , m_zmqPubSocket(nullptr)
#endif
{
    /* stub */
}

/* Finalizes an instance of the RadioManager class. */

RadioManager::~RadioManager()
{
    shutdown();
}

/* Helper to ensure a channel state exists for a given modem ID. */

RadioManager::ChannelState& RadioManager::ensureChannel(uint8_t modemId)
{
    auto it = m_channels.find(modemId);
    if (it != m_channels.end())
        return it->second;

    ChannelState ch;
    ch.modemId = modemId;
    ch.rxDevice = 0;
    ch.txDevice = 0;
    ch.rxFreq = 0U;
    ch.txFreq = 0U;
    ch.rfPower = 0U;
    ch.rxInvert = false;
    ch.txInvert = false;
    ch.txActive = false;
    ch.txSampleQueue.clear();
    ch.txControlQueue.clear();
    ch.rxSampleQueue.clear();
    ch.rxControlQueue.clear();
    ch.rxRssiQueue.clear();
    ch.rxIqQueue.clear();
    ch.rxSampleScratch.clear();
    ch.rxControlScratch.clear();
    ch.rxRssiScratch.clear();
    ch.rxIqScratch.clear();
    ch.txPhase = 0U;
    ch.txIqQueue.clear();
    ch.txLastIq = std::complex<float>(1.0f, 0.0f);
    ch.prevRxIq = std::complex<float>(0.0f, 0.0f);
    ch.delayedControl.assign(CONTROL_DELAY_SAMPLES, CHANNEL_MARK_NONE);
    ch.rxDiscrDecimCount = 0U;
    ch.rxDiscrAccum = 0L;
    ch.rxDiscrDcEstimate = 0.0f;
    ch.rxHostFreqOffsetCompHz = 0;
    ch.afcEnable = false;
    ch.afcKI = 0U;
    ch.afcKP = 0U;
    ch.afcRange = 0U;
    ch.afcDirty = false;
    ch.afcErrorAccum = 0.0;
    ch.afcIntegrator = 0.0;
    ch.afcSampleCount = 0U;
    ch.rxAfcOffsetHz = 0;
    ch.txInputSamples = 0U;
    ch.txZeroFillSamples = 0U;
    ch.rxSamples = 0U;
    ch.rxRssiClampSamples = 0U;
    ch.rxRawRssiMin = 0U;
    ch.rxRawRssiMax = 0U;
    ch.rxSampleAbsPeak = 0U;
    ch.rxControlAlignedSamples = 0U;
    ch.rxControlDeferredSamples = 0U;
    ch.maxDelayedControlDepth = ch.delayedControl.size();
    ch.droppedRxBytes = 0U;
    ch.droppedTxBytes = 0U;

    auto result = m_channels.emplace(modemId, std::move(ch));
    return result.first->second;
}

/* Get the current depth of the TX queue for the channel */

size_t RadioManager::getChannelTxQueueDepth(uint8_t modemId)
{
    // Get the lock
    std::lock_guard<std::mutex> lock(m_lock);
    // Ensure we have a channel
    ChannelState& ch = ensureChannel(modemId);
    // Return the TX queue size
    return ch.txSampleQueue.size();
}

/* Helper to parse the SDR configuration from a YAML node. */

bool RadioManager::parseConfig(yaml::Node& conf)
{
    m_channels.clear();
    m_devices.clear();

    yaml::Node sdrConf = conf["sdr"];
    yaml::Node defaults = sdrConf["defaults"];

    const double defaultSampleRate = defaults["sampleRate"].as<double>(960000.0);
    const double defaultRxBw = defaults["rxBw"].as<double>(0.0);
    const double defaultTxBw = defaults["txBw"].as<double>(0.0);
    const double defaultRxGain = defaults["rxGain"].as<double>(0.0);
    const double defaultTxGain = defaults["txGain"].as<double>(0.0);
    const double defaultFreqCorrPpm = defaults["freqCorrPpm"].as<double>(0.0);
    const std::string defaultRxAntenna = defaults["rxAntenna"].as<std::string>("");
    const std::string defaultTxAntenna = defaults["txAntenna"].as<std::string>("");
    const std::string defaultRxIqTapAddress = defaults["rxIqTapAddress"].as<std::string>("");
    const uint32_t defaultRxCenterFreqHz = defaults["rxCenterFreqHz"].as<uint32_t>(0U);
    const uint32_t defaultTxCenterFreqHz = defaults["txCenterFreqHz"].as<uint32_t>(0U);
    const int defaultRxCenterOffsetHz = defaults["rxCenterOffsetHz"].as<int>(0);
    const int defaultTxCenterOffsetHz = defaults["txCenterOffsetHz"].as<int>(0);

    m_radioStatusPubAddress = sdrConf["radioStatusPubAddress"].as<std::string>("");

    yaml::Node devicesNode = sdrConf["devices"];
    if (devicesNode.size() == 0U) {
        DeviceState def;
        def.index = 0U;
        def.args = "";
        def.sampleRate = defaultSampleRate;
        def.rxBw = defaultRxBw;
        def.txBw = defaultTxBw;
        def.rxGain = defaultRxGain;
        def.txGain = defaultTxGain;
        def.freqCorrPpm = defaultFreqCorrPpm;
        def.rxAntenna = defaultRxAntenna;
        def.txAntenna = defaultTxAntenna;
        def.canTx = true;
        def.rxIqTapAddress = defaultRxIqTapAddress;
        def.cfgRxCenter = defaultRxCenterFreqHz;
        def.cfgTxCenter = defaultTxCenterFreqHz;
        def.rxCenterOffsetHz = defaultRxCenterOffsetHz;
        def.txCenterOffsetHz = defaultTxCenterOffsetHz;
        def.rxCenter = 0U;
        def.txCenter = 0U;
        def.assignedRxChannels = 0U;
        def.assignedTxChannels = 0U;
        m_devices.push_back(def);
    }
    else {
        for (size_t i = 0U; i < devicesNode.size(); ++i) {
            yaml::Node dev = devicesNode[i];

            DeviceState state;
            state.index = i;
            state.args = dev["args"].as<std::string>("");
            state.sampleRate = dev["sampleRate"].as<double>(defaultSampleRate);
            state.rxBw = dev["rxBw"].as<double>(defaultRxBw);
            state.txBw = dev["txBw"].as<double>(defaultTxBw);
            state.rxGain = dev["rxGain"].as<double>(defaultRxGain);
            state.txGain = dev["txGain"].as<double>(defaultTxGain);
            state.freqCorrPpm = dev["freqCorrPpm"].as<double>(defaultFreqCorrPpm);
            state.rxAntenna = dev["rxAntenna"].as<std::string>(defaultRxAntenna);
            state.txAntenna = dev["txAntenna"].as<std::string>(defaultTxAntenna);
            state.canTx = parseCanTx(state.args);
            state.rxIqTapAddress = dev["rxIqTapAddress"].as<std::string>(defaultRxIqTapAddress);
            state.cfgRxCenter = dev["rxCenterFreqHz"].as<uint32_t>(defaultRxCenterFreqHz);
            state.cfgTxCenter = dev["txCenterFreqHz"].as<uint32_t>(defaultTxCenterFreqHz);
            state.rxCenterOffsetHz = dev["rxCenterOffsetHz"].as<int>(defaultRxCenterOffsetHz);
            state.txCenterOffsetHz = dev["txCenterOffsetHz"].as<int>(defaultTxCenterOffsetHz);
            state.rxCenter = 0U;
            state.txCenter = 0U;
            state.assignedRxChannels = 0U;
            state.assignedTxChannels = 0U;
            m_devices.push_back(state);
        }
    }

    // parse modem channel configurations and build channel states
    yaml::Node modemList = conf["modems"];
    for (size_t i = 0U; i < modemList.size(); ++i) {
        const uint8_t modemId = static_cast<uint8_t>(i + 1U);
        yaml::Node modemConf = modemList[i];
        yaml::Node radioConf = modemConf["radio"];

        const int sharedDevice = radioConf["device"].as<int>(0);
        const int rxDevice = radioConf["rxDevice"].as<int>(sharedDevice);
        const int txDevice = radioConf["txDevice"].as<int>(sharedDevice);
        const bool legacyMode = radioConf["legacyMode"].as<bool>(false);

        ChannelState& ch = ensureChannel(modemId);
        ch.rxDevice = rxDevice;
        ch.txDevice = txDevice;
        ch.legacyMode = legacyMode;

        if (ch.rxDevice < 0 || static_cast<size_t>(ch.rxDevice) >= m_devices.size()) {
            ::LogWarning(LOG_SDR, "Modem %u references invalid Rx device, remapping to 0, rxDevice = %d", modemId, ch.rxDevice);
            ch.rxDevice = 0;
        }

        if (ch.txDevice < 0 || static_cast<size_t>(ch.txDevice) >= m_devices.size()) {
            ::LogWarning(LOG_SDR, "Modem %u references invalid Tx device, remapping to 0, txDevice = %d", modemId, ch.txDevice);
            ch.txDevice = 0;
        }

        const DeviceState& txDev = m_devices[static_cast<size_t>(ch.txDevice)];
        if (!txDev.canTx && m_debug) {
            ::LogWarning(LOG_SDR, "Modem %u TX assigned to RX-only SDR %d (%s)",
                modemId,
                ch.txDevice,
                txDev.args.c_str());
        }

        ::LogInfoEx(LOG_SDR, "Modem %u BINDING, rxDev = %d, txDev = %d, legacyMode = %s", modemId, ch.rxDevice, ch.txDevice, ch.legacyMode ? "ON" : "OFF");
    }

    return true;
}

/* Helper to recompute the center frequencies for each SDR device based on the assigned channels. */

void RadioManager::recomputeDeviceCenters()
{
    // for each device, find the min and max assigned RX and TX frequencies to compute a center frequency for tuning
    for (size_t i = 0U; i < m_devices.size(); ++i) {
        DeviceState& dev = m_devices[i];
        dev.assignedRxChannels = 0U;
        dev.assignedTxChannels = 0U;

        uint32_t rxMin = std::numeric_limits<uint32_t>::max();
        uint32_t rxMax = 0U;
        uint32_t txMin = std::numeric_limits<uint32_t>::max();
        uint32_t txMax = 0U;

        // for each channel, check if it's assigned to this device for RX or TX and update the min/max 
        // frequencies accordingly
        for (const auto& entry : m_channels) {
            const ChannelState& ch = entry.second;

            if (ch.rxDevice == static_cast<int>(i) && ch.rxFreq > 0U) {
                dev.assignedRxChannels++;
                rxMin = std::min(rxMin, ch.rxFreq);
                rxMax = std::max(rxMax, ch.rxFreq);
            }

            if (ch.txDevice == static_cast<int>(i) && ch.txFreq > 0U) {
                dev.assignedTxChannels++;
                txMin = std::min(txMin, ch.txFreq);
                txMax = std::max(txMax, ch.txFreq);
            }
        }

        // If we have a static RX freq configured, tune to that
        if (dev.cfgRxCenter > 0U)
            dev.rxCenter = applyCenterOffsetHz(dev.cfgRxCenter, dev.rxCenterOffsetHz);
        // Otherwise, calculate a new RX center frequency
        else if (dev.assignedRxChannels > 0U)
            dev.rxCenter = chooseCenter(dev.rxCenter, rxMin, rxMax, dev.rxCenterOffsetHz, dev.sampleRate);
        
        // Do the same check for TX frequency
        if (dev.cfgTxCenter > 0U)
            dev.txCenter = applyCenterOffsetHz(dev.cfgTxCenter, dev.txCenterOffsetHz);
        else if (dev.assignedTxChannels > 0U)
            dev.txCenter = chooseCenter(dev.txCenter, txMin, txMax, dev.txCenterOffsetHz, dev.sampleRate);

        // Throw an error if the channels don't fit in our new frequencies
        const double halfSpan = dev.sampleRate * 0.4;
        if (dev.assignedRxChannels > 0U && dev.rxCenter > 0U &&
            (static_cast<double>(rxMin) < static_cast<double>(dev.rxCenter) - halfSpan ||
             static_cast<double>(rxMax) > static_cast<double>(dev.rxCenter) + halfSpan)) {
            ::LogError(LOG_SDR, "SDR %zu RX channels (%u - %u Hz) do not fit sampleRate %.0f around center %u Hz",
                i, rxMin, rxMax, dev.sampleRate, dev.rxCenter);
        }
        // same check for TX
        if (dev.assignedTxChannels > 0U && dev.txCenter > 0U &&
            (static_cast<double>(txMin) < static_cast<double>(dev.txCenter) - halfSpan ||
             static_cast<double>(txMax) > static_cast<double>(dev.txCenter) + halfSpan)) {
            ::LogError(LOG_SDR, "SDR %zu TX channels (%u - %u Hz) do not fit sampleRate %.0f around center %u Hz",
                i, txMin, txMax, dev.sampleRate, dev.txCenter);
        }
    }
}

/* Helper to start the GNU Radio flowgraphs for all configured SDR devices. */

void RadioManager::startRadios()
{
    stopRadios();

    m_runtime = std::make_unique<RuntimeContext>();

    std::string iqTapAddress;
    for (const DeviceState& dev : m_devices) {
        if (!dev.rxIqTapAddress.empty()) {
            iqTapAddress = dev.rxIqTapAddress;
            break;
        }
    }

#if defined(HAS_GNURADIO_ZEROMQ)
    const bool iqTapEnabled = !iqTapAddress.empty() && startIqTapPublisher(iqTapAddress);
    if (!iqTapAddress.empty() && !iqTapEnabled) {
        ::LogWarning(LOG_SDR, "RadioManager RX IQ tap PUB bind failed for %s", iqTapAddress.c_str());
    }
    else if (iqTapEnabled) {
        ::LogInfoEx(LOG_SDR, "RadioManager RX IQ tap PUB enabled (%s), topics = %s, %s<modemId>",
            iqTapAddress.c_str(), IQ_TAP_WIDEBAND_TOPIC, IQ_TAP_MODEM_TOPIC_PREFIX);
    }
#else
    const bool iqTapEnabled = false;
    if (!iqTapAddress.empty()) {
        ::LogWarning(LOG_SDR, "rxIqTapAddress is configured, but this build has no gnuradio-zeromq support");
    }
#endif

    std::unordered_map<size_t, std::vector<uint8_t>> rxAssignments;
    std::unordered_map<size_t, std::vector<uint8_t>> txAssignments;

    // build reverse lookup of which channels are assigned to each device for RX and TX
    for (const auto& it : m_channels) {
        const uint8_t modemId = it.first;
        const ChannelState& ch = it.second;

        rxAssignments[static_cast<size_t>(ch.rxDevice)].push_back(modemId);
        txAssignments[static_cast<size_t>(ch.txDevice)].push_back(modemId);
    }

    // for each device, if it has any assigned channels for RX or TX, set up a GNU Radio flowgraph with the appropriate blocks
    for (size_t i = 0U; i < m_devices.size(); ++i) {
        const DeviceState& dev = m_devices[i];
        const auto rxIt = rxAssignments.find(i);
        const auto txIt = txAssignments.find(i);

        const bool hasRx = (rxIt != rxAssignments.end()) && !rxIt->second.empty();
        const bool hasTx = (txIt != txAssignments.end()) && !txIt->second.empty() && dev.canTx;

        if (!hasRx && !hasTx)
            continue;

        RuntimeContext::DeviceRuntime runtime;
        runtime.tb = gr::make_top_block("dvmbbsdr-radio-device-" + std::to_string(i));

        // do we have any RX channels? if so, create the source block and processing chain for each assigned channel
        if (hasRx) {
            runtime.source = osmosdr::source::make(dev.args);
            runtime.source->set_sample_rate(dev.sampleRate);
            const double rxActualRate = runtime.source->get_sample_rate();
            if (std::fabs(rxActualRate - dev.sampleRate) > 1.0) {
                ::LogWarning(LOG_SDR, "SDR %zu RX sample rate coerced, requested = %0.3f, actual = %0.3f", i, dev.sampleRate, rxActualRate);
            }
            else if (m_debug) {
                ::LogInfoEx(LOG_SDR, "SDR %zu RX sample rate, requested = %0.3f, actual = %0.3f", i, dev.sampleRate, rxActualRate);
            }
            runtime.source->set_bandwidth(dev.rxBw);
            runtime.source->set_gain(dev.rxGain);
            //runtime.source->set_freq_corr(dev.freqCorrPpm);   // Some SDRs ignore this call, so we do the correction "manually"
            if (!dev.rxAntenna.empty())
                runtime.source->set_antenna(dev.rxAntenna);
            if (dev.rxCenter > 0U) {
                // We apply PPM correction here
                runtime.source->set_center_freq(applyFreqCorrPpm(static_cast<double>(dev.rxCenter), dev.freqCorrPpm));
                runtime.appliedRxCenter = dev.rxCenter;
            }
                

            gr::basic_block_sptr rxStreamFanout = runtime.source;
            if (iqTapEnabled) {
                auto widebandTap = IqTapPublisher::make(IQ_TAP_WIDEBAND_TOPIC);
                runtime.tb->connect(runtime.source, 0, widebandTap, 0);
                runtime.keepAlive.push_back(widebandTap);
                rxStreamFanout = widebandTap;
            }

            // Wire in the RX clip detector
            auto clipDet = RxClipDetector::make(i, dev.sampleRate, m_debug);
            runtime.tb->connect(rxStreamFanout, 0, clipDet, 0);
            runtime.keepAlive.push_back(clipDet);

            const unsigned decim = std::max(1U, asUnsignedRate(dev.sampleRate / CHANNELIZER_TARGET_RATE, 1U));
            const double chanRate = dev.sampleRate / static_cast<double>(decim);

            const std::vector<float> xlateTaps = gr::filter::firdes::low_pass(1.0, dev.sampleRate, RX_CHANNEL_LPF_CUTOFF_HZ,
                RX_CHANNEL_LPF_TRANSITION_HZ, gr::fft::window::WIN_HAMMING);

            if (m_debug) {
                ::LogDebugEx(LOG_SDR, "RadioManager::startRadios()", "SDR %zu RX channelizer, devRate = %0.3f, decim = %u, chanRate = %0.3f, lpfCutoff = %0.3f, lpfTransition = %0.3f, discrRate = %0.3f",
                    i, dev.sampleRate, decim, chanRate, RX_CHANNEL_LPF_CUTOFF_HZ, RX_CHANNEL_LPF_TRANSITION_HZ, RX_DISCRIMINATOR_INPUT_RATE);
            }

            // for each assigned RX channel, create a chain of blocks to translate, resample, and sink IQ to the shim.
            // samples to the modem processing queue
            for (uint8_t modemId : rxIt->second) {
                auto chIt = m_channels.find(modemId);
                if (chIt == m_channels.end())
                    continue;

                const ChannelState& ch = chIt->second;
                const double offsetHz = static_cast<double>(ch.rxFreq) - static_cast<double>(dev.rxCenter) - static_cast<double>(ch.rxHostFreqOffsetCompHz) - static_cast<double>(ch.rxAfcOffsetHz);

                auto xlate = gr::filter::freq_xlating_fir_filter_ccf::make(static_cast<int>(decim), xlateTaps,
                    offsetHz, dev.sampleRate);

                const unsigned chanRateInt = asUnsignedRate(chanRate, 96000U);
                const unsigned discrRateInt = asUnsignedRate(RX_DISCRIMINATOR_INPUT_RATE, static_cast<unsigned>(MODEM_SAMPLE_RATE));
                const unsigned g = std::gcd(chanRateInt, discrRateInt);
                const unsigned interp = discrRateInt / g;
                const unsigned dec = chanRateInt / g;
                auto resamp = gr::filter::rational_resampler_ccf::make(interp, dec);
                auto rxSink = ModemRxIqSink::make(this, modemId);

                runtime.tb->connect(rxStreamFanout, 0, xlate, 0);
                runtime.tb->connect(xlate, 0, resamp, 0);

                gr::basic_block_sptr rxChannelOut = resamp;
                if (iqTapEnabled) {
                    auto modemTap = IqTapPublisher::make(modemIqTapTopic(modemId));
                    runtime.tb->connect(resamp, 0, modemTap, 0);
                    runtime.keepAlive.push_back(modemTap);
                    rxChannelOut = modemTap;
                }

                runtime.tb->connect(rxChannelOut, 0, rxSink, 0);

                RuntimeContext::ChannelRuntime chRuntime;
                chRuntime.rxXlate = xlate;
                runtime.channels[modemId] = chRuntime;

                runtime.keepAlive.push_back(xlate);
                runtime.keepAlive.push_back(resamp);
                runtime.keepAlive.push_back(rxSink);
            }
        }

        // do we have any TX channels? if so, create the sink block and processing chain for each assigned channel, 
        // then combine the outputs to the SDR sink
        if (hasTx) {
            runtime.sink = osmosdr::sink::make(dev.args);
            runtime.sink->set_sample_rate(dev.sampleRate);
            const double txActualRate = runtime.sink->get_sample_rate();
            if (std::fabs(txActualRate - dev.sampleRate) > 1.0) {
                ::LogWarning(LOG_SDR, "SDR %zu TX sample rate coerced, requested = %0.3f, actual = %0.3f", i, dev.sampleRate, txActualRate);
            }
            else if (m_debug) {
                ::LogInfoEx(LOG_SDR, "SDR %zu TX sample rate, requested = %0.3f, actual = %0.3f", i, dev.sampleRate, txActualRate);
            }
            runtime.sink->set_bandwidth(dev.txBw);
            runtime.sink->set_gain(dev.txGain);
            //runtime.sink->set_freq_corr(dev.freqCorrPpm); // commented out, same reason as RX above
            if (!dev.txAntenna.empty())
                runtime.sink->set_antenna(dev.txAntenna);
            if (dev.txCenter > 0U) {
                // PPM correction here
                runtime.sink->set_center_freq(applyFreqCorrPpm(static_cast<double>(dev.txCenter), dev.freqCorrPpm));
                runtime.appliedTxCenter = dev.txCenter;
            }

            std::vector<gr::basic_block_sptr> carrierOutputs;

            // for each assigned TX channel, create a chain of blocks to resample, rotate, and sum IQ.
            // from the modem processing queue to produce the final output to the SDR sink
            for (uint8_t modemId : txIt->second) {
                auto chIt = m_channels.find(modemId);
                if (chIt == m_channels.end())
                    continue;

                const ChannelState& ch = chIt->second;
                const double offsetHz = static_cast<double>(ch.txFreq) - static_cast<double>(dev.txCenter);

                auto txSrc = ModemTxIqSource::make(this, modemId);

                const unsigned deviceRateInt = asUnsignedRate(dev.sampleRate, 960000U);
                const unsigned modemRateInt = static_cast<unsigned>(MODEM_SAMPLE_RATE);
                const unsigned g = std::gcd(deviceRateInt, modemRateInt);
                const unsigned interp = deviceRateInt / g;
                const unsigned dec = modemRateInt / g;

                auto up = gr::filter::rational_resampler_ccf::make(interp, dec);
                auto rot = gr::blocks::rotator_cc::make(safePhaseInc(offsetHz, dev.sampleRate));
                auto txGate = ModemTxGate::make(this, modemId);

                runtime.tb->connect(txSrc, 0, up, 0);
                runtime.tb->connect(up, 0, rot, 0);
                runtime.tb->connect(rot, 0, txGate, 0);

                RuntimeContext::ChannelRuntime& chRuntime = runtime.channels[modemId];
                chRuntime.txRotator = rot;

                runtime.keepAlive.push_back(txSrc);
                runtime.keepAlive.push_back(up);
                runtime.keepAlive.push_back(rot);
                runtime.keepAlive.push_back(txGate);

                carrierOutputs.push_back(txGate);
            }

            if (!carrierOutputs.empty()) {
                std::vector<gr::basic_block_sptr> mixed = carrierOutputs;

                while (mixed.size() > 1U) {
                    std::vector<gr::basic_block_sptr> next;
                    next.reserve((mixed.size() + 1U) / 2U);

                    // iteratively add pairs of carrier outputs together until we have a single combined output for the SDR sink
                    for (size_t idx = 0U; idx < mixed.size(); idx += 2U) {
                        if (idx + 1U >= mixed.size()) {
                            next.push_back(mixed[idx]);
                            continue;
                        }

                        auto add = gr::blocks::add_cc::make(1U);
                        runtime.tb->connect(mixed[idx], 0, add, 0);
                        runtime.tb->connect(mixed[idx + 1U], 0, add, 1);
                        runtime.keepAlive.push_back(add);
                        next.push_back(add);
                    }

                    mixed.swap(next);
                }

                gr::basic_block_sptr finalOut = mixed.front();
                if (carrierOutputs.size() > 1U) {
                    const float scale = 1.0f / static_cast<float>(carrierOutputs.size());
                    auto scaler = gr::blocks::multiply_const_cc::make(gr_complex(scale, 0.0f));
                    runtime.tb->connect(finalOut, 0, scaler, 0);
                    runtime.tb->connect(scaler, 0, runtime.sink, 0);
                    runtime.keepAlive.push_back(scaler);
                }
                else {
                    runtime.tb->connect(finalOut, 0, runtime.sink, 0);
                }
            }
        }

        try {
            runtime.tb->start();
            runtime.started = true;
            ::LogInfoEx(LOG_SDR, "SDR %zu flowgraph started (RX:%u TX:%u)",
                i,
                hasRx ? 1U : 0U,
                hasTx ? 1U : 0U);
        }
        catch (...) {
            ::LogError(LOG_SDR, "Failed to start GNU Radio flowgraph for SDR %zu", i);
        }

        m_runtime->devices[i] = std::move(runtime);
    }
}

/* Helper to stop the GNU Radio flowgraphs for all SDR devices. */

void RadioManager::stopRadios()
{
    // Stop the runtime, and m_runtime gets set to null afterwards
    stopRuntime(std::move(m_runtime));
}

/* Helper for stopping the individual devices, called from stopRadios() */

void RadioManager::stopRuntime(std::unique_ptr<RuntimeContext> runtime)
{
    if (!m_runtime)
        return;

    // for each device, if its flowgraph is running, stop it and clear all associated blocks and state to release resources
    for (auto& it : runtime->devices) {
        RuntimeContext::DeviceRuntime& dev = it.second;
        if (dev.started && dev.tb) {
            try {
                dev.tb->stop();
                dev.tb->wait();
            }
            catch (...) {
                ::LogWarning(LOG_SDR, "Exception while stopping flowgraph for SDR %zu", it.first);
            }
        }

        dev.started = false;
        dev.keepAlive.clear();
        dev.channels.clear();
        dev.source.reset();
        dev.sink.reset();
        dev.tb.reset();
    }

    m_runtime->devices.clear();
    m_runtime.reset();

    #if defined(HAS_GNURADIO_ZEROMQ)
        stopIqTapPublisher();
    #endif
}

/* Helper to build a batch of retune operations to be performed during the periodic status updates */

std::unique_ptr<RetuneBatch> RadioManager::buildRetuneBatch(bool includeCenters)
{
    // Do nothing if we don't have an active runtime
    if (!m_runtime)
        return nullptr;

    // Start a new batch
    auto batch = std::make_unique<RetuneBatch>();

    // Iterate over each device
    for (size_t i = 0U; i < m_devices.size(); ++i) {
        auto rtIt = m_runtime->devices.find(i);
        if (rtIt == m_runtime->devices.end())
            continue;

        RuntimeContext::DeviceRuntime& rt = rtIt->second;
        const DeviceState& dev = m_devices[i];

        // If we're retuning center frequencies, check if they've changed. We also apply PPM correction here
        if (includeCenters) {
            if (rt.source && dev.rxCenter > 0U && dev.rxCenter != rt.appliedRxCenter) {
                batch->sources.emplace_back(rt.source, applyFreqCorrPpm(static_cast<double>(dev.rxCenter), dev.freqCorrPpm));
                rt.appliedRxCenter = dev.rxCenter;
            }
            if (rt.sink && dev.txCenter > 0U && dev.txCenter != rt.appliedTxCenter) {
                batch->sinks.emplace_back(rt.sink, applyFreqCorrPpm(static_cast<double>(dev.txCenter), dev.freqCorrPpm));
                rt.appliedTxCenter = dev.txCenter;
            }
        }

        // Iterate over each channel and see if the channel frequencies need to be updated
        for (auto& chIt : rt.channels) {
            auto stateIt = m_channels.find(chIt.first);
            if (stateIt == m_channels.end())
                continue;

            const ChannelState& ch = stateIt->second;
            RuntimeContext::ChannelRuntime& chRt = chIt.second;

            if (chRt.rxXlate) {
                const double offsetHz = static_cast<double>(ch.rxFreq) - static_cast<double>(dev.rxCenter) -
                    static_cast<double>(ch.rxAfcOffsetHz);
                batch->xlates.emplace_back(chRt.rxXlate, offsetHz);
            }
            if (chRt.txRotator) {
                const double offsetHz = static_cast<double>(ch.txFreq) - static_cast<double>(dev.txCenter);
                batch->rotators.emplace_back(chRt.txRotator, safePhaseInc(offsetHz, dev.sampleRate));
            }
        }
    }

    return batch;
}

/* Helper for AFC-specific retuning, called from the status update thread */

void RadioManager::applyAfcRetune()
{
    std::lock_guard<std::mutex> returnGuard(m_retuneLock);
    std::unique_ptr<RetuneBatch> batch;
    {
        std::lock_guard<std::mutex> lock(m_lock);
        bool dirty = false;
        for (auto& it : m_channels) {
            if (it.second.afcDirty) {
                it.second.afcDirty = false;
                dirty = true;
            }
        }

        if (dirty)
            batch = buildRetuneBatch(false);
    }

    if (batch)
        runRetuneBatch(*batch);
}

/* Helper to start the radio status publisher thread.*/

void RadioManager::startRadioStatusPublisher()
{
    m_statusThreadStop = false;

#if defined(HAS_GNURADIO_ZEROMQ)
    if (!m_radioStatusPubAddress.empty()) {
        m_zmqContext = ::zmq_ctx_new();
        if (m_zmqContext != nullptr) {
            m_zmqPubSocket = ::zmq_socket(m_zmqContext, ZMQ_PUB);
            if (m_zmqPubSocket != nullptr) {
                const int sndHwm = 2;
                const int linger = 0;
                (void)::zmq_setsockopt(m_zmqPubSocket, ZMQ_SNDHWM, &sndHwm, sizeof(sndHwm));
                (void)::zmq_setsockopt(m_zmqPubSocket, ZMQ_LINGER, &linger, sizeof(linger));

                if (::zmq_bind(m_zmqPubSocket, m_radioStatusPubAddress.c_str()) != 0) {
                    ::LogWarning(LOG_SDR, "RadioManager radio status PUB bind failed for %s", m_radioStatusPubAddress.c_str());
                    ::zmq_close(m_zmqPubSocket);
                    m_zmqPubSocket = nullptr;
                }
                else {
                    ::LogInfoEx(LOG_SDR, "RadioManager radio status PUB enabled (%s)", m_radioStatusPubAddress.c_str());
                }
            }
        }

        if (m_zmqPubSocket == nullptr && m_zmqContext != nullptr) {
            ::zmq_ctx_term(m_zmqContext);
            m_zmqContext = nullptr;
        }
    }
#else
    if (!m_radioStatusPubAddress.empty()) {
        ::LogWarning(LOG_SDR, "radioStatusPubAddress is configured, but this build has no gnuradio-zeromq support");
    }
#endif

    m_statusThread = std::thread([this]() {
        while (!m_statusThreadStop.load()) {
            publishRadioStatus();
            applyAfcRetune();
            std::this_thread::sleep_for(std::chrono::milliseconds(STATUS_PUBLISH_INTERVAL_MS));
        }
    });
}

/* Helper to stop the radio status publisher thread. */

void RadioManager::stopRadioStatusPublisher()
{
    m_statusThreadStop = true;

    if (m_statusThread.joinable())
        m_statusThread.join();

#if defined(HAS_GNURADIO_ZEROMQ)
    if (m_zmqPubSocket != nullptr) {
        ::zmq_close(m_zmqPubSocket);
        m_zmqPubSocket = nullptr;
    }

    if (m_zmqContext != nullptr) {
        ::zmq_ctx_term(m_zmqContext);
        m_zmqContext = nullptr;
    }
#endif
}

/* Helper to publish the radio status of the RadioManager. */

void RadioManager::publishRadioStatus()
{
    std::string payload;

    {
        std::lock_guard<std::mutex> lock(m_lock);
        logRadioDiagnostics(monotonicMs());
        payload = buildRadioStatusJson();
    }

#if defined(HAS_GNURADIO_ZEROMQ)
    if (m_zmqPubSocket != nullptr) {
        std::string statusPubTopic = RADIO_STATUS_TOPIC_FIXED;
        (void)::zmq_send(m_zmqPubSocket, statusPubTopic.data(), statusPubTopic.size(), ZMQ_SNDMORE);
        (void)::zmq_send(m_zmqPubSocket, payload.data(), payload.size(), 0);
    }
#else
    (void)payload;
#endif
}

/* Helper to build a JSON string representing the current radio status of the RadioManager. */

std::string RadioManager::buildRadioStatusJson() const
{
    /*
    ** bryanb: we're doing this by hand instead of via json.h because its faster -- if not more dirty
    ** to hand craft the JSON
    */

    std::ostringstream ss;
    ss << "{";
        ss << "\"devices\":[";

    // for each device, include its index, sample rate, current center frequencies, and count of assigned RX and TX channels
    for (size_t i = 0U; i < m_devices.size(); ++i) {
        const DeviceState& dev = m_devices[i];
        if (i > 0U)
            ss << ",";

        ss << "{";
            ss << "\"index\":" << dev.index << ",";
            ss << "\"sampleRate\":" << dev.sampleRate << ",";
            ss << "\"rxCenter\":" << dev.rxCenter << ",";
            ss << "\"txCenter\":" << dev.txCenter << ",";
            ss << "\"assignedRxChannels\":" << dev.assignedRxChannels << ",";
            ss << "\"assignedTxChannels\":" << dev.assignedTxChannels;
        ss << "}";
    }

        ss << "],";
        ss << "\"channelSampleRate\":" << MODEM_SAMPLE_RATE << ",";
        ss << "\"channels\":[";

    // for each channel, include its modem ID, current RX and TX queue sizes in samples, the depth of the delayed 
    // control queue, the computed control lag in samples, the current TX phase accumulator value, counts of shim input 
    // and zero fill samples for TX and shim samples and statistics for RX
    bool firstChannel = true;
    for (const auto& it : m_channels) {
        const ChannelState& ch = it.second;
        if (!firstChannel)
            ss << ",";
        firstChannel = false;

        const size_t delayedDepth = ch.delayedControl.size();
        const long long controlLag = (delayedDepth > CONTROL_DELAY_SAMPLES) ? static_cast<long long>(delayedDepth - CONTROL_DELAY_SAMPLES) : 0LL;

        ss << "{";
            ss << "\"modemId\":" << static_cast<unsigned>(ch.modemId) << ",";
            ss << "\"rxDevice\":" << ch.rxDevice << ",";
            ss << "\"txDevice\":" << ch.txDevice << ",";
            ss << "\"rxFreq\":" << ch.rxFreq << ",";
            ss << "\"txFreq\":" << ch.txFreq << ",";
            ss << "\"txQueueSamples\":" << ch.txSampleQueue.size() << ",";
            ss << "\"rxQueueSamples\":" << ch.rxSampleQueue.size() << ",";
            ss << "\"delayedControlDepth\":" << delayedDepth << ",";
            ss << "\"maxDelayedControlDepth\":" << ch.maxDelayedControlDepth << ",";
            ss << "\"controlLagSamples\":" << controlLag << ",";
            ss << "\"txPhase\":" << ch.txPhase << ",";
            ss << "\"txInputSamples\":" << ch.txInputSamples << ",";
            ss << "\"txZeroFillSamples\":" << ch.txZeroFillSamples << ",";
            ss << "\"rxSamples\":" << ch.rxSamples << ",";
            ss << "\"rxRssiClampSamples\":" << ch.rxRssiClampSamples << ",";
            ss << "\"rxRawRssiMin\":" << ch.rxRawRssiMin << ",";
            ss << "\"rxRawRssiMax\":" << ch.rxRawRssiMax << ",";
            ss << "\"rxSampleAbsPeak\":" << ch.rxSampleAbsPeak << ",";
            ss << "\"rxControlAlignedSamples\":" << ch.rxControlAlignedSamples << ",";
            ss << "\"rxControlDeferredSamples\":" << ch.rxControlDeferredSamples;
        ss << "}";
    }

        ss << "]";
    ss << "}";
    return ss.str();
}

/* Helper to log radio diagnostics at regular intervals. */

void RadioManager::logRadioDiagnostics(uint64_t nowMs)
{
    if (!m_debug)
        return;

    if (m_lastDiagnosticsLogMs != 0U && (nowMs - m_lastDiagnosticsLogMs) < DIAGNOSTICS_LOG_INTERVAL_MS)
        return;

    m_lastDiagnosticsLogMs = nowMs;

    ::LogInfoEx(LOG_SDR, "RadioManager DIAGNOSTICS, devices = %zu, channels = %zu", m_devices.size(), m_channels.size());
    // for each channel, log the current RX and TX queue sizes in bytes and samples, the total dropped bytes for RX and TX, 
    // the assigned device indices and frequencies, the computed center frequencies and offsets from center, and whether 
    // the channel is currently active for transmission
    for (const auto& it : m_channels) {
        const ChannelState& ch = it.second;

        uint32_t rxCenter = 0U;
        uint32_t txCenter = 0U;
        if (ch.rxDevice >= 0 && static_cast<size_t>(ch.rxDevice) < m_devices.size())
            rxCenter = m_devices[static_cast<size_t>(ch.rxDevice)].rxCenter;
        if (ch.txDevice >= 0 && static_cast<size_t>(ch.txDevice) < m_devices.size())
            txCenter = m_devices[static_cast<size_t>(ch.txDevice)].txCenter;

        const int64_t rxOffset = (rxCenter > 0U && ch.rxFreq > 0U) ? static_cast<int64_t>(ch.rxFreq) - static_cast<int64_t>(rxCenter) : 0LL;
        const int64_t txOffset = (txCenter > 0U && ch.txFreq > 0U) ? static_cast<int64_t>(ch.txFreq) - static_cast<int64_t>(txCenter) : 0LL;

        const size_t rxQueueSamples = ch.rxSampleQueue.size();
        const size_t txQueueSamples = ch.txSampleQueue.size();
        const size_t rxQueueBytes = rxQueueSamples * sizeof(int16_t);
        const size_t txQueueBytes = txQueueSamples * sizeof(int16_t);

        const size_t delayedDepth = ch.delayedControl.size();
        const long long controlLag = (delayedDepth > CONTROL_DELAY_SAMPLES) ? static_cast<long long>(delayedDepth - CONTROL_DELAY_SAMPLES) : 0LL;

        ::LogInfoEx(LOG_SDR, "Modem %u DIAGNOSTICS, rxQ = %zuB/%zuS, txQ = %zuB/%zuS, dropRx = %lluB, dropTx = %lluB, rxDev = %d, rxFreq = %u, rxCenter = %u, rxOff = %lld, rxComp = %d, rxAFC = %d, afcOn=%u, txDev = %d, txFreq = %u, txCenter = %u, txOff = %lld, txActive = %u, dlyCtl = %zu, dlyCtlMax = %zu, ctlLag = %lld, txPhase = %u, txIn = %llu, txZero = %llu, rxShim = %llu, rxClamp = %llu, rxRawMin = %u, rxRawMax = %u, rxPeak = %u, rxCtlAlign = %llu, rxCtlDef = %llu",
            ch.modemId, rxQueueBytes, rxQueueSamples, txQueueBytes, txQueueSamples,static_cast<unsigned long long>(ch.droppedRxBytes), static_cast<unsigned long long>(ch.droppedTxBytes), ch.rxDevice,
            ch.rxFreq, rxCenter, static_cast<long long>(rxOffset), ch.rxHostFreqOffsetCompHz, ch.rxAfcOffsetHz, ch.afcEnable ? 1U : 0U, ch.txDevice, ch.txFreq, txCenter, static_cast<long long>(txOffset), ch.txActive ? 1U : 0U,
            delayedDepth, ch.maxDelayedControlDepth, controlLag, ch.txPhase, static_cast<unsigned long long>(ch.txInputSamples),
            static_cast<unsigned long long>(ch.txZeroFillSamples), static_cast<unsigned long long>(ch.rxSamples), static_cast<unsigned long long>(ch.rxRssiClampSamples),
            ch.rxRawRssiMin, ch.rxRawRssiMax, static_cast<unsigned>(ch.rxSampleAbsPeak),
            static_cast<unsigned long long>(ch.rxControlAlignedSamples), static_cast<unsigned long long>(ch.rxControlDeferredSamples));
    }
}
