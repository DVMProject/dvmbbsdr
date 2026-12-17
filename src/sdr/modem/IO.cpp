// SPDX-License-Identifier: GPL-2.0-only
/*
 * Digital Voice Modem - Baseband SDR RF Runtime
 * GPLv2 Open Source. Use is subject to license terms.
 * DO NOT ALTER OR REMOVE COPYRIGHT NOTICES OR THIS FILE HEADER.
 *
 *  Copyright (C) 2015,2016,2017 Jonathan Naylor, G4KLX
 *  Copyright (C) 2015 Jim Mclaughlin, KI6ZUM
 *  Copyright (C) 2016 Colin Durbridge, G4EML
 *  Copyright (C) 2017-2026 Bryan Biedenkapp, N2PLL
 *
 */
#include "modem/IO.h"
#include "modem/Modem.h"
#include "modem/arm_math.h"
#include "radio/RadioManager.h"
#include "common/Log.h"

#include <unistd.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <algorithm>
#include <chrono>

using namespace modem;

// ---------------------------------------------------------------------------
//  Constants
// ---------------------------------------------------------------------------

#define RX_RF_REPORT_INTERVAL_MS 1000U

#define TX_FRAME_SAMPLES 720U                           // 30 ms at 24 kHz modem sample rate
#define TX_QUEUE_TARGET_SAMPLES (TX_FRAME_SAMPLES * 2U) // target TX buffer size in samples, ~60ms
#define TX_HANG_MS 250U                                 // hold TX across short producer gaps

#define RX_DEBUG_LOG_INTERVAL_MS 500U

#define RX_MODEM_SAMPLE_RATE 24000U
#define RX_MAX_BLOCKS_PER_PROCESS 720U     // process up to 30 ms of samples per call to keep latency low
#define RX_SAMPLE_BUDGET_MAX 700U          // max samples to buffer before we start dropping 

// Generated using rcosdesign(0.2, 8, 5, 'sqrt') in MATLAB
static q15_t RRC_0_2_FILTER[] = {
    401, 104, -340, -731, -847, -553, 112, 909, 1472, 1450, 683, -675, -2144, -3040, -2706, -770, 2667, 6995,
    11237, 14331, 15464, 14331, 11237, 6995, 2667, -770, -2706, -3040, -2144, -675, 683, 1450, 1472, 909, 112,
    -553, -847, -731, -340, 104, 401, 0 };
const uint16_t RRC_0_2_FILTER_LEN = 42U;

// One symbol boxcar filter
#if defined(P25_RX_NORMAL_BOXCAR)
static q15_t BOXCAR_5_FILTER[] = { 12000, 12000, 12000, 12000, 12000, 0 };
#endif
#if defined(P25_RX_NARROW_BOXCAR)
static q15_t BOXCAR_5_FILTER[] = { 8000, 8000, 8000, 8000, 8000, 0 };
#endif
const uint16_t BOXCAR_5_FILTER_LEN = 6U;

#if defined(NXDN_BOXCAR_FILTER)
// One symbol boxcar filter
static q15_t BOXCAR_10_FILTER[] = { 6000, 6000, 6000, 6000, 6000, 6000, 6000, 6000, 6000, 6000 };
const uint16_t BOXCAR_10_FILTER_LEN = 10U;
#else
// Generated using rcosdesign(0.2, 8, 10, 'sqrt') in MATLAB
static q15_t NXDN_0_2_FILTER[] = {
    284, 198, 73, -78, -240, -393, -517, -590, -599, -533, -391, -181, 79, 364, 643, 880, 1041, 1097, 1026, 819,
    483, 39, -477, -1016, -1516, -1915, -2150, -2164, -1914, -1375, -545, 557, 1886, 3376, 4946, 6502, 7946, 9184,
    10134, 10731, 10935, 10731, 10134, 9184, 7946, 6502, 4946, 3376, 1886, 557, -545, -1375, -1914, -2164, -2150,
    -1915, -1516, -1016, -477, 39, 483, 819, 1026, 1097, 1041, 880, 643, 364, 79, -181, -391, -533, -599, -590,
    -517, -393, -240, -78, 73, 198, 284, 0
};
const uint16_t NXDN_0_2_FILTER_LEN = 82U;

static q15_t NXDN_ISINC_FILTER[] = {
    790, -1085, -1073, -553, 747, 2341, 3156, 2152, -893, -4915, -7834, -7536, -3102, 4441, 12354, 17394, 17394,
    12354, 4441, -3102, -7536, -7834, -4915, -893, 2152, 3156, 2341, 747, -553, -1073, -1085, 790
};
const uint16_t NXDN_ISINC_FILTER_LEN = 32U;
#endif

// Generated using [b, a] = butter(1, 0.001) in MATLAB
static q31_t DC_FILTER[] = { 3367972, 0, 3367972, 0, 2140747704, 0 }; // {b0, 0, b1, b2, -a1, -a2}
const uint32_t DC_FILTER_STAGES = 1U; // One Biquad stage

// ---------------------------------------------------------------------------
//  Global Functions
// ---------------------------------------------------------------------------

/**
 * @brief Helper to get current monotonic time in milliseconds.
 * @returns Current monotonic time in milliseconds.
 */
uint64_t monotonicMs()
{
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
}

// ---------------------------------------------------------------------------
//  Public Class Members
// ---------------------------------------------------------------------------

/* Initializes a new instance of the IO class. */

IO::IO(modem::Modem* modem, bool debug) :
    m_modem(modem),
    m_started(false),
    m_rxBuffer(RX_RINGBUFFER_SIZE),
    m_txBuffer(TX_RINGBUFFER_SIZE),
    m_rssiBuffer(RX_RINGBUFFER_SIZE),
    m_rrc_0_2_Filter(),
    m_boxcar_5_Filter(),
    m_dcFilter(),
    m_rrc_0_2_State(),
    m_boxcar_5_State(),
    m_dcState(),
    m_pttInvert(false),
    m_rxLevel(128 * 128),
    m_rxInvert(false),
    m_txInvert(false),
    m_cwIdTXLevel(128 * 128),
    m_dmrTXLevel(128 * 128),
    m_p25TXLevel(128 * 128),
    m_nxdnTXLevel(128 * 128),
    m_detect(false),
    m_adcOverflow(0U),
    m_dacOverflow(0U),
    m_watchdog(0U),
    m_lockout(false),
    m_rxFrequency(DEFAULT_FREQUENCY),
    m_txFrequency(DEFAULT_FREQUENCY),
    m_rfPower(0U),
    m_threadTx(),
    m_txLock(),
    m_threadRx(),
    m_rxLock(),
    m_threadStatus(),
    m_audioBufTx(),
    m_audioBufRx(),
    m_txLastActivityMs(0U),
    m_abort(false),
    m_rxRfLastDataMs(0U),
    m_rxRfLastReportMs(0U),
    m_rxRfBytes(0U),
    m_rxRfBursts(0U),
    m_lastRxDebugLogMs(0),
    m_lastRxDrainLimitLogMs(0),
    m_lastRxBudgetUpdateMs(0),
    m_rxSampleBudget(0),
    m_cosPrev(false),
    m_cosInt(false),
    m_pttPrev(false),
    m_ptt(false),
    m_dmrModeToggle(false),
    m_dmrMode(false),
    m_p25ModeToggle(false),
    m_p25Mode(false),
    m_nxdnModeToggle(false),
    m_nxdnMode(false),
    m_debug(debug)
{
    ::memset(m_rrc_0_2_State, 0x00U, 70U * sizeof(q15_t));
    ::memset(m_boxcar_5_State, 0x00U, 30U * sizeof(q15_t));

    ::memset(m_dcState, 0x00U, 4U * sizeof(q31_t));

    m_rrc_0_2_Filter.numTaps = RRC_0_2_FILTER_LEN;
    m_rrc_0_2_Filter.pState = m_rrc_0_2_State;
    m_rrc_0_2_Filter.pCoeffs = RRC_0_2_FILTER;

    m_boxcar_5_Filter.numTaps = BOXCAR_5_FILTER_LEN;
    m_boxcar_5_Filter.pState = m_boxcar_5_State;
    m_boxcar_5_Filter.pCoeffs = BOXCAR_5_FILTER;

#if NXDN_BOXCAR_FILTER
    ::memset(m_boxcar_10_State, 0x00U, 40U * sizeof(q15_t));
    
    m_boxcar_10_Filter.numTaps = BOXCAR10_FILTER_LEN;
    m_boxcar_10_Filter.pState  = m_boxcar_10_State;
    m_boxcar_10_Filter.pCoeffs = BOXCAR10_FILTER;
#else
    ::memset(m_nxdn_0_2_State, 0x00U, 110U * sizeof(q15_t));
    ::memset(m_nxdn_ISinc_State, 0x00U, 60U * sizeof(q15_t));

    m_nxdn_0_2_Filter.numTaps = NXDN_0_2_FILTER_LEN;
    m_nxdn_0_2_Filter.pState  = m_nxdn_0_2_State;
    m_nxdn_0_2_Filter.pCoeffs = NXDN_0_2_FILTER;
    
    m_nxdn_ISinc_Filter.numTaps = NXDN_ISINC_FILTER_LEN;
    m_nxdn_ISinc_Filter.pState  = m_nxdn_ISinc_State;
    m_nxdn_ISinc_Filter.pCoeffs = NXDN_ISINC_FILTER;
#endif

    m_dcFilter.numStages = DC_FILTER_STAGES;
    m_dcFilter.pState = m_dcState;
    m_dcFilter.pCoeffs = DC_FILTER;
    m_dcFilter.postShift = 0;
}

/* Finalizes a instance of the IO class. */

IO::~IO()
{
    m_abort = true;

    if (m_threadTx) {
        ::pthread_join(m_threadTx, NULL);
    }

    if (m_threadRx) {
        ::pthread_join(m_threadRx, NULL);
    }

    if (m_threadStatus) {
        ::pthread_join(m_threadStatus, NULL);
    }

    ::pthread_mutex_destroy(&m_txLock);
    ::pthread_mutex_destroy(&m_rxLock);
}

/* Starts air interface sampler. */

void IO::start()
{
    if (m_started)
        return;

    startInt();

    m_started = true;

    // W3AXL - commented this out so the watchdog doesn't start until the first frame is handled
    //m_lastHostPollMs = monotonicMs();

    setMode();
}

/* Process samples from air interface. */

void IO::process()
{
    if (m_started) {
        // Two seconds timeout
        if (watchdogExpired()) {
            if (m_modem->m_modemState == STATE_DMR || m_modem->m_modemState == STATE_P25 || m_modem->m_modemState == STATE_NXDN) {
                if (m_modem->m_modemState == STATE_DMR && m_modem->m_tx)
                    m_modem->m_dmrTX.setStart(false);
                ::LogInfoEx(LOG_SERIAL, "IO::process()", "state %u -> %u", m_modem->m_modemState, STATE_IDLE);
                m_modem->m_modemState = STATE_IDLE;
                setMode();
            }

            resetWatchdog();
        }
    }
    else {
        return;
    }

    // Check if RX samples are available
    auto rxAvailable = [this]() -> uint16_t {
        ::pthread_mutex_lock(&m_rxLock);
        const uint16_t n = m_rxBuffer.getData();
        ::pthread_mutex_unlock(&m_rxLock);
        return n;
    };

    // use the COS line to lockout the modem
    if (m_modem->m_cosLockoutEnable) {
        m_lockout = getCOSInt();
    }

    // We have a pending TX if our TX buffer has samples
    bool hasPendingTxRing = false;
    // We have a staged TX if the modem has samples to give us
    bool hasStagedTx = false;
    // Lock and check both
    ::pthread_mutex_lock(&m_txLock);
    hasPendingTxRing = (m_txBuffer.getData() > 0U);
    hasStagedTx = !m_audioBufTx.empty();
    ::pthread_mutex_unlock(&m_txLock);

    if (m_modem->m_tx) {
        if (!hasPendingTxRing) {
            const uint64_t nowMs = monotonicMs();
            const bool txHangExpired = (m_txLastActivityMs == 0U) || ((nowMs - m_txLastActivityMs) >= TX_HANG_MS);

            if (txHangExpired) {
                // Zero-pad and send the last partial frame instead of discarding it
                if (hasStagedTx) {
                    ::pthread_mutex_lock(&m_txLock);
                    // Pad the arrays
                    m_audioBufTx.resize(TX_FRAME_SAMPLES, 0);
                    m_controlBufTx.resize(TX_FRAME_SAMPLES, MARK_NONE);
                    // new IQ padding
                    if (!m_modem->m_legacyMode) {
                        // we pad with an unmodulated carrier
                        const std::complex<float> hold = m_iqBufTx.empty() ? std::complex<float>(1.0f, 0.0f) : m_iqBufTx.back();
                        m_iqBufTx.resize(TX_FRAME_SAMPLES, hold);
                    }
                    // Transmit
                    m_modem->transmitRFSamples(
                        reinterpret_cast<const int16_t*>(m_audioBufTx.data()),
                        m_controlBufTx.data(),
                        TX_FRAME_SAMPLES,
                        m_modem->m_legacyMode ? nullptr : m_iqBufTx.data()  // if we're using the new IQ modulation, send IQ data otherwise set IQ to null
                    );
                    // Clear the buffers
                    m_audioBufTx.clear();
                    m_controlBufTx.clear();
                    m_iqBufTx.clear();
                    ::pthread_mutex_unlock(&m_txLock);
                }
                else if (m_modem->getTxQueueDepth() == 0U) {
                    // Everything has been played out, so reset it
                    m_modem->m_tx = false;
                    m_modem->setModemTxActive(false);
                    if (m_debug)
                        ::LogDebugEx(LOG_SDR, "IO::process()", "no Tx data, TX OFF");
                    setPTTInt(m_pttInvert ? true : false);
                }
            }
        }
    } else {
        m_modem->setModemTxActive(false);
    }

    const uint64_t nowBudgetMs = monotonicMs();
    if (m_lastRxBudgetUpdateMs == 0U)
        m_lastRxBudgetUpdateMs = nowBudgetMs;

    uint64_t elapsedMs = nowBudgetMs - m_lastRxBudgetUpdateMs;
    m_lastRxBudgetUpdateMs = nowBudgetMs;
    if (elapsedMs > 100U)
        elapsedMs = 100U;

    m_rxSampleBudget += static_cast<uint32_t>(elapsedMs * (RX_MODEM_SAMPLE_RATE / 1000U));
    if (m_rxSampleBudget > RX_SAMPLE_BUDGET_MAX)
        m_rxSampleBudget = RX_SAMPLE_BUDGET_MAX;

    uint32_t drainedBlocks = 0U;
    for (; drainedBlocks < RX_MAX_BLOCKS_PER_PROCESS && m_rxSampleBudget >= RX_BLOCK_SIZE && m_rxBuffer.getData() >= RX_BLOCK_SIZE;
        drainedBlocks++) {
        m_rxSampleBudget -= RX_BLOCK_SIZE;

        q15_t raw[RX_BLOCK_SIZE];
        uint8_t control[RX_BLOCK_SIZE];
        uint16_t rssi[RX_BLOCK_SIZE];
        std::complex<float> iq[RX_BLOCK_SIZE];

        // Pull the whole RX sample block under one mutex lock
        ::pthread_mutex_lock(&m_rxLock);
        for (uint16_t i = 0U; i < RX_BLOCK_SIZE; i++) {
            raw[i] = 0;
            control[i] = MARK_NONE;
            rssi[i] = 0U;
            m_rxBuffer.get(raw[i], control[i]);
            m_rssiBuffer.get(rssi[i]);
            // Get IQ samples if we have them
            if (!m_iqBuffer.empty()) {
                iq[i] = m_iqBuffer.front();
                m_iqBuffer.pop_front();
            }
            // Otherwise populate the queue with 0s
            else {
                iq[i] = std::complex<float>(0.0f, 0.0f);
            }
        }
        ::pthread_mutex_unlock(&m_rxLock);

        // Copy samples after we unlock
        q15_t samples[RX_BLOCK_SIZE];
        for (uint16_t i = 0U; i < RX_BLOCK_SIZE; i++) {
            const q15_t sample = raw[i];

            // Detect ADC overflow.
            if (m_detect && (sample == 0U || sample == 4095U))
                m_adcOverflow++;

            q31_t res1 = sample * m_rxLevel;
            samples[i] = q15_t(__SSAT((res1 >> 15), 16));

            if (m_debug && rssi[i] > 1024) {
                const uint64_t nowMs = monotonicMs();
                if (m_lastRxDebugLogMs == 0U || (nowMs - m_lastRxDebugLogMs) >= RX_DEBUG_LOG_INTERVAL_MS) {
                    m_lastRxDebugLogMs = nowMs;
                    ::LogDebugEx(LOG_SDR, "IO::interruptRx()", "Modem %u (%s) RX SAMPLE, sample = %d, scaled = %d, control = %u, rssi = %u, rxLvlQ15 = %d",
                        m_modem->m_modemId, m_modem->m_modemPty.c_str(), sample, samples[i], control[i], rssi[i], m_rxLevel);
                }
            }
        }

        if (m_lockout)
            return;

        q15_t dcSamples[RX_BLOCK_SIZE];
        if (m_modem->m_dcBlockerEnable) {
            q31_t q31Samples[RX_BLOCK_SIZE];

            ::arm_q15_to_q31(samples, q31Samples, RX_BLOCK_SIZE);

            q31_t dcValues[RX_BLOCK_SIZE];
            ::arm_biquad_cascade_df1_q31(&m_dcFilter, q31Samples, dcValues, RX_BLOCK_SIZE);

            q31_t dcLevel = 0;
            for (uint8_t i = 0U; i < RX_BLOCK_SIZE; i++)
                dcLevel += dcValues[i];
            dcLevel /= RX_BLOCK_SIZE;

            q15_t offset = q15_t(__SSAT((dcLevel >> 16), 16));;

            for (uint8_t i = 0U; i < RX_BLOCK_SIZE; i++)
                dcSamples[i] = samples[i] - offset;
        }

        /** Idle Modem State */
        if (m_modem->m_modemState == STATE_IDLE) {
            /** Project 25 */
            if (m_modem->m_p25Enable) {
                // Legacy demod path
                if (m_modem->m_legacyMode) {
                    q15_t c4fmSamples[RX_BLOCK_SIZE];
                    if (m_modem->m_dcBlockerEnable) {
                        ::arm_fir_fast_q15(&m_boxcar_5_Filter, dcSamples, c4fmSamples, RX_BLOCK_SIZE);
                    }
                    else {
                        ::arm_fir_fast_q15(&m_boxcar_5_Filter, samples, c4fmSamples, RX_BLOCK_SIZE);
                    }

                    m_modem->m_p25RX.samples(c4fmSamples, rssi, RX_BLOCK_SIZE);
                }
                // New demod path
                else {
                    m_modem->m_p25FDMARX.process(iq, RX_BLOCK_SIZE);
                }
            }

            /** Digital Mobile Radio */
            if (m_modem->m_dmrEnable) {
                q15_t c4fmSamples[RX_BLOCK_SIZE];
                ::arm_fir_fast_q15(&m_rrc_0_2_Filter, samples, c4fmSamples, RX_BLOCK_SIZE);

                if (m_modem->m_dmrEnable) {
                    if (m_modem->m_duplex)
                        m_modem->m_dmrIdleRX.samples(c4fmSamples, RX_BLOCK_SIZE);
                    else
                        m_modem->m_dmrDMORX.samples(c4fmSamples, rssi, RX_BLOCK_SIZE);
                }
            }

            /** Next Generation Digital Narrowband */
            if (m_modem->m_nxdnEnable) {
                q15_t c4fmSamples[RX_BLOCK_SIZE];
#if NXDN_BOXCAR_FILTER
                if (m_modem->m_dcBlockerEnable) {
                    ::arm_fir_fast_q15(&m_boxcar_10_Filter, dcSamples, c4fmSamples, RX_BLOCK_SIZE);
                }
                else {
                    ::arm_fir_fast_q15(&m_boxcar_10_Filter, samples, c4fmSamples, RX_BLOCK_SIZE);
                }
#else
                q15_t c4fmRCSamples[RX_BLOCK_SIZE];
                if (m_modem->m_dcBlockerEnable) {
                    ::arm_fir_fast_q15(&m_nxdn_0_2_Filter, dcSamples, c4fmRCSamples, RX_BLOCK_SIZE);
                }
                else {
                    ::arm_fir_fast_q15(&m_nxdn_0_2_Filter, samples, c4fmRCSamples, RX_BLOCK_SIZE);
                }

                ::arm_fir_fast_q15(&m_nxdn_ISinc_Filter, c4fmRCSamples, c4fmSamples, RX_BLOCK_SIZE);
#endif
                m_modem->m_nxdnRX.samples(c4fmSamples, rssi, RX_BLOCK_SIZE);
            }
        }
        else if (m_modem->m_modemState == STATE_DMR) {        // DMR State
            /** Digital Mobile Radio */
            if (m_modem->m_dmrEnable) {
                q15_t c4fmSamples[RX_BLOCK_SIZE];
                ::arm_fir_fast_q15(&m_rrc_0_2_Filter, samples, c4fmSamples, RX_BLOCK_SIZE);

                if (m_modem->m_duplex) {
                    // If the transmitter isn't on, use the DMR idle RX to detect the wakeup CSBKs
                    if (m_modem->m_tx)
                        m_modem->m_dmrRX.samples(c4fmSamples, rssi, control, RX_BLOCK_SIZE);
                    else
                        m_modem->m_dmrIdleRX.samples(c4fmSamples, RX_BLOCK_SIZE);
                }
                else {
                    m_modem->m_dmrDMORX.samples(c4fmSamples, rssi, RX_BLOCK_SIZE);
                }
            }
        }
        else if (m_modem->m_modemState == STATE_P25) {        // P25 State
            /** Project 25 */
            if (m_modem->m_p25Enable) {
                // Same legacy/new code paths as above
                if (m_modem->m_legacyMode) {
                    q15_t c4fmSamples[RX_BLOCK_SIZE];
                    if (m_modem->m_dcBlockerEnable) {
                        ::arm_fir_fast_q15(&m_boxcar_5_Filter, dcSamples, c4fmSamples, RX_BLOCK_SIZE);
                    }
                    else {
                        ::arm_fir_fast_q15(&m_boxcar_5_Filter, samples, c4fmSamples, RX_BLOCK_SIZE);
                    }

                    m_modem->m_p25RX.samples(c4fmSamples, rssi, RX_BLOCK_SIZE);
                }
                else {
                    m_modem->m_p25FDMARX.process(iq, RX_BLOCK_SIZE);
                }
            }
        }
        else if (m_modem->m_modemState == STATE_NXDN) {       // NXDN State
            /** Next Generation Digital Narrowband */
            if (m_modem->m_nxdnEnable) {
                q15_t c4fmSamples[RX_BLOCK_SIZE];
#if NXDN_BOXCAR_FILTER
                if (m_modem->m_dcBlockerEnable) {
                    ::arm_fir_fast_q15(&m_boxcar_10_Filter, dcSamples, c4fmSamples, RX_BLOCK_SIZE);
                }
                else {
                    ::arm_fir_fast_q15(&m_boxcar_10_Filter, samples, c4fmSamples, RX_BLOCK_SIZE);
                }
#else
                q15_t c4fmRCSamples[RX_BLOCK_SIZE];
                if (m_modem->m_dcBlockerEnable) {
                    ::arm_fir_fast_q15(&m_nxdn_0_2_Filter, dcSamples, c4fmRCSamples, RX_BLOCK_SIZE);
                }
                else {
                    ::arm_fir_fast_q15(&m_nxdn_0_2_Filter, samples, c4fmRCSamples, RX_BLOCK_SIZE);
                }

                ::arm_fir_fast_q15(&m_nxdn_ISinc_Filter, c4fmRCSamples, c4fmSamples, RX_BLOCK_SIZE);
#endif
                m_modem->m_nxdnRX.samples(c4fmSamples, rssi, RX_BLOCK_SIZE);
            }
        }
        else if (m_modem->m_modemState == STATE_RSSI_CAL) {
            m_modem->m_calRSSI.samples(rssi, RX_BLOCK_SIZE);
        }
    }

    if (m_debug && (drainedBlocks >= RX_MAX_BLOCKS_PER_PROCESS || (rxAvailable() >= RX_BLOCK_SIZE && m_rxSampleBudget < RX_BLOCK_SIZE))) {
        const uint64_t nowMs = monotonicMs();
        if (m_lastRxDrainLimitLogMs == 0U || (nowMs - m_lastRxDrainLimitLogMs) >= 1000U) {
            m_lastRxDrainLimitLogMs = nowMs;
            ::LogDebugEx(LOG_SDR, "IO::process()", "Modem %u (%s) RX drain limited, drainedBlocks = %u, budgetSamples = %u, pendingSamples = %u",
                m_modem->m_modemId, m_modem->m_modemPty.c_str(), drainedBlocks, m_rxSampleBudget, rxAvailable());
        }
    }
}

/* Write samples to air interface. */

void IO::write(DVM_STATE mode, q15_t* samples, uint16_t length, const uint8_t* control)
{
    if (!m_started)
        return;

    if (m_lockout)
        return;

    // Switch the transmitter on if needed
    if (!m_modem->m_tx) {
        m_modem->m_tx = true;
        m_modem->setModemTxActive(true);
        m_txLastActivityMs = monotonicMs();

        if (m_debug)
            ::LogDebugEx(LOG_SDR, "IO::write()", "TX ON, first sample written");
        setPTTInt(m_pttInvert ? false : true);
    }

    q15_t txLevel = 0;
    switch (mode) {
    case STATE_DMR:
        txLevel = m_dmrTXLevel;
        break;
    case STATE_P25:
        txLevel = m_p25TXLevel;
        break;
    case STATE_NXDN:
        txLevel = m_nxdnTXLevel;
        break;
    default:
        txLevel = m_cwIdTXLevel;
        break;
    }

    // Prepare an array for scaled samples when using the new IQ modulation
    std::vector<int16_t> scaled;
    if (!m_modem->m_legacyMode)
        scaled.reserve(length);

    // TX ring is consumed by the dedicated TX thread; writes must be serialized
    // with reads to prevent ring index corruption under load.
    ::pthread_mutex_lock(&m_txLock);
    for (uint16_t i = 0U; i < length; i++) {
        q31_t res1 = samples[i] * txLevel;
        q15_t res2 = q15_t(__SSAT((res1 >> 15), 16));

        // If we're not in legacy modulation mode, push the scaled samples right away
        if (!m_modem->m_legacyMode)
            scaled.push_back(res2);

        // Detect DAC overflow.
        if (res2 >= 4095 || res2 <= -4095)
            m_dacOverflow++;

        if (control == NULL)
            m_txBuffer.put(res2, MARK_NONE);
        else
            m_txBuffer.put(res2, control[i]);
    }
    // New IQ TX routine
    if (!m_modem->m_legacyMode) {
        // frequency domain samples (DMR, NXDN, CW ID): integrate to IQ so the complex lane stays in step with the ring
        std::vector<std::complex<float>> iq(length);
        radio::RadioManager::instance().fmSamplesToIq(m_modem->m_modemId, scaled.data(), iq.data(), length);
        for (uint16_t i = 0U; i < length; i++)
            m_iqTxQueue.push_back(iq[i]);
    }
    ::pthread_mutex_unlock(&m_txLock);

    m_txLastActivityMs = monotonicMs();
}

/* Write complex IQ samples to the SDR */

void IO::writeIq(const std::complex<float>* iq, uint16_t length)
{
    if (!m_started)
        return;

    if (m_lockout)
        return;

    setTransmit();      // no-op if already transmitting

    // the int16 ring carries a placeholder per sample (pacing, free space, control marks); the complex sample travels in m_iqTxQueue
    ::pthread_mutex_lock(&m_txLock);
    for (uint16_t i = 0U; i < length; i++) {
        m_txBuffer.put(0, MARK_NONE);
        m_iqTxQueue.push_back(iq[i]);
    }
    ::pthread_mutex_unlock(&m_txLock);

    m_txLastActivityMs = monotonicMs();
}

/* Helper to get how much space the transmit ring buffer has for samples. */

uint16_t IO::getSpace() const
{
    return m_txBuffer.getSpace();
}

/* */

void IO::setDecode(bool dcd)
{
    if (dcd != m_modem->m_dcd)
        setCOSInt(dcd ? true : false);

    m_modem->m_dcd = dcd;
}

/* */

void IO::setADCDetection(bool detect)
{
    m_detect = detect;
}

/* Helper to set the modem air interface state. */

void IO::setMode()
{
    DVM_STATE relativeState = m_modem->m_modemState;

    if (m_modem->m_serial.isCalState(m_modem->m_modemState)) {
        relativeState = m_modem->m_serial.calRelativeState(m_modem->m_modemState);
    }

    m_modem->writeDebug("IO::setMode() setting modem state", m_modem->m_modemState, relativeState);

    m_modem->writeDebug("IO::setMode() setting lights", relativeState == STATE_DMR, relativeState == STATE_P25, relativeState == STATE_NXDN);
    setDMRInt(relativeState == STATE_DMR);
    setP25Int(relativeState == STATE_P25);
    setNXDNInt(relativeState == STATE_NXDN);
}

/* Helper to assert or deassert radio PTT. */

void IO::setTransmit()
{
    // Assert TX when requested by protocol engines. Deassert is handled by process()
    // once there are no pending TX samples left.
    if (m_modem->m_tx)
        return;

    m_modem->m_tx = true;
    m_modem->setModemTxActive(true);
    m_txLastActivityMs = monotonicMs();

    if (m_debug)
        ::LogDebugEx(LOG_SDR, "IO::setTransmit()", "TX ON");
    setPTTInt(m_pttInvert ? false : true);
}

/* Sets various air interface parameters. */

void IO::setParameters(bool rxInvert, bool txInvert, bool pttInvert, uint8_t rxLevel, uint8_t cwIdTXLevel, uint8_t dmrTXLevel,
                       uint8_t p25TXLevel, uint8_t nxdnTXLevel)
{
    m_pttInvert = pttInvert;
    m_rxInvert = rxInvert;
    m_txInvert = txInvert;

    m_modem->m_p25TX.setTxLevel(p25TXLevel);
    m_modem->m_p25TX.setTxInvert(txInvert);

    // The legacy P25 demod inverts the modulation polarity, so we negate that in the new FDMA demod block since it doesn't
    m_modem->m_p25FDMARX.setInvert(!rxInvert);

    m_rxLevel = q15_t(rxLevel * 128);
    m_cwIdTXLevel = q15_t(cwIdTXLevel * 128);
    m_dmrTXLevel = q15_t(dmrTXLevel * 128);
    m_p25TXLevel = q15_t(p25TXLevel * 128);
    m_nxdnTXLevel =  q15_t(nxdnTXLevel * 128);

    ::LogInfoEx(LOG_SDR, "Modem %u (%s) rxLevel = %u, cwIdTXLevel = %u, dmrTXLevel = %u, p25TXLevel = %u, nxdnTXLevel = %u", m_modem->m_modemId, m_modem->m_modemPty.c_str(), m_rxLevel, m_cwIdTXLevel, m_dmrTXLevel, m_p25TXLevel, m_nxdnTXLevel);
    ::LogInfoEx(LOG_SDR, "Modem %u (%s) rxInvert = %u, txInvert = %u", m_modem->m_modemId, m_modem->m_modemPty.c_str(), m_rxInvert, m_txInvert);

    radio::RadioManager::instance().setChannelPolarity(m_modem->m_modemId, m_rxInvert, m_txInvert);
}

/* Sets the software Rx sample level. */

void IO::setRXLevel(uint8_t rxLevel)
{
    m_rxLevel = q15_t(rxLevel * 128);
}

/* Sets the RF parameters. */

uint8_t IO::setRFParams(uint32_t rxFreq, uint32_t txFreq, uint8_t rfPower)
{
    m_rfPower = rfPower;

    // check frequency ranges
    if (!(
            /* 136 - 174 mhz */
            ((rxFreq >= VHF_MIN) && (rxFreq < VHF_MAX)) || ((txFreq >= VHF_MIN) && (txFreq < VHF_MAX)) ||
            /* 216 - 225 mhz */
            ((rxFreq >= VHF_220_MIN) && (rxFreq < VHF_220_MAX)) || ((txFreq >= VHF_220_MIN) && (txFreq < VHF_220_MAX)) ||
            /* 380 - 431 mhz */
            ((rxFreq >= UHF_380_MIN) && (rxFreq < UHF_380_MAX)) || ((txFreq >= UHF_380_MIN) && (txFreq < UHF_380_MAX)) ||
            /* 431 - 450 mhz */
            ((rxFreq >= UHF_1_MIN) && (rxFreq < UHF_1_MAX)) || ((txFreq >= UHF_1_MIN) && (txFreq < UHF_1_MAX)) ||
            /* 450 - 470 mhz */
            ((rxFreq >= UHF_2_MIN) && (rxFreq < UHF_2_MAX)) || ((txFreq >= UHF_2_MIN) && (txFreq < UHF_2_MAX)) ||
            /* 470 - 520 mhz */
            ((rxFreq >= UHF_T_MIN) && (rxFreq < UHF_T_MAX)) || ((txFreq >= UHF_T_MIN) && (txFreq < UHF_T_MAX)) ||
            /* 842 - 900 mhz */
            ((rxFreq >= UHF_800_MIN) && (rxFreq < UHF_800_MAX)) || ((txFreq >= UHF_800_MIN) && (txFreq < UHF_800_MAX)) ||
            /* 900 - 950 mhz */
            ((rxFreq >= UHF_900_MIN) && (rxFreq < UHF_900_MAX)) || ((txFreq >= UHF_900_MIN) && (txFreq < UHF_900_MAX))
        ))
        return RSN_INVALID_REQUEST;

    m_rxFrequency = rxFreq;
    m_txFrequency = txFreq;

    m_modem->setRFChannel(rxFreq, txFreq, rfPower, m_rxInvert, m_txInvert);

    ::LogInfoEx(LOG_SDR, "Modem %u (%s) rxFrequency = %u, txFrequency = %u, rfPower = %u", m_modem->m_modemId, m_modem->m_modemPty.c_str(), m_rxFrequency, m_txFrequency, m_rfPower);

    return RSN_OK;
}

/* Sets the RF adjustment parameters. */

void IO::setRFAdjust(int8_t dmrDiscBWAdj, int8_t p25DiscBWAdj, int8_t nxdnDiscBWAdj, int8_t dmrPostBWAdj, int8_t p25PostBWAdj, int8_t nxdnPostBWADJ)
{
    m_dmrDiscBWAdj = dmrDiscBWAdj;
    m_p25DiscBWAdj = p25DiscBWAdj;
    m_nxdnDiscBWAdj = nxdnDiscBWAdj;
    m_dmrPostBWAdj = dmrPostBWAdj;
    m_p25PostBWAdj = p25PostBWAdj;
    m_nxdnPostBWAdj = nxdnPostBWADJ;

    m_modem->writeDebug("IO::setRFAdjust() RF adjustment, discBW", dmrDiscBWAdj, p25DiscBWAdj, nxdnDiscBWAdj);
    m_modem->writeDebug("IO::setRFAdjust() RF adjustment, postBW", dmrPostBWAdj, p25PostBWAdj, nxdnPostBWADJ);
}

/* Sets the RF AFC parameters. */

void IO::setAFCParams(bool afcEnable, uint8_t afcKI, uint8_t afcKP, uint8_t afcRange)
{
    m_afcEnable = afcEnable;
    m_afcKI = afcKI;
    m_afcKP = afcKP;
    m_afcRange = afcRange;

    radio::RadioManager::instance().setChannelAFC(m_modem->m_modemId, afcEnable, afcKI, afcKP, afcRange);

    ::LogInfoEx(LOG_SDR, "Modem %u (%s) AFC params, enable = %u, KI = %u, KP = %u, range = %u", m_modem->m_modemId, m_modem->m_modemPty.c_str(), afcEnable, afcKI, afcKP, afcRange);
    m_modem->writeDebug("IO::setAFCParams() AFC params", afcEnable, afcKI, afcKP, afcRange);
}

/* Helper to get the state of the ADC and DAC overflow flags. */

void IO::getOverflow(bool& adcOverflow, bool& dacOverflow)
{
    adcOverflow = m_adcOverflow > 0U;
    dacOverflow = m_dacOverflow > 0U;

    m_adcOverflow = 0U;
    m_dacOverflow = 0U;
}

/* Flag indicating the TX ring buffer has overflowed. */

bool IO::hasTXOverflow()
{
    return m_txBuffer.hasOverflowed();
}

/* Flag indicating the RX ring buffer has overflowed. */

bool IO::hasRXOverflow()
{
    return m_rxBuffer.hasOverflowed();
}

/* Flag indicating the air interface is locked out from transmitting. */

bool IO::hasLockout() const
{
    return m_lockout;
}

/* */

void IO::resetWatchdog()
{
    m_watchdog = 0U;
    m_lastHostPollMs = monotonicMs();
}

/* */

uint32_t IO::getWatchdog()
{
    return m_watchdog;
}

/* Helper to check if the watchdog has expired */

bool IO::watchdogExpired()
{
    return m_lastHostPollMs != 0U && (monotonicMs() - m_lastHostPollMs) >= 2000U;
}

/* Gets the CPU type the firmware is running on. */

uint8_t IO::getCPU() const
{
    return CPU_TYPE_NATIVE_SDR;
}

/// <summary>
/// Gets the unique identifier for the air interface.
/// </summary>
/// <returns></returns>
void IO::getUDID(uint8_t* buffer)
{
    /* stub */
}

/* */

void IO::resetMCU()
{
    /* not supported for SDR devices */
}

// ---------------------------------------------------------------------------
//  Private Class Members
// ---------------------------------------------------------------------------

/* Starts hardware interrupts. */

void IO::startInt()
{
    ::LogInfoEx(LOG_SDR, "Modem %u (%s) host connected, starting Rx/Tx...", m_modem->m_modemId, m_modem->m_modemPty.c_str());

    /*
    ** bryanb: at this point we *should* have received configuration data from the host, which includes frequency
    **  we should create an entry point on the Modem class to call back and set the frequency data for this modem
    ** TODO TODO TODO
    */

    m_audioBufTx = std::vector<short>();
    m_controlBufTx = std::vector<uint8_t>();
    m_audioBufRx = std::vector<short>();

    m_iqBufTx.clear();
    m_iqTxQueue.clear();

    if (::pthread_mutex_init(&m_txLock, NULL) != 0) {
        ::LogError(LOG_SDR, "Tx thread lock failed?");
        ::LogFinalise();
        exit(-1);
    }

    if (::pthread_mutex_init(&m_rxLock, NULL) != 0) {
        ::LogError(LOG_SDR, "Rx thread lock failed?");
        ::LogFinalise();
        exit(-2);
    }

    ::pthread_create(&m_threadTx, NULL, txThreadHelper, this);
    ::pthread_create(&m_threadRx, NULL, rxThreadHelper, this);
    ::pthread_create(&m_threadStatus, NULL, modemStatusHelper, this);
}

/*  */

bool IO::getCOSInt()
{
    return m_cosInt;
}

/*  */

void IO::setPTTInt(bool on)
{
    m_ptt = on;
}

/*  */

void IO::setCOSInt(bool on)
{
    m_cosInt = on;
}

/*  */

void IO::setDMRInt(bool on)
{
    if (on != m_dmrMode)
        m_dmrModeToggle = true;

    m_dmrMode = on;
}

/*  */

void IO::setP25Int(bool on)
{
    if (on != m_p25Mode)
        m_p25ModeToggle = true;

    m_p25Mode = on;
}

/*  */

void IO::setNXDNInt(bool on)
{
    if (on != m_nxdnMode)
        m_nxdnModeToggle = true;

    m_nxdnMode = on;
}

/*  */

void IO::delayInt(unsigned int dly)
{
    ::usleep(dly * 1000U);
}

/*  */

void* IO::modemStatusHelper(void* arg)
{
    IO* io = (IO*)arg;
    if (io != nullptr) {
        while (!io->m_abort) {
            // log flag statuses
            if (io->m_cosPrev != io->m_cosInt) {
                ::LogInfoEx(LOG_SDR, "Modem %u (%s) COS %s", io->m_modem->m_modemId, io->m_modem->m_modemPty.c_str(), io->m_cosInt ? "DETECT" : "NO CARRIER");
                io->m_cosPrev = io->m_cosInt;
            }

            if (io->m_pttPrev != io->m_ptt) {
                ::LogInfoEx(LOG_SDR, "Modem %u (%s) PTT %s", io->m_modem->m_modemId, io->m_modem->m_modemPty.c_str(), io->m_ptt ? "TRANSMIT" : "IDLE");
                io->m_pttPrev = io->m_ptt;
            }

            if (io->m_dmrModeToggle) {
                ::LogInfoEx(LOG_SDR, "Modem %u (%s) DMR Mode %s", io->m_modem->m_modemId, io->m_modem->m_modemPty.c_str(), io->m_dmrMode ? "ENABLED" : "DISABLED");
                io->m_dmrModeToggle = false;
            }

            if (io->m_p25ModeToggle) {
                ::LogInfoEx(LOG_SDR, "Modem %u (%s) P25 Mode %s", io->m_modem->m_modemId, io->m_modem->m_modemPty.c_str(), io->m_p25Mode ? "ENABLED" : "DISABLED");
                io->m_p25ModeToggle = false;
            }

            if (io->m_nxdnModeToggle) {
                ::LogInfoEx(LOG_SDR, "Modem %u (%s) NXDN Mode %s", io->m_modem->m_modemId, io->m_modem->m_modemPty.c_str(), io->m_nxdnMode ? "ENABLED" : "DISABLED");
                io->m_nxdnModeToggle = false;
            }

            ::usleep(1000U);
        }
    }

    return nullptr;
}

/* Hardware interrupt handler. */

void IO::interrupt()
{
    int16_t sample = 0;
    uint8_t control = MARK_NONE;

    ::pthread_mutex_lock(&m_txLock);
    while (m_txBuffer.get(sample, control)) {
        m_audioBufTx.push_back(static_cast<short>(sample));
        m_controlBufTx.push_back(control);

        // New IQ TX routine
        if (!m_modem->m_legacyMode) {
            std::complex<float> iq(1.0f, 0.0f);
            if (!m_iqTxQueue.empty()) {
                iq = m_iqTxQueue.front();
                m_iqTxQueue.pop_front();
            }
            m_iqBufTx.push_back(iq);
        }

        if (m_audioBufTx.size() >= TX_FRAME_SAMPLES) {
            m_modem->transmitRFSamples(
                reinterpret_cast<const int16_t*>(m_audioBufTx.data()),
                m_controlBufTx.data(), 
                TX_FRAME_SAMPLES,
                m_modem->m_legacyMode ? nullptr : m_iqBufTx.data()  // if we're using the new IQ modulation, send IQ data otherwise set IQ to null
            );

            m_audioBufTx.erase(m_audioBufTx.begin(), m_audioBufTx.begin() + TX_FRAME_SAMPLES);
            m_controlBufTx.erase(m_controlBufTx.begin(), m_controlBufTx.begin() + TX_FRAME_SAMPLES);
            // Clear the IQ buffer if we're in IQ mode
            if (!m_modem->m_legacyMode)
                m_iqBufTx.erase(m_iqBufTx.begin(), m_iqBufTx.begin() + TX_FRAME_SAMPLES);
            // Unlock and wait while the queue is emptied to our target
            ::pthread_mutex_unlock(&m_txLock);
            while (!m_abort && m_modem->getTxQueueDepth() > TX_QUEUE_TARGET_SAMPLES)
                // Sleep 1ms
                ::usleep(1000U);
            // Lock again
            ::pthread_mutex_lock(&m_txLock);
        }
    }
    ::pthread_mutex_unlock(&m_txLock);
    m_watchdog++;
}

/*  */

void* IO::txThreadHelper(void* arg)
{
    IO* p = (IO*)arg;

    while (!p->m_abort)
    {
        // Only gate on the ring buffer; m_audioBufTx is an internal staging area
        // that may retain a partial frame after the host stops writing. Checking
        // it here causes a busy-loop calling interrupt() with nothing to drain.
        bool hasPendingTx = false;
        ::pthread_mutex_lock(&p->m_txLock);
        hasPendingTx = (p->m_txBuffer.getData() > 0U);
        ::pthread_mutex_unlock(&p->m_txLock);

        if (!hasPendingTx) {
            // Keep refill latency below one scheduler millisecond to reduce FM queue starvation.
            ::usleep(250U);
            continue;
        }

        p->interrupt();
    }

    return NULL;
}

/*  */

void IO::logRxRfSamples(uint32_t bytes, bool iqMode)
{
    const uint64_t now = monotonicMs();
    m_rxRfLastDataMs = now;
    m_rxRfBytes += bytes;
    m_rxRfBursts++;

    if ((now - m_rxRfLastReportMs) >= RX_RF_REPORT_INTERVAL_MS) {
        const unsigned long long elapsedMs = static_cast<unsigned long long>(now - m_rxRfLastReportMs);
        ::LogDebugEx(LOG_SDR, "IO::interruptRx()", "Modem %u (%s) RX SAMPLES (%s), %u bytes in %u bursts over %llums",
            m_modem->m_modemId, m_modem->m_modemPty.c_str(), iqMode ? "IQ" : "FM", m_rxRfBytes, m_rxRfBursts, elapsedMs);

        m_rxRfBytes = 0U;
        m_rxRfBursts = 0U;
        m_rxRfLastReportMs = now;
    }
}

/*  */

bool IO::interruptRx()
{
    int16_t* samples = nullptr;
    uint8_t* controls = nullptr;
    uint16_t* rssi = nullptr;
    std::complex<float>* iq = nullptr;

    // Ensure we only pop as many samples as we can fit in the buffer
    ::pthread_mutex_lock(&m_rxLock);
    const uint16_t rxBufferSpace = m_rxBuffer.getSpace();
    ::pthread_mutex_unlock(&m_rxLock);

    // Return if we have no space
    if (rxBufferSpace == 0U)
        return false;

    int count = m_modem->readRFSamples(samples, controls, rssi, iq, rxBufferSpace);
    if (count < 1 || samples == nullptr) {
        return false;
    }

    if (m_debug)
        logRxRfSamples(static_cast<uint32_t>(count * sizeof(int16_t)), true);

    ::pthread_mutex_lock(&m_rxLock);

    for (int i = 0; i < count; i++) {
        const int16_t sample = samples[i];
        const uint8_t sampleControl = (controls != nullptr) ? controls[i] : MARK_NONE;
        const uint16_t sampleRssi = (rssi != nullptr) ? rssi[i] : 3U;
        m_rxBuffer.put(sample, sampleControl);
        m_rssiBuffer.put(sampleRssi);
        m_iqBuffer.push_back((iq != nullptr) ? iq[i] : std::complex<float>(0.0f, 0.0f));
    }
    ::pthread_mutex_unlock(&m_rxLock);

    // We moved samples
    return true;
}

/*  */

void* IO::rxThreadHelper(void* arg)
{
    IO* p = (IO*)arg;

    while (!p->m_abort) {
        // If we didn't retrieve any samples, sleep for 500us to prevent excessive CPU usage
        if (!p->interruptRx())
            ::usleep(500);
    }
    return NULL;
}