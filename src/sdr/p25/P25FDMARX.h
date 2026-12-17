// SPDX-License-Identifier: GPL-2.0-only
/*
 * Digital Voice Modem - SDR Software
 * GPLv2 Open Source. Use is subject to license terms.
 * DO NOT ALTER OR REMOVE COPYRIGHT NOTICES OR THIS FILE HEADER.
 *
 */
/**
 * @file P25FDMARX.h
 * @ingroup p25_sdr
 * @file P25FDMARX.cpp
 * @ingroup p25_sdr
 */
#if !defined(__P25_FDMA_RX_H__)
#define __P25_FDMA_RX_H__

#include <complex>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace p25
{
    // ---------------------------------------------------------------------------
    //  Class Declaration
    // ---------------------------------------------------------------------------

    /**
     * @brief P25 Phase 1 FDMA receiver for C4FM and CQPSK, working directly on channel IQ.
     *
     * Implements the demodulator architecture of TIA-102.BAAA-A section 9.6:
     *
     *   IQ -> FM discriminator -> integrate-and-dump (one symbol) -> clock recovery -> dibits
     *
     * The integrate-and-dump filter is realised as a difference of the running (unwrapped) carrier
     * phase, so its output is the phase advance per symbol, in radians: +/-pi/4 and +/-3pi/4 for
     * a perfect signal. No deviation calibration is needed.
     *
     * Clock recovery is seeded from the frame sync word (fractional position from the correlation peak)
     * and held for the length of the frame.
     *
     *   frame[0]  = 0x01 if this frame's sync word was found by correlation, 0x00 if the position was predicted
     *   frame[1+] = the whole over-the-air frame starting at the sync word, 2 bits per symbol, MSB first,
     *               status symbols included
     */
    class P25FDMARX {
    public:
        /**
         * @brief Information about the frame that was just delivered.
         */
        struct FrameInfo {
            uint8_t duid;           //! Data unit ID from the NID.
            uint16_t nac;           //! Network access code from the NID.
            uint8_t nidErrs;        //! Bit errors the BCH match had to correct in the NID.
            bool syncFound;         //! True if the sync word was found by correlation (not predicted).
            float rho;              //! Sync correlation coefficient (1.0 is a perfect match).
            float amplitude;        //! Outer symbol level in radians/symbol (nominal 3*pi/4 = 2.356).
            float freqErrHz;        //! Carrier frequency error estimated from the sync symbols.
            float evm;              //! RMS sync symbol error, relative to the outer level.
        };

        /**
         * @brief Receiver event counters.
         */
        struct Stats {
            uint32_t syncs;         //! Sync words accepted by the correlator.
            uint32_t nidFails;      //! Syncs whose NID did not match.
            uint32_t frames;        //! Frames delivered.
            uint32_t predicted;     //! Frames delivered without a sync (flywheel).
            uint32_t lost;          //! Lost events.
        };

        /**
         * @brief Event callbacks.
         */
        struct Callbacks {
            /** A sync word was found. (legacy: m_io.setDecode(true), setADCDetection(true)) */
            std::function<void()> onSync;
            /** A complete frame is ready. */
            std::function<void(const uint8_t* frame, uint16_t length, const FrameInfo& info)> onFrame;
            /** Sync was lost. (legacy: setDecode(false), setADCDetection(false), writeP25Lost()) */
            std::function<void()> onLost;
            /** The transmission ended cleanly with a terminator. (legacy: setDecode(false)) */
            std::function<void()> onEnd;
        };

        /**
         * @brief Initializes a new instance of the P25FDMARX class.
         * @param sampleRate Input sample rate in Hz. Must be an integer multiple of 4800.
         */
        explicit P25FDMARX(uint32_t sampleRate);

        /**
         * @brief Sets the event callbacks.
         * @param cb Callbacks.
         */
        void setCallbacks(const Callbacks& cb) { m_cb = cb; }

        /**
         * @brief Sets the network access code to accept. 0xF7E accepts any NAC.
         * @param nac NAC.
         */
        void setNAC(uint16_t nac);

        /**
         * @brief Sets whether the SDR delivers a spectrally inverted signal.
         * @param invert True if the input spectrum is mirrored (positive deviation arrives as negative).
         */
        void setInvert(bool invert) { m_invert = invert; }

        /**
         * @brief Sets the maximum number of NID bit errors to correct. (Default 11, the BCH limit.)
         * @param errs Bit errors.
         */
        void setMaxNidErrors(uint8_t errs) { m_maxNidErrs = errs; }

        /**
         * @brief Sets how many TSBK blocks a trunking signalling frame (TSDU) is assumed to carry.
         *
         * The block count is not in the NID: it is only known after the trellis decode (last block flag).
         * Subscriber uplinks are always single block (45 bytes) which is what the legacy P25RX assumes, so that is the
         * default. Use 2 (72 bytes) or 3 (90 bytes) to monitor a control channel downlink.
         * @param blocks Number of blocks, 1 to 3.
         */
        void setTsduBlocks(uint8_t blocks);

        /**
         * @brief Resets the receiver to the idle (searching) state.
         */
        void reset();

        /**
         * @brief Processes channel IQ samples.
         * @param iq Complex baseband samples.
         * @param length Number of samples.
         */
        void process(const std::complex<float>* iq, size_t length);

        /**
         * @brief Total samples processed since construction. (Used for timestamps in tools.)
         */
        uint64_t samplesProcessed() const { return m_n; }

        /**
         * @brief Receiver event counters.
         */
        const Stats& stats() const { return m_stats; }

        /**
         * @brief Frequency error measured on the most recent sync, in Hz. (Feed for AFC.)
         */
        float freqErrHz() const { return m_freqErrHz; }

    private:
        enum State {
            ST_SEARCH,          //! Scanning every sample for a sync word.
            ST_NID,             //! Sync found, waiting for the NID symbols.
            ST_FRAME,           //! NID decoded, waiting for the rest of the frame.
            ST_EXPECT           //! Voice flywheel: waiting at the predicted next sync position.
        };

        struct NidCandidate {
            uint64_t codeword;  //! 63 bit BCH codeword.
            uint16_t nac;
            uint8_t duid;
        };

        Callbacks m_cb;

        uint32_t m_sps;                 // samples per symbol
        bool m_invert;
        uint16_t m_nac;
        uint8_t m_maxNidErrs;
        uint32_t m_tsduSyms;            // symbols in a TSDU (180, 288 or 360)
        std::vector<NidCandidate> m_nidCandidates;

        // phase accumulator -------------------------------------------------
        std::complex<float> m_prev;
        bool m_havePrev;
        double m_phase;                 // unwrapped carrier phase, radians
        std::vector<double> m_ring;     // phase history, indexed by absolute sample number
        uint64_t m_n;                   // absolute index of the newest sample
        uint64_t m_mask;                // ring index mask (ring size is a power of two)

        // sync search ---------------------------------------------------------
        State m_state;
        int m_rhoHalf;                  // half width of the peak-picking window, in samples
        std::vector<float> m_rho;       // rolling correlation values
        uint64_t m_rhoCount;
        float m_syncTemplate[24];       // zero-mean sync pattern
        float m_syncTemplateNorm;

        // timing of the current frame ------------------------------------------
        double m_tEnd;                  // fractional sample index at which the sync word ends
        double m_tExp;                  // predicted sync end of the next voice frame
        int64_t m_base;                 // floor(m_tEnd)
        float m_w[4];                   // cubic interpolation weights for the fractional part
        bool m_syncFound;
        uint8_t m_missed;               // consecutive predicted (not found) syncs

        // levels --------------------------------------------------------------
        float m_centre;                 // radians/symbol, equals the carrier frequency error
        float m_amp;                    // radians/symbol of the outer (+/-3) symbols
        float m_rhoValue;
        float m_evm;
        float m_freqErrHz;

        // frame ---------------------------------------------------------------
        std::vector<float> m_y;         // soft symbols of the current frame
        uint32_t m_have;                // soft symbols already extracted
        uint32_t m_frameSyms;
        uint8_t m_duid;
        uint16_t m_frameNac;
        uint8_t m_nidErrs;
        std::vector<uint8_t> m_frame;

        Stats m_stats;

        /**
         * @brief Handles one input sample.
         */
        void sample(std::complex<float> z);

        /**
         * @brief Scans for a sync word ending at the newest sample.
         */
        void search();
        /**
         * @brief Waits for the NID symbols, then decodes the NID.
         */
        void nid();
        /**
         * @brief Waits for the rest of the frame and delivers it.
         */
        void frame();
        /**
         * @brief Looks for the sync word at the predicted position (voice flywheel).
         */
        void expect();

        /**
         * @brief Sync correlation coefficient for a sync word that ends at sample index n.
         */
        float syncCorr(int64_t n) const;
        /**
         * @brief Fits a parabola through three correlation values and returns the peak offset.
         */
        static float parabola(float rm, float r0, float rp);
        /**
         * @brief Sets the symbol timing for the frame from the fractional sync end.
         */
        void setTiming(double tEnd);
        /**
         * @brief Extracts soft symbols [from, to) of the current frame.
         */
        void extract(uint32_t from, uint32_t to);
        /**
         * @brief Sample index at which symbol k of the frame is fully available.
         */
        int64_t needed(uint32_t k) const;
        /**
         * @brief Derives centre and outer level from the 24 sync symbols.
         */
        void computeLevels();
        /**
         * @brief Slices a soft symbol to one of +3, +1, -1, -3.
         */
        int8_t slice(float y) const;
        /**
         * @brief Decodes the NID using minimum distance matching against the expected BCH codewords.
         */
        bool decodeNid();
        /**
         * @brief Rebuilds the table of acceptable NID codewords.
         */
        void buildNidTable();
        /**
         * @brief Delivers the sync-lost event and goes back to searching.
         */
        void lost();
        /**
         * @brief Goes back to searching.
         */
        void toSearch();
    };
} // namespace p25

#endif // __P25_FDMA_RX_H__