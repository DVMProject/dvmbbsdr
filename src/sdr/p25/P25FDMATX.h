// SPDX-License-Identifier: GPL-2.0-only
/*
 * Digital Voice Modem - SDR Software
 * GPLv2 Open Source. Use is subject to license terms.
 * DO NOT ALTER OR REMOVE COPYRIGHT NOTICES OR THIS FILE HEADER.
 *
 */
/**
 * @file P25FDMATX.h
 * @ingroup p25_sdr
 * @file P25FDMATX.cpp
 * @ingroup p25_sdr
 */
#if !defined(__P25_FDMA_TX_H__)
#define __P25_FDMA_TX_H__

#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace p25
{
    // ---------------------------------------------------------------------------
    //  Class Declaration
    // ---------------------------------------------------------------------------

    /**
     * @brief P25 Phase 1 FDMA C4FM modulator, symbols in, complex baseband out.
     *
     * Implements the transmitter of TIA-102.BAAA-A section 9.4 in floating point:
     *
     *   dibits -> symbol levels (+3 +1 -1 -3) -> Nyquist raised cosine (a = 0.2)
     *          -> shaping filter P(f) = (pi f / 4800) / sin(pi f / 4800) -> FM
     *
     * The raised cosine and the shaping filter are designed together at construction time from their
     * frequency responses and run as one polyphase FIR, so there are no coefficient tables to maintain
     * and the design follows the sample rate.
     *
     * The output is a unit amplitude complex baseband signal with the carrier phase continuous across calls.
     * The signal path is complex on purpose: a CQPSK or H-DQPSK mapper can later be placed behind the same
     * symbol interface and produce non-constant-envelope output without changing the plumbing.
     *
     * Polarity: this class produces the true on-air polarity of the specification. Table 9-1: dibit 01 (+3) is
     * a positive deviation of +1.8 kHz, 00 (+1) is +0.6 kHz, 10 (-1) is -0.6 kHz and 11 (-3) is -1.8 kHz.
     * setInvert(true) mirrors the spectrum, for an SDR whose transmit path is spectrally inverted.
     */
    class P25FDMATX {
    public:
        /**
         * @brief Initializes a new instance of the P25FDMATX class.
         * @param sampleRate Output sample rate in Hz. Must be an integer multiple of 4800.
         */
        explicit P25FDMATX(uint32_t sampleRate);

        /**
         * @brief Sets the peak deviation of the +3 symbol.
         * @param hz Deviation in Hz (nominal 1800).
         */
        void setDeviationHz(float hz);
        /**
         * @brief Gets the peak deviation of the +3 symbol.
         */
        float deviationHz() const { return m_devHz; }

        /**
         * @brief Sets the relative levels of the outer and inner symbols. Nominal levels are 3 and 1.
         * @param outer Level of the +/-3 symbols.
         * @param inner Level of the +/-1 symbols.
         */
        void setLevels(float outer, float inner);

        /**
         * @brief Sets whether to mirror the spectrum.
         * @param invert True to mirror the spectrum.
         */
        void setInvert(bool invert);

        /**
         * @brief Clears the filter history and restarts the carrier at zero phase.
         */
        void reset();

        /**
         * @brief Number of output samples per symbol.
         */
        uint32_t samplesPerSymbol() const { return m_sps; }

        /**
         * @brief Modulates one symbol.
         * @param level Symbol level, nominally one of +3, +1, -1, -3 (see setLevels()). 0 is silence.
         * @param out Output buffer for samplesPerSymbol() samples.
         * @returns size_t Number of samples written.
         */
        size_t modulateSymbol(float level, std::complex<float>* out);
        /**
         * @brief Modulates one dibit (01 = +3, 00 = +1, 10 = -1, 11 = -3).
         * @param dibit Dibit (low two bits used).
         * @param out Output buffer for samplesPerSymbol() samples.
         * @returns size_t Number of samples written.
         */
        size_t modulateDibit(uint8_t dibit, std::complex<float>* out);
        /**
         * @brief Modulates one byte, four dibits, most significant first.
         * @param value Byte.
         * @param out Output buffer for 4 * samplesPerSymbol() samples.
         * @returns size_t Number of samples written.
         */
        size_t modulateByte(uint8_t value, std::complex<float>* out);
        /**
         * @brief Modulates four silent (zero) symbols, which is what the transmitter sends between frames.
         * @param out Output buffer for 4 * samplesPerSymbol() samples.
         * @returns size_t Number of samples written.
         */
        size_t modulateSilence(std::complex<float>* out);

        /**
         * @brief Group delay of the pulse shaping filter, in symbols.
         */
        uint32_t delaySymbols() const { return m_span / 2U; }

    private:
        uint32_t m_sps;
        uint32_t m_span;                //! filter length in symbols (even)
        float m_devHz;
        float m_outer;
        float m_inner;
        bool m_invert;

        double m_fs;
        double m_radPerUnit;            //! radians per sample for a filter output of 1.0
        double m_phase;                 //! carrier phase, radians

        std::vector<float> m_taps;      //! polyphase taps, [phase * span + k]
        std::vector<float> m_hist;      //! symbol history, newest at m_pos (ring of m_span)
        uint32_t m_pos;

        void design();
        void updateScale();
    };
} // namespace p25

#endif // __P25_FDMA_TX_H__