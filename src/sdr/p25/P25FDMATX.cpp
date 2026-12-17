// SPDX-License-Identifier: GPL-2.0-only
/*
 * Digital Voice Modem - SDR Software
 * GPLv2 Open Source. Use is subject to license terms.
 * DO NOT ALTER OR REMOVE COPYRIGHT NOTICES OR THIS FILE HEADER.
 *
 */
#include "p25/P25FDMATX.h"

#include <algorithm>
#include <cmath>

using namespace p25;

// ---------------------------------------------------------------------------
//  Constants
// ---------------------------------------------------------------------------

namespace
{
    const double SYMBOL_RATE = 4800.0;
    const double ROLLOFF = 0.2;                     // alpha, TIA-102.BAAA-A 9.3
    const double TWO_PI = 6.28318530717958647692;
    const double PI = 3.14159265358979323846;

    // Length of the pulse shaping filter in symbols. The raised cosine with a = 0.2 decays slowly (as 1/t^3), and
    // the shaping filter lifts the band edge by almost 6 dB, so the response needs a long window to keep the
    // truncation sidelobes well below the transmit mask.
    const uint32_t FILTER_SPAN_SYMBOLS = 24U;

    // Frequency grid used to design the filter. Fine enough that the time domain aliasing period (1 / step = 0.2 s,
    // about 960 symbols) is far beyond the filter span.
    const double DESIGN_STEP_HZ = 5.0;

    /**
     * @brief Raised cosine magnitude, flat to (1-a)/2T, zero beyond (1+a)/2T. (TIA-102.BAAA-A 9.3)
     */
    double raisedCosine(double f)
    {
        const double af = std::fabs(f);
        const double f1 = (1.0 - ROLLOFF) * SYMBOL_RATE / 2.0;      // 1920 Hz
        const double f2 = (1.0 + ROLLOFF) * SYMBOL_RATE / 2.0;      // 2880 Hz
        if (af <= f1)
            return 1.0;
        if (af >= f2)
            return 0.0;
        return 0.5 * (1.0 + std::cos(PI * (af - f1) / (f2 - f1)));
    }

    /**
     * @brief Transmit shaping filter that pre-compensates the receiver's integrate-and-dump droop. (TIA-102.BAAA-A 9.4)
     */
    double shaping(double f)
    {
        const double x = PI * f / SYMBOL_RATE;
        if (std::fabs(x) < 1.0e-9)
            return 1.0;
        return x / std::sin(x);
    }
} // anonymous namespace

// ---------------------------------------------------------------------------
//  Public Class Members
// ---------------------------------------------------------------------------

/* Initializes a new instance of the P25FDMATX class. */

P25FDMATX::P25FDMATX(uint32_t sampleRate) :
    m_sps((sampleRate + 2400U) / 4800U),
    m_span(FILTER_SPAN_SYMBOLS),
    m_devHz(1800.0f),
    m_outer(3.0f),
    m_inner(1.0f),
    m_invert(false),
    m_fs(0.0),
    m_radPerUnit(0.0),
    m_phase(0.0),
    m_taps(),
    m_hist(),
    m_pos(0U)
{
    if (m_sps < 4U)
        m_sps = 4U;

    m_fs = static_cast<double>(m_sps) * SYMBOL_RATE;

    design();
    updateScale();
    reset();
}

/* Sets the peak deviation of the +3 symbol. */

void P25FDMATX::setDeviationHz(float hz)
{
    m_devHz = hz;
    updateScale();
}

/* Sets the relative levels of the outer and inner symbols. */

void P25FDMATX::setLevels(float outer, float inner)
{
    m_outer = outer;
    m_inner = inner;
}

/* Sets whether to mirror the spectrum. */

void P25FDMATX::setInvert(bool invert)
{
    m_invert = invert;
    updateScale();
}

/* Clears the filter history and restarts the carrier at zero phase. */

void P25FDMATX::reset()
{
    m_hist.assign(m_span, 0.0f);
    m_pos = 0U;
    m_phase = 0.0;
}

/* Modulates one symbol. */

size_t P25FDMATX::modulateSymbol(float level, std::complex<float>* out)
{
    // newest symbol goes in at the head of the history ring
    m_pos = (m_pos + 1U) % m_span;
    m_hist[m_pos] = level;

    for (uint32_t p = 0U; p < m_sps; p++) {
        const float* taps = &m_taps[static_cast<size_t>(p) * m_span];

        // one output sample is the sum of the last m_span symbols, each weighted by its tap for this phase
        double y = 0.0;
        uint32_t idx = m_pos;
        for (uint32_t k = 0U; k < m_span; k++) {
            y += static_cast<double>(taps[k]) * static_cast<double>(m_hist[idx]);
            idx = (idx == 0U) ? (m_span - 1U) : (idx - 1U);
        }

        // frequency modulation: the filter output is the instantaneous frequency, integrate it into carrier phase
        m_phase += m_radPerUnit * y;
        if (m_phase > PI)
            m_phase -= TWO_PI;
        else if (m_phase < -PI)
            m_phase += TWO_PI;

        out[p] = std::complex<float>(static_cast<float>(std::cos(m_phase)), static_cast<float>(std::sin(m_phase)));
    }

    return m_sps;
}

/* Modulates one dibit. */

size_t P25FDMATX::modulateDibit(uint8_t dibit, std::complex<float>* out)
{
    // TIA-102.BAAA-A Table 9-1
    float level;
    switch (dibit & 0x03U) {
    case 0x01U: level = +m_outer; break;    // +3
    case 0x00U: level = +m_inner; break;    // +1
    case 0x02U: level = -m_inner; break;    // -1
    default:    level = -m_outer; break;    // -3
    }

    return modulateSymbol(level, out);
}

/* Modulates one byte, four dibits, most significant first. */

size_t P25FDMATX::modulateByte(uint8_t value, std::complex<float>* out)
{
    size_t n = 0U;
    for (int i = 0; i < 4; i++) {
        n += modulateDibit(static_cast<uint8_t>((value >> (6 - (2 * i))) & 0x03U), out + n);
    }

    return n;
}

/* Modulates four silent (zero) symbols. */

size_t P25FDMATX::modulateSilence(std::complex<float>* out)
{
    size_t n = 0U;
    for (int i = 0; i < 4; i++)
        n += modulateSymbol(0.0f, out + n);

    return n;
}

// ---------------------------------------------------------------------------
//  Private Class Members
// ---------------------------------------------------------------------------

/* Designs the pulse shaping filter from its frequency response. */

void P25FDMATX::design()
{
    const uint32_t n = m_span * m_sps;
    const uint32_t centre = n / 2U;                     // a whole number of symbols, so the peak lands on a symbol

    // the combined response of the raised cosine and the shaping filter, sampled on a fine grid
    const uint32_t points = static_cast<uint32_t>(((1.0 + ROLLOFF) * SYMBOL_RATE / 2.0) / DESIGN_STEP_HZ) + 1U;
    std::vector<double> H(points);
    for (uint32_t m = 0U; m < points; m++) {
        const double f = m * DESIGN_STEP_HZ;
        H[m] = raisedCosine(f) * shaping(f);
    }

    // inverse transform. the response is real and even, so the impulse response is a cosine sum
    std::vector<double> h(n);
    double sum = 0.0;
    for (uint32_t j = 0U; j < n; j++) {
        const double t = (static_cast<double>(j) - static_cast<double>(centre)) / m_fs;
        double v = H[0];
        for (uint32_t m = 1U; m < points; m++)
            v += 2.0 * H[m] * std::cos(TWO_PI * m * DESIGN_STEP_HZ * t);

        h[j] = v;
        sum += v;
    }

    // unity DC gain per symbol: a steady +3 must come out as exactly +3
    const double norm = static_cast<double>(m_sps) / sum;

    // polyphase layout: phase p takes every m_sps-th tap starting at p
    m_taps.assign(static_cast<size_t>(m_sps) * m_span, 0.0f);
    for (uint32_t p = 0U; p < m_sps; p++) {
        for (uint32_t k = 0U; k < m_span; k++)
            m_taps[static_cast<size_t>(p) * m_span + k] = static_cast<float>(h[(k * m_sps) + p] * norm);
    }
}

/* Recomputes the radians per sample for a unit filter output. */

void P25FDMATX::updateScale()
{
    // a filter output of 3 is the +3 symbol and carries the configured deviation
    const double hzPerUnit = static_cast<double>(m_devHz) / 3.0;
    m_radPerUnit = (m_invert ? -1.0 : 1.0) * TWO_PI * hzPerUnit / m_fs;
}
