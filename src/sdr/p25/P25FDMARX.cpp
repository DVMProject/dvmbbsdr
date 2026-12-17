// SPDX-License-Identifier: GPL-2.0-only
/*
 * Digital Voice Modem - SDR Software
 * GPLv2 Open Source. Use is subject to license terms.
 * DO NOT ALTER OR REMOVE COPYRIGHT NOTICES OR THIS FILE HEADER.
 *
 */
#include "p25/P25FDMARX.h"
#include "p25/P25Defines.h"

#include <algorithm>
#include <cmath>
#include <cstring>

using namespace p25;

// ---------------------------------------------------------------------------
//  Constants
// ---------------------------------------------------------------------------

namespace
{
    // Acceptance threshold for the normalised sync correlation when scanning for a new transmission.
    // Pure noise gives about N(0, 0.2) so 0.85 is more than 4 sigma, a real sync is near 1.0.
    const float SYNC_RHO_ACQUIRE = 0.85f;
    // Acceptance threshold at a predicted position (voice flywheel). The window is tiny, so it can be looser.
    const float SYNC_RHO_TRACK = 0.60f;

    // Plausible range for the outer (+/-3) symbol level in radians per symbol. Nominal is 3*pi/4 = 2.356.
    const float AMP_MIN = 1.2f;
    const float AMP_MAX = 3.6f;

    // Consecutive predicted voice syncs tolerated before giving up (same value as the legacy P25RX).
    const uint8_t MAX_MISSED_SYNCS = 7U;

    const double SYMBOL_RATE = 4800.0;
    const float TWO_PI = 6.28318530717958647692f;

    // BCH(63,16,23) generator polynomial from TIA-102.BAAA-A 8.5.2 (octal 6331 1413 6723 5453), degree 47.
    const uint64_t NID_GENERATOR = 06331141367235453ULL;

    // Data unit IDs this receiver accepts.
    const uint8_t VALID_DUIDS[] = {
        P25_DUID_HDU, P25_DUID_TDU, P25_DUID_LDU1, P25_DUID_VSELP1, P25_DUID_TSDU,
        P25_DUID_VSELP2, P25_DUID_LDU2, P25_DUID_PDU, P25_DUID_TDULC
    };

    /**
     * @brief Systematic BCH(63,16,23) encoder: 16 information bits (NAC<<4 | DUID) in, 63 bit codeword out.
     */
    uint64_t bchEncode63(uint16_t info)
    {
        uint64_t reg = static_cast<uint64_t>(info) << 47;
        for (int bit = 62; bit >= 47; bit--) {
            if ((reg >> bit) & 1ULL)
                reg ^= (NID_GENERATOR << (bit - 47));
        }

        return (static_cast<uint64_t>(info) << 47) | (reg & ((1ULL << 47) - 1ULL));
    }

    /**
     * @brief Number of symbols in a frame of the given type, including sync, NID and status symbols.
     */
    uint32_t frameSymbols(uint8_t duid)
    {
        switch (duid) {
        case P25_DUID_HDU:      return P25_HDU_FRAME_LENGTH_SYMBOLS;
        case P25_DUID_TDU:      return P25_TDU_FRAME_LENGTH_SYMBOLS;
        case P25_DUID_LDU1:
        case P25_DUID_VSELP1:
        case P25_DUID_LDU2:
        case P25_DUID_VSELP2:   return P25_LDU_FRAME_LENGTH_SYMBOLS;
        case P25_DUID_TSDU:     return P25_TSDU_FRAME_LENGTH_SYMBOLS;
        case P25_DUID_PDU:      return P25_PDU_FRAME_LENGTH_SYMBOLS;
        case P25_DUID_TDULC:    return P25_TDULC_FRAME_LENGTH_SYMBOLS;
        default:                return 0U;
        }
    }

    /**
     * @brief Frame types that are followed immediately by another frame in a voice call.
     */
    bool isVoice(uint8_t duid)
    {
        return duid == P25_DUID_HDU || duid == P25_DUID_LDU1 || duid == P25_DUID_VSELP1 ||
               duid == P25_DUID_LDU2 || duid == P25_DUID_VSELP2;
    }

    /**
     * @brief Dibit for a symbol, Table 9-1: +3 -> 01, +1 -> 00, -1 -> 10, -3 -> 11.
     */
    inline uint8_t dibit(int8_t sym)
    {
        switch (sym) {
        case +3: return 0x01U;
        case +1: return 0x00U;
        case -1: return 0x02U;
        default: return 0x03U;
        }
    }
} // anonymous namespace

// ---------------------------------------------------------------------------
//  Public Class Members
// ---------------------------------------------------------------------------

/* Initializes a new instance of the P25FDMARX class. */

P25FDMARX::P25FDMARX(uint32_t sampleRate) :
    m_cb(),
    m_sps((sampleRate + 2400U) / 4800U),
    m_invert(false),
    m_nac(0xF7EU),
    m_maxNidErrs(11U),
    m_tsduSyms(P25_TSDU_FRAME_LENGTH_SYMBOLS),
    m_nidCandidates(),
    m_prev(0.0f, 0.0f),
    m_havePrev(false),
    m_phase(0.0),
    m_ring(),
    m_n(0U),
    m_mask(0U),
    m_state(ST_SEARCH),
    m_rhoHalf(1),
    m_rho(),
    m_rhoCount(0U),
    m_syncTemplate(),
    m_syncTemplateNorm(1.0f),
    m_tEnd(0.0),
    m_tExp(0.0),
    m_base(0),
    m_w(),
    m_syncFound(false),
    m_missed(0U),
    m_centre(0.0f),
    m_amp(0.0f),
    m_rhoValue(0.0f),
    m_evm(0.0f),
    m_freqErrHz(0.0f),
    m_y(),
    m_have(0U),
    m_frameSyms(0U),
    m_duid(0xFFU),
    m_frameNac(0U),
    m_nidErrs(0U),
    m_frame(),
    m_stats()
{
    if (m_sps < 4U)
        m_sps = 4U;     // below 4 samples per symbol the cubic interpolator has nothing to work with

    // the ring must hold a whole longest frame plus the sync word and some slack
    uint64_t ringSize = 1024U;
    while (ringSize < (static_cast<uint64_t>(P25_PDU_FRAME_LENGTH_SYMBOLS) + 64U) * m_sps)
        ringSize <<= 1U;
    m_ring.assign(static_cast<size_t>(ringSize), 0.0);
    m_mask = ringSize - 1U;

    m_rhoHalf = std::max(1, static_cast<int>(m_sps / 2U));
    m_rho.assign(static_cast<size_t>((2 * m_rhoHalf) + 1), 0.0f);

    m_y.assign(P25_PDU_FRAME_LENGTH_SYMBOLS + 8U, 0.0f);
    m_frame.assign(P25_PDU_FRAME_LENGTH_BYTES + 2U, 0U);

    // zero-mean copy of the sync pattern, so the correlator ignores a carrier frequency offset
    float mean = 0.0f;
    for (uint32_t j = 0U; j < P25_SYNC_LENGTH_SYMBOLS; j++)
        mean += static_cast<float>(P25_SYNC_SYMBOLS_VALUES[j]);
    mean /= static_cast<float>(P25_SYNC_LENGTH_SYMBOLS);

    float norm = 0.0f;
    for (uint32_t j = 0U; j < P25_SYNC_LENGTH_SYMBOLS; j++) {
        m_syncTemplate[j] = static_cast<float>(P25_SYNC_SYMBOLS_VALUES[j]) - mean;
        norm += m_syncTemplate[j] * m_syncTemplate[j];
    }
    m_syncTemplateNorm = std::sqrt(norm);

    setTiming(0.0);
    buildNidTable();
}

/* Sets the network access code to accept. */

void P25FDMARX::setNAC(uint16_t nac)
{
    m_nac = nac & 0xFFFU;
    buildNidTable();
}

/* Sets how many TSBK blocks a trunking signalling frame (TSDU) is assumed to carry. */

void P25FDMARX::setTsduBlocks(uint8_t blocks)
{
    // 45, 72 and 90 bytes: the same lengths dvmhost uses for single, double and triple block TSDUs
    switch (blocks) {
    case 2:     m_tsduSyms = 72U * 4U;  break;
    case 3:     m_tsduSyms = 90U * 4U;  break;
    default:    m_tsduSyms = P25_TSDU_FRAME_LENGTH_SYMBOLS; break;
    }
}

/* Resets the receiver to the idle (searching) state. */

void P25FDMARX::reset()
{
    toSearch();
}

/* Processes channel IQ samples. */

void P25FDMARX::process(const std::complex<float>* iq, size_t length)
{
    for (size_t i = 0U; i < length; i++)
        sample(iq[i]);
}

// ---------------------------------------------------------------------------
//  Private Class Members
// ---------------------------------------------------------------------------

/* Handles one input sample. */

void P25FDMARX::sample(std::complex<float> z)
{
    // a mirrored spectrum is a conjugate: positive deviation becomes negative
    if (m_invert)
        z = std::conj(z);

    // FM discriminator: the angle between this sample and the last is the frequency, in radians per sample
    double d = 0.0;
    if (m_havePrev) {
        const std::complex<float> p = z * std::conj(m_prev);
        d = std::atan2(static_cast<double>(p.imag()), static_cast<double>(p.real()));
    }
    m_havePrev = true;
    m_prev = z;

    // Accumulating the discriminator output gives the unwrapped carrier phase. The integrate-and-dump filter
    // of section 9.6 (the sum over one symbol) is then just a difference of two stored phase values.
    m_phase += d;
    m_ring[static_cast<size_t>(m_n & m_mask)] = m_phase;

    switch (m_state) {
    case ST_SEARCH: search();   break;
    case ST_NID:    nid();      break;
    case ST_FRAME:  frame();    break;
    case ST_EXPECT: expect();   break;
    }

    m_n++;
}

/* Scans for a sync word ending at the newest sample. */

void P25FDMARX::search()
{
    const int64_t n = static_cast<int64_t>(m_n);
    if (n < static_cast<int64_t>(P25_SYNC_LENGTH_SYMBOLS + 1U) * static_cast<int64_t>(m_sps))
        return;

    // keep a short history of correlation values so we can pick the true peak, not the first value over the threshold
    const int64_t W = static_cast<int64_t>(m_rho.size());
    m_rho[static_cast<size_t>(n % W)] = syncCorr(n);
    m_rhoCount++;
    if (m_rhoCount < static_cast<uint64_t>(W))
        return;

    // the candidate is the centre of the window; it must be over the threshold and the largest value in the window
    const int64_t c = n - m_rhoHalf;
    const float rc = m_rho[static_cast<size_t>(c % W)];
    if (rc < SYNC_RHO_ACQUIRE)
        return;

    for (int64_t i = c - m_rhoHalf; i <= c + m_rhoHalf; i++) {
        if (m_rho[static_cast<size_t>(i % W)] > rc)
            return;
    }

    // refine the peak to a fraction of a sample
    const float eps = parabola(m_rho[static_cast<size_t>((c - 1) % W)], rc, m_rho[static_cast<size_t>((c + 1) % W)]);
    setTiming(static_cast<double>(c) + eps);

    m_rhoValue = rc;
    m_syncFound = true;
    m_missed = 0U;
    m_stats.syncs++;

    if (m_cb.onSync)
        m_cb.onSync();

    m_state = ST_NID;
}

/* Waits for the NID symbols, then decodes the NID. */

void P25FDMARX::nid()
{
    // sync (24) + NID (32) + the status symbol inside it = symbols 0..56
    if (static_cast<int64_t>(m_n) < needed(56U))
        return;

    extract(0U, 57U);

    // a freshly found sync gives new levels; a predicted one reuses the levels from the previous frame
    if (m_syncFound) {
        computeLevels();
        if (m_amp < AMP_MIN || m_amp > AMP_MAX) {
            m_stats.nidFails++;
            lost();
            return;
        }
    }

    if (!decodeNid()) {
        m_stats.nidFails++;
        lost();
        return;
    }

    m_frameSyms = (m_duid == P25_DUID_TSDU) ? m_tsduSyms : frameSymbols(m_duid);
    if (m_frameSyms == 0U) {
        m_stats.nidFails++;
        lost();
        return;
    }

    m_state = ST_FRAME;
    frame();
}

/* Waits for the rest of the frame and delivers it. */

void P25FDMARX::frame()
{
    if (static_cast<int64_t>(m_n) < needed(m_frameSyms - 1U))
        return;

    extract(m_have, m_frameSyms);

    // pack the symbols into the same byte layout as the legacy receiver
    const uint32_t bytes = m_frameSyms / 4U;
    std::memset(m_frame.data(), 0x00, bytes + 1U);
    m_frame[0U] = m_syncFound ? 0x01U : 0x00U;

    for (uint32_t k = 0U; k < m_frameSyms; k++)
        m_frame[1U + (k >> 2U)] |= static_cast<uint8_t>(dibit(slice(m_y[k])) << (6U - (2U * (k & 3U))));

    FrameInfo info;
    info.duid = m_duid;
    info.nac = m_frameNac;
    info.nidErrs = m_nidErrs;
    info.syncFound = m_syncFound;
    info.rho = m_rhoValue;
    info.amplitude = m_amp;
    info.freqErrHz = m_freqErrHz;
    info.evm = m_evm;

    m_stats.frames++;
    if (!m_syncFound)
        m_stats.predicted++;

    if (m_cb.onFrame)
        m_cb.onFrame(m_frame.data(), static_cast<uint16_t>(bytes + 1U), info);

    if (isVoice(m_duid)) {
        // the next frame of a voice call follows immediately, so we know where its sync word will end
        m_tExp = m_tEnd + (static_cast<double>(m_frameSyms) * static_cast<double>(m_sps));
        m_state = ST_EXPECT;
        return;
    }

    if (m_duid == P25_DUID_TDU || m_duid == P25_DUID_TDULC) {
        if (m_cb.onEnd)
            m_cb.onEnd();
    }

    toSearch();
}

/* Looks for the sync word at the predicted position (voice flywheel). */

void P25FDMARX::expect()
{
    const int64_t c = static_cast<int64_t>(std::llround(m_tExp));
    if (static_cast<int64_t>(m_n) < c + 1)
        return;

    // check the predicted position and one sample either side
    float r[3];
    for (int i = 0; i < 3; i++)
        r[i] = syncCorr(c + i - 1);

    int best = 1;
    for (int i = 0; i < 3; i++) {
        if (r[i] > r[best])
            best = i;
    }

    if (r[best] >= SYNC_RHO_TRACK) {
        const float eps = (best == 1) ? parabola(r[0], r[1], r[2]) : 0.0f;
        setTiming(static_cast<double>(c + best - 1) + eps);
        m_rhoValue = r[best];
        m_syncFound = true;
        m_missed = 0U;
    }
    else {
        // no sync word here (an error burst, perhaps). keep going on the predicted timing for a few frames.
        m_syncFound = false;
        m_missed++;
        if (m_missed >= MAX_MISSED_SYNCS) {
            lost();
            return;
        }

        setTiming(m_tExp);
        m_rhoValue = r[best];
    }

    m_state = ST_NID;
    nid();
}

/* Sync correlation coefficient for a sync word that ends at sample index n. */

float P25FDMARX::syncCorr(int64_t n) const
{
    const int64_t sps = static_cast<int64_t>(m_sps);

    // Integrate-and-dump value for each of the 24 sync symbols, then a Pearson correlation against the pattern.
    // Normalising by the signal energy makes it independent of level, and using a zero-mean pattern
    // makes it independent of the carrier frequency offset (which adds the same amount to every symbol).
    double sy = 0.0, syy = 0.0, ssy = 0.0;
    for (int j = 0; j < static_cast<int>(P25_SYNC_LENGTH_SYMBOLS); j++) {
        const int64_t hi = n - (static_cast<int64_t>(P25_SYNC_LENGTH_SYMBOLS) - 1 - j) * sps;
        const double y = m_ring[static_cast<size_t>(static_cast<uint64_t>(hi) & m_mask)] -
                         m_ring[static_cast<size_t>(static_cast<uint64_t>(hi - sps) & m_mask)];
        sy += y;
        syy += y * y;
        ssy += static_cast<double>(m_syncTemplate[j]) * y;
    }

    const double var = syy - ((sy * sy) / static_cast<double>(P25_SYNC_LENGTH_SYMBOLS));
    if (var < 1.0e-9)
        return 0.0f;

    return static_cast<float>(ssy / (static_cast<double>(m_syncTemplateNorm) * std::sqrt(var)));
}

/* Fits a parabola through three correlation values and returns the peak offset. */

float P25FDMARX::parabola(float rm, float r0, float rp)
{
    const float denom = rm - (2.0f * r0) + rp;
    if (denom > -1.0e-6f)
        return 0.0f;

    const float e = 0.5f * (rm - rp) / denom;
    return std::max(-0.5f, std::min(0.5f, e));
}

/* Sets the symbol timing for the frame from the fractional sync end. */

void P25FDMARX::setTiming(double tEnd)
{
    m_tEnd = tEnd;
    m_base = static_cast<int64_t>(std::floor(tEnd));
    const float f = static_cast<float>(tEnd - static_cast<double>(m_base));

    // 4 point Lagrange weights for a value f of the way between sample 0 and sample 1 (using samples -1, 0, 1, 2)
    m_w[0] = -f * (f - 1.0f) * (f - 2.0f) / 6.0f;
    m_w[1] = (f + 1.0f) * (f - 1.0f) * (f - 2.0f) / 2.0f;
    m_w[2] = -(f + 1.0f) * f * (f - 2.0f) / 2.0f;
    m_w[3] = (f + 1.0f) * f * (f - 1.0f) / 6.0f;

    m_have = 0U;
}

/* Sample index at which symbol k of the frame is fully available. */

int64_t P25FDMARX::needed(uint32_t k) const
{
    // symbol k ends (k - 23) symbols after the end of the sync word, and the interpolator reads 2 samples ahead
    return m_base + ((static_cast<int64_t>(k) - 23) * static_cast<int64_t>(m_sps)) + 2;
}

/* Extracts soft symbols [from, to) of the current frame. */

void P25FDMARX::extract(uint32_t from, uint32_t to)
{
    const int64_t sps = static_cast<int64_t>(m_sps);

    for (uint32_t k = from; k < to; k++) {
        // end of symbol k's integration window, then interpolate the phase at both ends of it
        const int64_t b = m_base + ((static_cast<int64_t>(k) - 23) * sps);

        double y = 0.0;
        for (int i = 0; i < 4; i++) {
            const uint64_t hi = static_cast<uint64_t>(b - 1 + i);
            const uint64_t lo = static_cast<uint64_t>(b - sps - 1 + i);
            y += static_cast<double>(m_w[i]) * (m_ring[static_cast<size_t>(hi & m_mask)] - m_ring[static_cast<size_t>(lo & m_mask)]);
        }

        m_y[k] = static_cast<float>(y);
    }

    m_have = std::max(m_have, to);
}

/* Derives centre and outer level from the 24 sync symbols. */

void P25FDMARX::computeLevels()
{
    // the sync word only contains +3 and -3 symbols, so the average of each group is the outer level on that side
    double sumHi = 0.0, sumLo = 0.0;
    uint32_t nHi = 0U, nLo = 0U;
    for (uint32_t j = 0U; j < P25_SYNC_LENGTH_SYMBOLS; j++) {
        if (P25_SYNC_SYMBOLS_VALUES[j] > 0) {
            sumHi += m_y[j];
            nHi++;
        }
        else {
            sumLo += m_y[j];
            nLo++;
        }
    }

    const double hi = sumHi / static_cast<double>(nHi);
    const double lo = sumLo / static_cast<double>(nLo);
    m_centre = static_cast<float>((hi + lo) / 2.0);
    m_amp = static_cast<float>((hi - lo) / 2.0);

    // the centre is the average phase advance that does not come from the data: a frequency error
    m_freqErrHz = static_cast<float>(static_cast<double>(m_centre) * SYMBOL_RATE / static_cast<double>(TWO_PI));

    double err = 0.0;
    for (uint32_t j = 0U; j < P25_SYNC_LENGTH_SYMBOLS; j++) {
        const double ideal = m_centre + ((P25_SYNC_SYMBOLS_VALUES[j] > 0) ? m_amp : -m_amp);
        err += (m_y[j] - ideal) * (m_y[j] - ideal);
    }

    m_evm = (m_amp > 0.0f) ? static_cast<float>(std::sqrt(err / static_cast<double>(P25_SYNC_LENGTH_SYMBOLS)) / m_amp) : 1.0f;
}

/* Slices a soft symbol to one of +3, +1, -1, -3. */

int8_t P25FDMARX::slice(float y) const
{
    // levels sit at centre +/- amp (the +/-3 symbols) and centre +/- amp/3 (the +/-1 symbols), so the decision
    // boundaries are at the centre and at 2/3 of the outer level
    const float v = y - m_centre;
    const float th = m_amp * (2.0f / 3.0f);

    if (v > th)
        return +3;
    if (v > 0.0f)
        return +1;
    if (v > -th)
        return -1;
    return -3;
}

/* Decodes the NID using minimum distance matching against the expected BCH codewords. */

bool P25FDMARX::decodeNid()
{
    // Gather the 64 NID bits from symbols 24..56. Symbol 35 is a status symbol and is not part of the NID. Each symbol is
    // two bits, and each bit also gets a soft confidence so that a marginal symbol counts for less than a clean one.
    uint64_t rx = 0U;
    float soft[64];
    uint32_t n = 0U;
    for (uint32_t k = P25_SYNC_LENGTH_SYMBOLS; k <= 56U; k++) {
        if (k == 35U)
            continue;

        rx = (rx << 2U) | dibit(slice(m_y[k]));

        // u is the symbol position scaled so that the outer levels are +/-1 and the inner levels +/-1/3. Table 9-1:
        // the first bit is 1 for a negative symbol, the second bit is 1 for an outer symbol. Positive soft = bit is 1.
        const float u = (m_amp > 0.0f) ? ((m_y[k] - m_centre) / m_amp) : 0.0f;
        soft[n++] = -u;
        soft[n++] = std::fabs(u) - (2.0f / 3.0f);
    }

    // the 64th bit is an overall parity bit; the BCH code protects the first 63
    rx >>= 1U;

    // Hard decision: a minimum distance match against the codewords we would accept corrects up to 11 bit errors.
    uint8_t limit = m_maxNidErrs;
    if (m_nac == 0xF7EU)
        limit = std::min<uint8_t>(limit, 7U);

    uint8_t bestErrs = 255U;
    const NidCandidate* best = nullptr;
    for (const NidCandidate& c : m_nidCandidates) {
        const uint8_t errs = static_cast<uint8_t>(__builtin_popcountll(rx ^ c.codeword));
        if (errs < bestErrs) {
            bestErrs = errs;
            best = &c;
        }
    }

    if (best != nullptr && bestErrs <= limit) {
        m_duid = best->duid;
        m_frameNac = best->nac;
        m_nidErrs = bestErrs;
        return true;
    }

    // Soft decision: with this few candidates a correlation against each codeword is close to maximum likelihood decoding and
    // recovers frames that are a few bits beyond what the hard decision can correct. Accept only a candidate that stands well
    // clear of what noise would produce.
    double energy = 0.0;
    for (uint32_t i = 0U; i < 63U; i++)
        energy += static_cast<double>(soft[i]) * static_cast<double>(soft[i]);

    if (energy <= 0.0)
        return false;

    double bestMetric = -1.0e30, secondMetric = -1.0e30;
    const NidCandidate* softBest = nullptr;
    for (const NidCandidate& c : m_nidCandidates) {
        double m = 0.0;
        for (uint32_t i = 0U; i < 63U; i++)
            m += ((c.codeword >> (62U - i)) & 1ULL) ? soft[i] : -soft[i];

        if (m > bestMetric) {
            secondMetric = bestMetric;
            bestMetric = m;
            softBest = &c;
        }
        else if (m > secondMetric) {
            secondMetric = m;
        }
    }

    // The correlation of random bits with a codeword has a spread of sqrt(energy). A wildcard NAC compares against 4096 times as many
    // codewords so it must stand further out.
    const double z = bestMetric / std::sqrt(energy);
    const double zMin = (m_nac == 0xF7EU) ? 5.5 : 3.8;
    const double margin = (bestMetric - secondMetric) / std::sqrt(energy);
    if (softBest == nullptr || z < zMin || margin < 1.5)
        return false;

    m_duid = softBest->duid;
    m_frameNac = softBest->nac;
    m_nidErrs = static_cast<uint8_t>(__builtin_popcountll(rx ^ softBest->codeword));
    return true;
}

/* Rebuilds the table of acceptable NID codewords. */

void P25FDMARX::buildNidTable()
{
    m_nidCandidates.clear();

    const uint16_t nacFirst = (m_nac == 0xF7EU) ? 0U : m_nac;
    const uint16_t nacLast = (m_nac == 0xF7EU) ? 0xFFFU : m_nac;

    for (uint32_t nac = nacFirst; nac <= nacLast; nac++) {
        for (uint8_t duid : VALID_DUIDS) {
            NidCandidate c;
            c.codeword = bchEncode63(static_cast<uint16_t>((nac << 4U) | duid));
            c.nac = static_cast<uint16_t>(nac);
            c.duid = duid;
            m_nidCandidates.push_back(c);
        }
    }
}

/* Delivers the sync-lost event and goes back to searching. */

void P25FDMARX::lost()
{
    m_stats.lost++;

    if (m_cb.onLost)
        m_cb.onLost();

    toSearch();
}

/* Goes back to searching. */

void P25FDMARX::toSearch()
{
    m_state = ST_SEARCH;
    m_rhoCount = 0U;
    m_syncFound = false;
    m_missed = 0U;
    m_duid = 0xFFU;
    m_have = 0U;
}