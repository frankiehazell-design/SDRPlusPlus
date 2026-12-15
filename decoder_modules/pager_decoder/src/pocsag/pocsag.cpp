#include "pocsag.h"
#include "../flex/flex.h"
#include <algorithm>
#include <cmath>

namespace pocsag {
    namespace {
        const double PI = 3.14159265358979;

        int popcount32(uint32_t v) {
            int n = 0;
            while (v) {
                v &= v - 1;
                n++;
            }
            return n;
        }

        uint32_t reverse21(uint32_t v) {
            uint32_t r = 0;
            for (int i = 0; i < 21; i++) { r |= ((v >> i) & 1) << (20 - i); }
            return r;
        }
    }

    // POCSAG sends bit 31 first and FLEX sends data bit 0 first, but both put the first bit sent at the top of
    // the same BCH(31,21) polynomial: reuse the FLEX coder with the information bits reversed.
    uint32_t encodeCodeword(uint32_t info21) {
        uint8_t b[32];
        flex::encodeWord(reverse21(info21 & 0x1FFFFF), b);
        uint32_t cw = 0;
        for (int j = 0; j < 32; j++) { cw |= (uint32_t)b[j] << (31 - j); }
        return cw;
    }

    int32_t decodeCodeword(uint32_t cw, const float* rel, int* corrected) {
        uint8_t b[32];
        for (int j = 0; j < 32; j++) { b[j] = (cw >> (31 - j)) & 1; }
        int32_t d = flex::decodeWord(b, rel, corrected);
        return d < 0 ? -1 : (int32_t)reverse21((uint32_t)d);
    }

    Receiver::Receiver(double sampleRate) : fs(sampleRate) {
        for (int baud : { 512, 1200, 2400 }) {
            Rate r;
            r.baud = baud;
            r.sps = fs / baud;
            r.phases = std::max(2, (int)std::lround(r.sps));
            rates.push_back(r);
        }
        reset();
    }

    void Receiver::reset() {
        prev = { 1, 0 };
        cum.assign(1, std::complex<double>(0, 0));
        iq.clear();
        base = total = 0;
        for (auto& r : rates) {
            r.reg.assign(r.phases, 0);
            r.dc.assign(r.phases, 0.0f);
            r.filled.assign(r.phases, 0);
            r.cand = false;
            r.candErr = 99;
        }
        locked = inPage = false;
        resumeAt = 0;
    }

    float Receiver::avg(double centre, double width) const {
        long a = std::lround(centre - width / 2.0), b = std::lround(centre + width / 2.0);
        if (b <= a) { b = a + 1; }
        if (a < (long)base || b > (long)total) { return 0.0f; }
        return (float)(std::arg(cum[b - base] - cum[a - base]) * fs / (2.0 * PI));
    }

    float Receiver::toneMag(double centre, double width, double hz) const {
        long a = std::lround(centre - width / 2.0), b = std::lround(centre + width / 2.0);
        if (b <= a) { b = a + 1; }
        if (a < (long)base || b > (long)total) { return 0.0f; }
        const double w = -2.0 * PI * hz / fs;
        std::complex<float> rot((float)std::cos(w), (float)std::sin(w)), ph(1, 0), acc(0, 0);
        for (long i = a; i < b; i++) {
            acc += iq[i - base] * ph;
            ph *= rot;
        }
        return std::abs(acc);
    }

    void Receiver::process(const std::complex<float>* x, size_t n) {
        for (size_t i = 0; i < n; i++) {
            std::complex<float> d = x[i] * std::conj(prev);
            prev = x[i];
            cum.push_back(cum.back() + std::complex<double>(d.real(), d.imag()));
            iq.push_back(x[i]);
            total++;
            for (auto& r : rates) { search(r, total - 1); }
            if (locked) {
                const Rate& r = rates[lockRate];
                // A batch is 16 codewords after the sync; wait for the next sync word too
                if (total > syncEnd + (512 + 32 + 2) * r.sps) { decodeBatch(); }
            }
        }
        trim();
    }

    void Receiver::search(Rate& r, size_t n) {
        const int W = r.phases;
        if (n + 1 < base + (size_t)W) { return; }
        int p = (int)(n % (size_t)r.phases);
        float v = (float)(std::arg(cum[n + 1 - base] - cum[n + 1 - W - base]) * fs / (2.0 * PI));
        r.reg[p] = (r.reg[p] << 1) | (v < r.dc[p] ? 1u : 0u);   // POCSAG: 1 is the lower tone
        r.dc[p] += (v - r.dc[p]) / 32.0f;
        if (r.filled[p] < 32) {
            r.filled[p]++;
            return;
        }
        if (locked || n < resumeAt) {
            r.cand = false;
            return;
        }
        int e = popcount32(r.reg[p] ^ SYNC), ei = popcount32(~r.reg[p] ^ SYNC);
        int err = std::min(e, ei);
        if (err <= 2) {
            float eye = 0;
            double c = n - (W - 1) / 2.0;
            for (int i = 0; i < 32; i++) { eye += std::abs(avg(c - i * r.sps, r.sps) - r.dc[p]); }
            if (!r.cand || err < r.candErr || (err == r.candErr && eye > r.candEye)) {
                if (!r.cand) { r.candN = n; }
                r.cand = true;
                r.candErr = err;
                r.candEye = eye;
                r.candInv = ei < e;
                r.candBest = n;
            }
        }
        if (r.cand && n > r.candN + (size_t)W) {
            r.cand = false;
            r.candErr = 99;
            if (!startLock(r, r.candBest, r.candInv)) { resumeAt = n + 1; }
        }
    }

    bool Receiver::startLock(Rate& r, size_t n, bool inv) {
        const double sps = r.sps;
        const double end = (double)n - (r.phases - 1) / 2.0;
        // Tone levels from the sync word: expected bit 1 (lower tone, unless inverted) against bit 0
        double s1 = 0, s0 = 0;
        int n1 = 0, n0 = 0;
        for (int i = 0; i < 32; i++) {
            float v = avg(end - (31 - i) * sps, sps);
            bool bit = (SYNC >> (31 - i)) & 1;
            if (bit) {
                s1 += v;
                n1++;
            }
            else {
                s0 += v;
                n0++;
            }
        }
        double g1 = s1 / n1, g0 = s0 / n0, L = std::abs(g1 - g0) / 2.0;
        if (L < 200.0) { return false; }
        // Refine each tone: the frequency with the most energy in the symbols that carry it
        auto refine = [&](double guess, bool bit) {
            double best = guess, bestE = -1;
            for (double f = guess - 0.8 * L; f <= guess + 0.8 * L; f += L / 16.0) {
                double e = 0;
                for (int i = 0; i < 32; i++) {
                    if ((bool)((SYNC >> (31 - i)) & 1) != bit) { continue; }
                    float m = toneMag(end - (31 - i) * sps, sps, f);
                    e += (double)m * m;
                }
                if (e > bestE) {
                    bestE = e;
                    best = f;
                }
            }
            return best;
        };
        double t1 = refine(g1, true), t0 = refine(g0, false);
        // A real transmission starts with at least 576 bits of 1010... preamble: check the 64 before the sync
        // (this keeps noise that happens to look like a sync word from producing a batch of junk)
        int errA = 0, errB = 0;
        for (int i = 1; i <= 64; i++) {
            double c = end - (31 + i) * sps;
            float m1 = toneMag(c, sps, t1), m0 = toneMag(c, sps, t0);
            int bit = m1 > m0;
            errA += bit != (i & 1);
            errB += bit == (i & 1);
        }
        bool fromPreamble = std::min(errA, errB) <= 8;
        if (!fromPreamble) { return false; }
        (void)inv;
        locked = true;
        lockRate = (int)(&r - &rates[0]);
        syncEnd = end;
        f1 = t1;
        f0 = t0;
        st.transmissions++;
        return true;
    }

    void Receiver::decodeBatch() {
        const Rate& r = rates[lockRate];
        const double sps = r.sps;
        auto soft = [&](double c) {
            float m1 = toneMag(c, sps, f1), m0 = toneMag(c, sps, f0);
            return (m1 - m0) / (m1 + m0 + 1e-12f);   // > 0: bit 1
        };
        st.batches++;
        if (onBatch) { onBatch(r.baud); }
        // Decode the whole batch first: correcting up to 2 errors accepts about a quarter of random words, so a batch
        // that is mostly unreadable (the transmission fading or ending) gives junk "addresses", not pages
        int32_t info[16];
        int fixedBits[16];
        int ok = 0;
        for (int k = 0; k < 16; k++) {
            uint32_t cw = 0;
            float rel[32];
            for (int j = 0; j < 32; j++) {
                float t = soft(syncEnd + (1 + k * 32 + j) * sps);
                cw |= (uint32_t)(t > 0) << (31 - j);
                rel[j] = std::abs(t);
            }
            fixedBits[k] = 0;
            info[k] = decodeCodeword(cw, rel, &fixedBits[k]);
            st.codewords++;
            ok += info[k] >= 0;
        }
        st.codewordsOk += ok;
        if (ok < MIN_GOOD_CODEWORDS) {
            st.badBatches++;
            flushPage(false);
        }
        else {
            for (int k = 0; k < 16; k++) {
                if (info[k] < 0) {
                    // Unreadable: inside a message it is most likely another message word
                    if (inPage) { cur.messageWords++; }
                    continue;
                }
                uint32_t fixedCw = encodeCodeword((uint32_t)info[k]);
                if (!((info[k] >> 20) & 1)) {
                    flushPage(true);
                    if (fixedCw == IDLE) { continue; }
                    cur = Page();
                    cur.capcode = ((((uint32_t)info[k] >> 2) & 0x3FFFF) << 3) | (uint32_t)(k / 2);
                    cur.function = info[k] & 3;
                    cur.baud = r.baud;
                    cur.corrected = fixedBits[k];
                    inPage = true;
                }
                else if (inPage) {
                    cur.messageWords++;
                    cur.corrected += fixedBits[k];
                }
            }
        }

        // Next sync word: one batch later, allowing for a little timing drift
        double next = syncEnd + 544 * sps, best = next;
        int bestErr = 99;
        for (int q = -4; q <= 4; q++) {
            double c = next + q * sps / 8.0;
            uint32_t w = 0;
            for (int j = 0; j < 32; j++) { w |= (uint32_t)(soft(c - (31 - j) * sps) > 0) << (31 - j); }
            int e = popcount32(w ^ SYNC);
            if (e < bestErr) {
                bestErr = e;
                best = c;
            }
        }
        if (bestErr <= 4) {
            syncEnd = best;
            return;
        }
        // End of the transmission
        flushPage(false);
        locked = false;
        resumeAt = (size_t)std::max(0.0, next - 64 * sps);
    }

    void Receiver::flushPage(bool complete) {
        if (!inPage) { return; }
        inPage = false;
        cur.complete = complete;
        st.pages++;
        if (onPage) { onPage(cur); }
    }

    void Receiver::trim() {
        size_t keepFrom = total > (size_t)(3 * fs) ? total - (size_t)(3 * fs) : 0;
        if (keepFrom > base + (size_t)fs) {
            cum.erase(cum.begin(), cum.begin() + (keepFrom - base));
            iq.erase(iq.begin(), iq.begin() + (keepFrom - base));
            base = keepFrom;
        }
    }
}
