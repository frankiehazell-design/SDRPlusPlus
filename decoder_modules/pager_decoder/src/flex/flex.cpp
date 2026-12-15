#include "flex.h"
#include <algorithm>
#include <cmath>

namespace flex {
    namespace {
        const uint32_t G = 0x769;   // BCH(31,21) generator: x^10 + x^9 + x^8 + x^6 + x^5 + x^3 + 1
        const uint32_t MARKER = 0xA6C6AAAAu;   // second half of A, then B (raw receiver bit sense)

        int popcount64(uint64_t v) {
            int n = 0;
            while (v) {
                v &= v - 1;
                n++;
            }
            return n;
        }

        // Syndrome of a single error at each of the 31 positions, and syndrome -> error positions (up to 2)
        struct Tables {
            uint16_t syn[31];
            int8_t e1[1024], e2[1024];
            Tables() {
                for (int j = 0; j < 31; j++) {
                    uint32_t r = 0;
                    for (int k = 0; k < 31; k++) {
                        r = (r << 1) | (k == j ? 1u : 0u);
                        if (r & 0x400) { r ^= G; }
                    }
                    syn[j] = (uint16_t)r;
                }
                std::fill(e1, e1 + 1024, (int8_t)-2);   // -2: not correctable
                std::fill(e2, e2 + 1024, (int8_t)-1);
                e1[0] = -1;
                for (int i = 0; i < 31; i++) {
                    e1[syn[i]] = (int8_t)i;
                }
                for (int i = 0; i < 31; i++) {
                    for (int j = i + 1; j < 31; j++) {
                        int s = syn[i] ^ syn[j];
                        if (e1[s] == -2) {
                            e1[s] = (int8_t)i;
                            e2[s] = (int8_t)j;
                        }
                    }
                }
            }
        };
        const Tables& tables() {
            static Tables t;
            return t;
        }

        // Hard decision decode: corrects up to 2 errors (BCH plus parity). Returns changes made or -1.
        int hardDecode(uint8_t b[32]) {
            const Tables& t = tables();
            uint32_t s = 0;
            for (int j = 0; j < 31; j++) {
                if (b[j]) { s ^= t.syn[j]; }
            }
            int changes = 0;
            if (s) {
                if (t.e1[s] == -2) { return -1; }
                b[t.e1[s]] ^= 1;
                changes++;
                if (t.e2[s] >= 0) {
                    b[t.e2[s]] ^= 1;
                    changes++;
                }
            }
            int par = 0;
            for (int j = 0; j < 32; j++) { par ^= b[j]; }
            if (par) {
                if (changes == 2) { return -1; }   // three errors: detected, not corrected
                b[31] ^= 1;
                changes++;
            }
            return changes;
        }
    }

    int32_t decodeWord(const uint8_t bits[32], const float* rel, int* corrected) {
        uint8_t b[32];
        std::copy(bits, bits + 32, b);
        int ch = hardDecode(b);
        if (ch < 0 && rel) {
            // Chase: flip the three least reliable bits in every combination, keep the cheapest valid word
            int idx[32];
            for (int i = 0; i < 32; i++) { idx[i] = i; }
            std::partial_sort(idx, idx + 3, idx + 32, [&](int a, int c) { return rel[a] < rel[c]; });
            float bestCost = 1e30f;
            uint8_t best[32];
            for (int m = 1; m < 8; m++) {
                uint8_t t[32];
                std::copy(bits, bits + 32, t);
                for (int q = 0; q < 3; q++) {
                    if (m >> q & 1) { t[idx[q]] ^= 1; }
                }
                int c = hardDecode(t);
                if (c < 0 || c > 1) { continue; }   // flips plus at most one correction
                float cost = 0;
                for (int i = 0; i < 32; i++) {
                    if (t[i] != bits[i]) { cost += rel[i]; }
                }
                if (cost < bestCost) {
                    bestCost = cost;
                    std::copy(t, t + 32, best);
                }
            }
            if (bestCost < 1e30f) {
                std::copy(best, best + 32, b);
                ch = 0;
                for (int i = 0; i < 32; i++) { ch += b[i] != bits[i]; }
            }
        }
        if (ch < 0) { return -1; }
        if (corrected) { *corrected = ch; }
        uint32_t d = 0;
        for (int j = 0; j < 21; j++) { d |= (uint32_t)b[j] << j; }
        return (int32_t)d;
    }

    void encodeWord(uint32_t data21, uint8_t bits[32]) {
        uint32_t r = 0;
        for (int j = 0; j < 21; j++) {
            uint8_t d = (data21 >> j) & 1;
            bits[j] = d;
            uint32_t fb = ((r >> 9) & 1) ^ d;
            r = (r << 1) & 0x3FF;
            if (fb) { r ^= G & 0x3FF; }
        }
        for (int k = 0; k < 10; k++) { bits[21 + k] = (r >> (9 - k)) & 1; }
        uint8_t p = 0;
        for (int j = 0; j < 31; j++) { p ^= bits[j]; }
        bits[31] = p;
    }

    static uint32_t nibbleSum(uint32_t d) {
        return (d & 0xF) + ((d >> 4) & 0xF) + ((d >> 8) & 0xF) + ((d >> 12) & 0xF) + ((d >> 16) & 0xF) + ((d >> 20) & 1);
    }
    bool checksumOk(uint32_t d) { return (nibbleSum(d) & 0xF) == 0xF; }
    uint32_t withChecksum(uint32_t d) {
        d &= ~0xFu;
        return d | ((0xF - (nibbleSum(d) & 0xF)) & 0xF);
    }

    const std::vector<Mode>& modes() {
        // Only 1600/2 has been checked on air; the others follow the published sync table
        static const std::vector<Mode> m = { { 0x870C, 1600, 2 }, { 0xB068, 1600, 4 }, { 0x7B18, 3200, 2 }, { 0xDEA0, 3200, 4 }, { 0x4C7C, 3200, 4 } };
        return m;
    }

    const char* messageTypeName(int t) {
        static const char* n[] = { "Secure", "Instruction", "Tone / short", "Numeric", "Special numeric", "Alphanumeric", "Binary", "Numbered numeric" };
        return t >= 0 && t < 8 ? n[t] : "?";
    }

    static uint64_t syncPattern(uint16_t code) {
        return ((uint64_t)code << 48) | ((uint64_t)MARKER << 16) | (uint16_t)~code;
    }

    Receiver::Receiver(double sampleRate) : fs(sampleRate) {
        sps = fs / 1600.0;
        phases = std::max(4, (int)std::lround(sps));
        reset();
    }

    void Receiver::reset() {
        prev = { 1, 0 };
        cum.assign(1, std::complex<double>(0, 0));
        iq.clear();
        base = 0;
        total = 0;
        reg.assign(phases, 0);
        dc.assign(phases, 0.0f);
        filled.assign(phases, 0);
        candidate = locked = false;
        resumeAt = 0;
    }

    float Receiver::avg(double centre, double width) const {
        long a = std::lround(centre - width / 2.0), b = std::lround(centre + width / 2.0);
        if (b <= a) { b = a + 1; }
        if (a < (long)base || b > (long)total) { return 0.0f; }
        std::complex<double> z = cum[b - base] - cum[a - base];
        return (float)(std::arg(z) * fs / (2.0 * 3.14159265358979));
    }

    float Receiver::toneMag(double centre, double width, double hz) const {
        long a = std::lround(centre - width / 2.0), b = std::lround(centre + width / 2.0);
        if (b <= a) { b = a + 1; }
        if (a < (long)base || b > (long)total) { return 0.0f; }
        const double w = -2.0 * 3.14159265358979 * hz / fs;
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
            searchSample(total - 1);
            if (locked) {
                // Decode once the whole frame is in (a false sync, 3 errors or fewer in 64 bits, is rare enough)
                double lockC = lockN - (phases - 1) / 2.0;
                if (total > lockC + (2816 + 49 + 40 + 2) * sps) {
                    decodeFrame();
                    locked = false;
                }
            }
        }
        trim();
    }

    void Receiver::searchSample(size_t n) {
        const int W = phases;
        if (n + 1 < (size_t)W + base) { return; }
        int p = (int)(n % (size_t)phases);
        std::complex<double> z = cum[n + 1 - base] - cum[n + 1 - W - base];
        float v = (float)(std::arg(z) * fs / (2.0 * 3.14159265358979));
        reg[p] = (reg[p] << 1) | (v < dc[p] ? 1u : 0u);
        dc[p] += (v - dc[p]) / 32.0f;
        if (filled[p] < 64) {
            filled[p]++;
            return;
        }
        if (locked || n < resumeAt) { return; }

        // Candidate syncs: within one symbol keep the one with the fewest bit errors, then the widest eye
        const auto& ms = modes();
        for (int m = 0; m < (int)ms.size(); m++) {
            uint64_t pat = syncPattern(ms[m].code);
            int e = popcount64(reg[p] ^ pat), ei = popcount64(~reg[p] ^ pat);
            int err = std::min(e, ei);
            if (err > 6) { continue; }
            double c = n - (W - 1) / 2.0;
            float eye = 0;
            for (int i = 0; i < 64; i++) { eye += std::abs(avg(c - i * sps, sps) - dc[p]); }
            if (!candidate || err < candErr || (err == candErr && eye > candEye)) {
                if (!candidate) { candN = n; }
                candidate = true;
                candErr = err;
                candEye = eye;
                candMode = m;
                candInv = ei < e;
                lockN = n;
            }
        }
        if (candidate && n > candN + (size_t)phases) {
            candidate = false;
            candErr = 99;
            st.syncs++;
            locked = true;
            lockMode = candMode;
            lockInv = candInv;
        }
    }

    void Receiver::decodeFrame() {
        const Mode mode = modes()[lockMode];
        const double lockC = lockN - (phases - 1) / 2.0;
        resumeAt = lockN + (size_t)sps;   // if this fails, search again straight away

        // Levels from the sync: the expected raw bits split the 64 symbols into high and low tones
        uint64_t pat = syncPattern(mode.code);
        if (lockInv) { pat = ~pat; }
        double s0 = 0, s1 = 0;
        int n0 = 0, n1 = 0;
        for (int i = 0; i < 64; i++) {
            float v = avg(lockC - (63 - i) * sps, sps);
            if ((pat >> (63 - i)) & 1) {
                s1 += v;
                n1++;
            }
            else {
                s0 += v;
                n0++;
            }
        }
        if (!n0 || !n1) { return; }
        // Raw bit 1 is the low tone in normal polarity; t > 0 means a true 1 either way
        double c = (s0 / n0 + s1 / n1) / 2.0, L = (s0 / n0 - s1 / n1) / 2.0;
        if (std::abs(L) < 1.0) { return; }
        // Discriminator averages are pulled towards the centre by noise: find each tone properly, as the frequency
        // with the most energy during the sync symbols that carry it
        double f1 = c + L, f0 = c - L;
        if (mode.levels == 2) {
            auto refine = [&](double guess, bool rawBit) {
                double best = guess, bestE = -1;
                for (double f = guess - 0.8 * std::abs(L); f <= guess + 0.8 * std::abs(L); f += std::abs(L) / 16.0) {
                    double e = 0;
                    for (int i = 0; i < 64; i++) {
                        if (((pat >> (63 - i)) & 1) != (uint64_t)rawBit) { continue; }
                        float m = toneMag(lockC - (63 - i) * sps, sps, f);
                        e += (double)m * m;
                    }
                    if (e > bestE) {
                        bestE = e;
                        best = f;
                    }
                }
                return best;
            };
            // Raw bit 0 symbols carry the c + L tone (a true 1), raw bit 1 symbols the c - L tone
            f1 = refine(c + L, false);
            f0 = refine(c - L, true);
        }
        // 2-level: correlate with the two tones measured from this sync (better than the discriminator when
        // the signal is weak); 4-level: the discriminator, scaled so the outer levels sit at +-1
        auto tAt = [&](double centre, double width) {
            if (mode.levels == 2) {
                float m1 = toneMag(centre, width, f1), m0 = toneMag(centre, width, f0);
                return (m1 - m0) / (m1 + m0 + 1e-12f);
            }
            return (float)((avg(centre, width) - c) / L);
        };
        double spread = 0;
        for (int i = 0; i < 64; i++) {
            float t = (float)((avg(lockC - i * sps, sps) - c) / L);
            spread += (std::abs(t) - 1.0) * (std::abs(t) - 1.0);
        }
        spread = std::sqrt(spread / 64) + 1e-3;

        // Frame information word: the 16 bits after the match finish the inverted A word, then 32 bits of FIW
        uint8_t fb[32];
        float fr[32];
        for (int k = 0; k < 32; k++) {
            float t = tAt(lockC + (17 + k) * sps, sps);
            fb[k] = t > 0;
            fr[k] = std::abs(t);
        }
        int fixed = 0;
        int32_t fiw = decodeWord(fb, fr, &fixed);
        if (fiw < 0 || !checksumOk((uint32_t)fiw)) {
            st.fiwFailed++;
            return;
        }
        st.frames++;
        FrameInfo fi;
        fi.cycle = (fiw >> 4) & 0xF;
        fi.frame = (fiw >> 8) & 0x7F;
        fi.mode = mode;
        fi.fiwCorrected = fixed;
        fi.levelDb = (float)(-20.0 * std::log10(spread));

        // Data: 25 ms of sync 2 after the FIW, then 1760 ms in 11 blocks at the frame's speed
        const double T = fs / mode.baud;
        const double dataStart = lockC + 48 * sps + sps / 2.0 + 40 * sps;
        const int nsym = mode.baud * 1760 / 1000, perBlock = nsym / 11;
        const int nph = mode.phases();
        std::vector<std::vector<uint8_t>> pb(nph);
        std::vector<std::vector<float>> pr(nph);
        double drift = 0;
        for (int blk = 0; blk < 11; blk++) {
            // Timing: small correction per block, by the widest eye
            double bestD = drift;
            float bestEye = -1;
            for (int q = -2; q <= 2; q++) {
                double dd = drift + q * T / 8.0;
                float eye = 0;
                for (int k = 0; k < perBlock; k += 2) {
                    eye += std::abs(tAt(dataStart + (blk * perBlock + k + 0.5) * T + dd, T));
                }
                if (eye > bestEye) {
                    bestEye = eye;
                    bestD = dd;
                }
            }
            drift = std::clamp(bestD, -T / 2.0, T / 2.0);
            for (int k = 0; k < perBlock; k++) {
                int s = blk * perBlock + k;
                float t = tAt(dataStart + (s + 0.5) * T + drift, T);
                // Phase order per symbol: A (and B for 4-level); at 3200 baud odd symbols carry C (and D)
                int ph0 = (mode.baud == 3200 && (s & 1)) ? (mode.levels == 4 ? 2 : 1) : 0;
                pb[ph0].push_back(t > 0);
                pr[ph0].push_back(std::abs(t));
                if (mode.levels == 4) {
                    const float thr = 2.0f / 3.0f;   // inner levels at +-1/3 of the outer
                    pb[ph0 + 1].push_back(std::abs(t) < thr);
                    pr[ph0 + 1].push_back(std::abs(std::abs(t) - thr) * 3.0f);
                }
            }
        }

        static const char names2[] = { 'A', 'C' }, names4[] = { 'A', 'B', 'C', 'D' };
        std::vector<Page> pages;
        for (int ph = 0; ph < nph; ph++) {
            char pname = mode.levels == 4 ? names4[ph] : (nph == 1 ? 'A' : names2[ph]);
            const auto& bits = pb[ph];
            const auto& rel = pr[ph];
            int32_t w[88];
            for (int q = 0; q < 88; q++) {
                uint8_t b[32];
                float r[32];
                for (int i = 0; i < 32; i++) {
                    // Each block's 8 words are sent bit-interleaved: bit i of words 0..7, then bit i+1, ...
                    size_t c2 = (size_t)(q / 8) * 256 + (size_t)i * 8 + (q % 8);
                    b[i] = c2 < bits.size() ? bits[c2] : 0;
                    r[i] = c2 < rel.size() ? rel[c2] : 0.0f;
                }
                w[q] = decodeWord(b, r);
                fi.words++;
                if (w[q] >= 0) { fi.wordsOk++; }
            }
            // Block information word: where the addresses and vectors are
            if (w[0] < 0 || !checksumOk((uint32_t)w[0])) { continue; }
            fi.phasesWithBiw++;
            uint32_t biw = (uint32_t)w[0];
            int aoff = (int)((biw >> 8) & 3) + 1, voff = (int)((biw >> 10) & 0x3F);
            if (voff <= aoff || voff >= 88) { continue; }
            for (int i = aoff; i < voff; i++) {
                if (w[i] < 0) { continue; }
                uint32_t aw = (uint32_t)w[i];
                Page pg;
                pg.cycle = fi.cycle;
                pg.frame = fi.frame;
                pg.phase = pname;
                pg.longAddress = aw < 0x8001 || (aw > 0x1E0000 && aw < 0x1F0001) || aw > 0x1F7FFE;
                if (pg.longAddress) {
                    if (i + 1 >= voff || w[i + 1] < 0) {
                        i++;
                        continue;
                    }
                    pg.capcode = (((uint32_t)w[i + 1] ^ 0x1FFFFF) << 15) + 2068480 + aw;
                }
                else {
                    pg.capcode = aw - 0x8000;
                }
                int vi = voff + (i - aoff);
                if (vi < 88 && w[vi] >= 0) {
                    uint32_t vw = (uint32_t)w[vi];
                    pg.type = (vw >> 4) & 7;
                    pg.vectorChecksumOk = checksumOk(vw);
                    if (pg.type == MSG_SHORT || pg.type == MSG_INSTRUCTION) { pg.lengthWords = 0; }
                    else if (pg.type == MSG_NUMERIC || pg.type == MSG_SPECIAL_NUMERIC || pg.type == MSG_NUMBERED_NUMERIC) {
                        pg.lengthWords = (int)((vw >> 14) & 7) + 1;
                    }
                    else { pg.lengthWords = (int)((vw >> 14) & 0x7F); }
                    pages.push_back(pg);
                }
                if (pg.longAddress) { i++; }
            }
        }
        st.wordsOk += fi.wordsOk;
        st.words += fi.words;
        // Next sync search from the end of this frame's data
        resumeAt = (size_t)std::max<double>((double)lockN + sps, dataStart + 2816 * sps - 64 * sps);
        if (onFrame) { onFrame(fi); }
        for (const auto& p : pages) {
            st.pages++;
            if (onPage) { onPage(p); }
        }
    }

    void Receiver::trim() {
        // Keep enough history for the frame being received (or the sync search when idle)
        size_t keepFrom = total > (size_t)(3 * fs) ? total - (size_t)(3 * fs) : 0;
        if (locked) {
            size_t need = lockN > (size_t)(80 * sps) ? lockN - (size_t)(80 * sps) : 0;
            keepFrom = std::min(keepFrom, need);
        }
        if (keepFrom > base + (size_t)fs) {
            cum.erase(cum.begin(), cum.begin() + (keepFrom - base));
            iq.erase(iq.begin(), iq.begin() + (keepFrom - base));
            base = keepFrom;
        }
    }
}
