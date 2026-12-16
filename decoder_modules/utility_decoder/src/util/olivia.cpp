#include "olivia.h"
#include <algorithm>

namespace util {
    void fft(std::vector<std::complex<float>>& a);

    namespace olivia {
        static const uint64_t SCRAMBLE_OLIVIA = 0xE257E6D0291574ECull, SCRAMBLE_CONTESTIA = 0xEDB88320ull;

        int Params::bitsPerSymbol() const {
            int b = 0;
            while ((1 << b) < tones) { b++; }
            return b;
        }

        // Walsh-Hadamard transforms as in Jalocha's MFSK code (fht.h): FHT(IFHT(x)) = len * x
        template <class T>
        static void FHT(T* d, int len) {
            for (int step = 1; step < len; step *= 2) {
                for (int p = 0; p < len; p += 2 * step) {
                    for (int q = p; q < p + step; q++) {
                        T a = d[q], b = d[q + step];
                        d[q] = b + a;
                        d[q + step] = b - a;
                    }
                }
            }
        }
        template <class T>
        static void IFHT(T* d, int len) {
            for (int step = len / 2; step; step /= 2) {
                for (int p = 0; p < len; p += 2 * step) {
                    for (int q = p; q < p + step; q++) {
                        T a = d[q], b = d[q + step];
                        d[q] = a - b;
                        d[q + step] = a + b;
                    }
                }
            }
        }

        static int toCode(const Params& p, uint8_t c) {
            if (!p.contestia) { return c & 0x7F; }
            if (c >= 'a' && c <= 'z') { c = (uint8_t)(c - 'a' + 'A'); }
            if (c == ' ') { return 59; }
            if (c == '\r') { return 60; }
            if (c == '\n' || c == 0) { return 0; }
            if (c >= 33 && c <= 90) { return c - 32; }
            if (c == 8) { return 61; }
            return '?' - 32;
        }
        static uint8_t fromCode(const Params& p, int c) {
            if (!p.contestia || c == 0) { return (uint8_t)c; }
            if (c == 59) { return ' '; }
            if (c == 60) { return '\r'; }
            if (c == 61) { return 8; }
            return (uint8_t)(c + 32);
        }

        void encodeBlock(const Params& p, const uint8_t* chars, uint8_t* sym) {
            int bps = p.bitsPerSymbol(), spb = p.symbolsPerBlock(), shift = p.contestia ? 5 : 13;
            uint64_t code = p.contestia ? SCRAMBLE_CONTESTIA : SCRAMBLE_OLIVIA;
            std::vector<int> h(spb);
            for (int t = 0; t < spb; t++) { sym[t] = 0; }
            for (int fb = 0; fb < bps; fb++) {
                int c = toCode(p, chars[fb]);
                std::fill(h.begin(), h.end(), 0);
                if (c < spb) { h[c] = 1; }
                else { h[c - spb] = -1; }
                IFHT(h.data(), spb);
                int cb = (fb * shift) & (spb - 1);
                for (int t = 0; t < spb; t++) {
                    if ((code >> cb) & 1) { h[t] = -h[t]; }
                    cb = (cb + 1) & (spb - 1);
                }
                for (int t = 0; t < spb; t++) {
                    if (h[t] < 0) { sym[t] |= (uint8_t)(1 << ((fb + t) % bps)); }
                }
            }
        }

        double decodeBlock(const Params& p, const float* soft, uint8_t* chars) {
            int bps = p.bitsPerSymbol(), spb = p.symbolsPerBlock(), shift = p.contestia ? 5 : 13;
            uint64_t code = p.contestia ? SCRAMBLE_CONTESTIA : SCRAMBLE_OLIVIA;
            std::vector<float> h(spb);
            double sig = 0, noise = 0;
            for (int fb = 0; fb < bps; fb++) {
                int cb = (fb * shift) & (spb - 1);
                for (int t = 0; t < spb; t++) {
                    float b = -soft[t * bps + (fb + t) % bps];   // a 1 bit was sent as -1
                    if ((code >> cb) & 1) { b = -b; }
                    h[t] = b;
                    cb = (cb + 1) & (spb - 1);
                }
                FHT(h.data(), spb);
                float peak = 0;
                int pos = 0;
                double sq = 0;
                for (int t = 0; t < spb; t++) {
                    sq += h[t] * h[t];
                    if (std::fabs(h[t]) > std::fabs(peak)) {
                        peak = h[t];
                        pos = t;
                    }
                }
                sq -= peak * peak;
                int c = pos + (peak < 0 ? spb : 0);
                chars[fb] = fromCode(p, c);
                sig += std::fabs(peak);
                noise += sq / (spb - 1);
            }
            sig /= bps;
            noise = std::sqrt(noise / bps);
            return sig / std::max(1e-9, noise);
        }
    }

    using namespace olivia;

    OliviaMode::OliviaMode(bool contestia, int tones, int bandwidth) {
        p = { contestia, tones, bandwidth };
        rate = 2.0 * bandwidth;
        N = 2 * tones;
        F = 4;
        reset();
    }

    void OliviaMode::reset() {
        hist.assign(2 * N, cf(0, 0));
        count = 0;
        win.resize(2 * N);
        for (int i = 0; i < 2 * N; i++) { win[i] = (float)std::pow(std::sin(PI * (i + 0.5) / (2 * N)), 2); }
        int bps = p.bitsPerSymbol(), spb = p.symbolsPerBlock();
        tracks.assign(4 * (2 * F + 1), Track());
        for (auto& t : tracks) {
            t.soft.assign(spb * bps, 0.0f);
            t.snr.assign(spb, 0.0);
        }
        for (int& s : symIndex) { s = 0; }
        best = bestAlign = -1;
        bestSnr = 0;
        line.clear();
        idleBlocks = 0;
        lastEnd = -1;
    }

    void OliviaMode::process(const cf* iq, int n) {
        int hop = N / 4;
        for (int i = 0; i < n; i++) {
            hist[(size_t)(count % (2 * N))] = iq[i];
            count++;
            if (count >= 2 * N && count % hop == 0) { symbolAt((int)((count / hop) % 4)); }
        }
    }

    void OliviaMode::symbolAt(int phase) {
        int L = 2 * N, T = p.tones, bps = p.bitsPerSymbol(), spb = p.symbolsPerBlock();
        std::vector<std::complex<float>> buf(L);
        for (int i = 0; i < L; i++) { buf[i] = hist[(size_t)((count + i) % L)] * win[i]; }
        fft(buf);
        std::vector<float> E(L);
        for (int b = 0; b < L; b++) { E[b] = std::norm(buf[b]); }
        static thread_local std::vector<int> symOfTone;
        symOfTone.assign(T, 0);
        for (int s = 0; s < T; s++) { symOfTone[toneOf(s)] = s; }
        int si = symIndex[phase]++;
        for (int f = -F; f <= F; f++) {
            Track& tr = tracks[phase * (2 * F + 1) + (f + F)];
            // Tone k sits at (2k - (T-1)) half-tone bins from the centre, plus the offset f
            float e[256];
            double mean = 0;
            for (int k = 0; k < T; k++) {
                int b = 2 * k - (T - 1) + f;
                e[k] = E[(size_t)((b + L) % L)];
                mean += e[k];
            }
            mean = std::max(1e-20, mean / T);
            float* out = &tr.soft[(size_t)tr.pos * bps];
            for (int bit = 0; bit < bps; bit++) {
                float m1 = 0, m0 = 0;
                for (int k = 0; k < T; k++) {
                    if ((symOfTone[k] >> bit) & 1) { m1 = std::max(m1, e[k]); }
                    else { m0 = std::max(m0, e[k]); }
                }
                out[bit] = (float)((m1 - m0) / mean);
            }
            tr.pos = (tr.pos + 1) % spb;
            if (tr.filled < spb) {
                tr.filled++;
                continue;
            }
            // Block of the last spb symbols, oldest first
            std::vector<float> blk((size_t)spb * bps);
            for (int t = 0; t < spb; t++) {
                const float* s = &tr.soft[(size_t)((tr.pos + t) % spb) * bps];
                float r = 0;
                for (int bit = 0; bit < bps; bit++) { r += s[bit] * s[bit]; }
                r = std::sqrt(r / bps) + 1e-9f;
                for (int bit = 0; bit < bps; bit++) { blk[(size_t)t * bps + bit] = std::max(-3.0f, std::min(3.0f, s[bit] / r)); }
            }
            uint8_t ch[8];
            double snr = decodeBlock(p, blk.data(), ch);
            int align = si % spb;
            tr.snr[align] = 0.6 * tr.snr[align] + 0.4 * snr;
            int ti = (int)(&tr - &tracks[0]);
            if (tr.snr[align] > bestSnr * 1.05 || (ti == best && align == bestAlign)) {
                if (!(ti == best && align == bestAlign)) {
                    best = ti;
                    bestAlign = align;
                }
                bestSnr = tr.snr[align];
            }
            if (ti != best || align != bestAlign) { continue; }
            // This block is the one being followed
            if (snr < 4.5 || tr.snr[align] < 4.0) {
                if (++idleBlocks >= 3) {
                    flush(true);
                    bestSnr *= 0.5;   // let another alignment take over if the signal moved
                }
                continue;
            }
            idleBlocks = 0;
            // Never print the same stretch of signal twice (when the followed alignment changes)
            long long start = count - (long long)spb * N - N;
            if (start < lastEnd - N / 2) { continue; }
            lastEnd = count - N;
            for (int k = 0; k < bps; k++) {
                uint8_t c = ch[k];
                if (c == '\r' || c == '\n') {
                    flush(true);
                    continue;
                }
                if (c == 8) {
                    if (!line.empty()) { line.pop_back(); }
                    continue;
                }
                if (c >= 32 && c < 127) {
                    line += (char)c;
                    chars++;
                }
            }
            if (line.size() >= 80) { flush(true); }
        }
    }

    void OliviaMode::flush(bool) {
        std::string t = line;
        t.erase(0, t.find_first_not_of(' '));
        t.erase(t.find_last_not_of(' ') + 1);
        line.clear();
        if (t.empty()) { return; }
        double off = ((best % (2 * F + 1)) - F) * p.baud() / 2;
        emit(p.contestia ? "Contestia" : "Olivia", t, fmt("%d/%d, %+.0f Hz", p.tones, p.bandwidth, off));
    }

    std::string OliviaMode::status() {
        if (best < 0) { return "Listening"; }
        return fmt("Best alignment S/N %.1f (text needs about 5), %d characters so far", bestSnr, chars);
    }
}
