#include "mfsk.h"
#include <algorithm>

namespace util {
    void fft(std::vector<std::complex<float>>& a);

    namespace mfsk {
        // fldigi mfskvaricode.cxx: the code for each character, with its two trailing zeros
        static const unsigned VARI[256] = {
            0x75C, 0x760, 0x768, 0x76C, 0x770, 0x774, 0x778, 0x77C, 0x0A8, 0x780, 0x7A0, 0x7A8, 0x7AC, 0x0AC, 0x7B0, 0x7B4,
            0x7B8, 0x7BC, 0x7C0, 0x7D0, 0x7D4, 0x7D8, 0x7DC, 0x7E0, 0x7E8, 0x7EC, 0x7F0, 0x7F4, 0x7F8, 0x7FC, 0x800, 0xA00,
            0x004, 0x1C0, 0x1FC, 0x2D8, 0x2A8, 0x2A0, 0x200, 0x1BC, 0x1F4, 0x1F0, 0x2B4, 0x1E0, 0x0A0, 0x1D8, 0x1D4, 0x1E8,
            0x0E0, 0x0F0, 0x140, 0x154, 0x174, 0x160, 0x16C, 0x1A0, 0x180, 0x1AC, 0x1EC, 0x1F8, 0x2C0, 0x1DC, 0x2BC, 0x1D0,
            0x280, 0x0BC, 0x100, 0x0D4, 0x0DC, 0x0B8, 0x0F8, 0x150, 0x158, 0x0C0, 0x1B4, 0x17C, 0x0F4, 0x0E8, 0x0FC, 0x0D0,
            0x0EC, 0x1B0, 0x0D8, 0x0B4, 0x0B0, 0x15C, 0x1A8, 0x168, 0x170, 0x178, 0x1B8, 0x2E8, 0x2D0, 0x2EC, 0x2D4, 0x2B0,
            0x2AC, 0x014, 0x060, 0x038, 0x034, 0x008, 0x050, 0x058, 0x030, 0x018, 0x080, 0x070, 0x02C, 0x040, 0x01C, 0x010,
            0x054, 0x078, 0x020, 0x028, 0x00C, 0x03C, 0x06C, 0x068, 0x074, 0x05C, 0x07C, 0x2DC, 0x2B8, 0x2E0, 0x2F0, 0xA80,
            0xAA0, 0xAA8, 0xAAC, 0xAB0, 0xAB4, 0xAB8, 0xABC, 0xAC0, 0xAD0, 0xAD4, 0xAD8, 0xADC, 0xAE0, 0xAE8, 0xAEC, 0xAF0,
            0xAF4, 0xAF8, 0xAFC, 0xB00, 0xB40, 0xB50, 0xB54, 0xB58, 0xB5C, 0xB60, 0xB68, 0xB6C, 0xB70, 0xB74, 0xB78, 0xB7C,
            0x2F4, 0x2F8, 0x2FC, 0x300, 0x340, 0x350, 0x354, 0x358, 0x35C, 0x360, 0x368, 0x36C, 0x370, 0x374, 0x378, 0x37C,
            0x380, 0x3A0, 0x3A8, 0x3AC, 0x3B0, 0x3B4, 0x3B8, 0x3BC, 0x3C0, 0x3D0, 0x3D4, 0x3D8, 0x3DC, 0x3E0, 0x3E8, 0x3EC,
            0x3F0, 0x3F4, 0x3F8, 0x3FC, 0x400, 0x500, 0x540, 0x550, 0x554, 0x558, 0x55C, 0x560, 0x568, 0x56C, 0x570, 0x574,
            0x578, 0x57C, 0x580, 0x5A0, 0x5A8, 0x5AC, 0x5B0, 0x5B4, 0x5B8, 0x5BC, 0x5C0, 0x5D0, 0x5D4, 0x5D8, 0x5DC, 0x5E0,
            0x5E8, 0x5EC, 0x5F0, 0x5F4, 0x5F8, 0x5FC, 0x600, 0x680, 0x6A0, 0x6A8, 0x6AC, 0x6B0, 0x6B4, 0x6B8, 0x6BC, 0x6C0,
            0x6D0, 0x6D4, 0x6D8, 0x6DC, 0x6E0, 0x6E8, 0x6EC, 0x6F0, 0x6F4, 0x6F8, 0x6FC, 0x700, 0x740, 0x750, 0x754, 0x758,
        };
        static const int POLY1 = 0x6D, POLY2 = 0x4F;
        static int parity(unsigned x) {
            int p = 0;
            for (; x; x &= x - 1) { p ^= 1; }
            return p;
        }

        std::vector<int> encodeBits(const std::string& text) {
            std::vector<int> out;
            unsigned reg = 0;
            auto send = [&](int b) {
                reg = ((reg << 1) | (unsigned)b) & 0x7F;
                out.push_back(parity(reg & POLY1));
                out.push_back(parity(reg & POLY2));
            };
            for (unsigned char c : text) {
                unsigned v = VARI[c];
                int n = 0;
                while ((v >> n) > 1) { n++; }
                for (int i = n; i >= 0; i--) { send((v >> i) & 1); }
            }
            return out;
        }

        std::vector<int> encodeSymbols(const std::string& text) {
            auto bits = encodeBits(text);
            Interleaver<int> il(4, 10, true);
            std::vector<int> out;
            for (size_t i = 0; i + 4 <= bits.size(); i += 4) {
                int s[4] = { bits[i], bits[i + 1], bits[i + 2], bits[i + 3] };
                il.symbols(s);
                out.push_back(s[0] << 3 | s[1] << 2 | s[2] << 1 | s[3]);
            }
            return out;
        }

        static int varidec(unsigned v) {
            for (int i = 0; i < 256; i++) {
                if (VARI[i] == v) { return i; }
            }
            return -1;
        }
    }

    using namespace mfsk;
    static const double QMIN = 0.9;

    void MfskMode::Viterbi::reset() {
        for (int s = 0; s < 64; s++) {
            m[s] = s ? -1e9 : 0;
            path[s] = 0;
        }
        quality = 0;
        bits = 0;
    }

    int MfskMode::Viterbi::step(float s1, float s2) {
        double nm[64];
        uint64_t np[64];
        for (int ns = 0; ns < 64; ns++) {
            int b = ns & 1;
            double bestM = -1e300;
            uint64_t bestP = 0;
            for (int hi = 0; hi < 2; hi++) {
                int s = (ns >> 1) | (hi << 5);
                unsigned reg = ((unsigned)s << 1) | (unsigned)b;
                double bm = (parity(reg & POLY1) ? s1 : -s1) + (parity(reg & POLY2) ? s2 : -s2);
                double v = m[s] + bm;
                if (v > bestM) {
                    bestM = v;
                    bestP = (path[s] << 1) | (uint64_t)b;
                }
            }
            nm[ns] = bestM;
            np[ns] = bestP;
        }
        int bs = 0;
        for (int s = 1; s < 64; s++) {
            if (nm[s] > nm[bs]) { bs = s; }
        }
        double top = nm[bs];
        // Quality: how far the best path's metric rose this step, against the soft bits' size
        double prevTop = -1e300;
        for (int s = 0; s < 64; s++) { prevTop = std::max(prevTop, m[s]); }
        double rise = (top - prevTop) / std::max(1e-6, (double)(std::fabs(s1) + std::fabs(s2)));
        quality = 0.98 * quality + 0.02 * rise;
        for (int s = 0; s < 64; s++) {
            m[s] = nm[s] - top;
            path[s] = np[s];
        }
        if (++bits < 40) { return -1; }
        return (int)((path[bs] >> 39) & 1);
    }

    MfskMode::MfskMode(double baud) : baud(baud) {
        N = 32;   // samples a symbol at 32 x baud
        F = 4;
        reset();
    }

    void MfskMode::reset() {
        hist.assign(2 * N, cf(0, 0));
        count = 0;
        tracks.clear();
        tracks.resize(4 * (2 * F + 1));
        for (auto& t : tracks) {
            t.vit[0].reset();
            t.vit[1].reset();
        }
        best = -1;
        line.clear();
        quiet = 0;
    }

    void MfskMode::process(const cf* iq, int n) {
        int hop = N / 4;
        for (int i = 0; i < n; i++) {
            hist[(size_t)(count % (2 * N))] = iq[i];
            count++;
            if (count >= 2 * N && count % hop == 0) { symbolAt((int)((count / hop) % 4)); }
        }
    }

    void MfskMode::symbolAt(int phase) {
        // The last symbol's N samples, zero-padded to 2N: bins of half a tone
        int L = 2 * N;
        std::vector<std::complex<float>> buf(L, std::complex<float>(0, 0));
        for (int i = 0; i < N; i++) { buf[i] = hist[(size_t)((count - N + i) % L)]; }
        fft(buf);
        std::vector<float> E(L);
        for (int b = 0; b < L; b++) { E[b] = std::norm(buf[b]); }
        for (int f = -F; f <= F; f++) {
            int ti = phase * (2 * F + 1) + (f + F);
            Track& tr = tracks[ti];
            float e[16];
            double mean = 0, mx = 0;
            for (int k = 0; k < 16; k++) {
                int b = 2 * k - 15 + f;
                e[k] = E[(size_t)((b + L) % L)];
                mean += e[k];
                mx = std::max(mx, (double)e[k]);
            }
            mean = std::max(1e-20, mean / 16);
            tr.conc = 0.95 * tr.conc + 0.05 * (mx / mean);
            float soft[4];
            for (int bit = 0; bit < 4; bit++) {
                float m1 = 0, m0 = 0;
                for (int k = 0; k < 16; k++) {
                    // tone k carries the symbol whose Gray code is k
                    int s = k;
                    for (int sh = 1; sh < 4; sh <<= 1) { s ^= s >> sh; }
                    if ((s >> (3 - bit)) & 1) { m1 = std::max(m1, e[k]); }
                    else { m0 = std::max(m0, e[k]); }
                }
                soft[bit] = (float)std::max(-4.0, std::min(4.0, (m1 - m0) / mean));
            }
            tr.il.symbols(soft);
            for (int bit = 0; bit < 4; bit++) {
                // Two decoders: pairs starting on even and on odd bits
                if (tr.npend == 1) {
                    int d = tr.vit[0].step(tr.pending, soft[bit]);
                    if (d >= 0 && tr.vit[0].quality >= tr.vit[1].quality) { decoded(tr, d); }
                    tr.npend = 0;
                }
                else {
                    if (tr.haveHalf) {
                        int d = tr.vit[1].step(tr.half, soft[bit]);
                        if (d >= 0 && tr.vit[1].quality > tr.vit[0].quality) { decoded(tr, d); }
                    }
                    tr.pending = soft[bit];
                    tr.npend = 1;
                }
                tr.half = soft[bit];
                tr.haveHalf = true;
            }
        }
        if (phase == 0) {
            // Follow the track whose Viterbi decoder fits best (whole-tone offsets look just as clean in the spectrum)
            auto q = [&](int i) { return std::max(tracks[i].vit[0].quality, tracks[i].vit[1].quality); };
            int b = 0;
            for (int i = 1; i < (int)tracks.size(); i++) {
                if (q(i) > q(b)) { b = i; }
            }
            if (best < 0 || q(b) > q(best) + 0.05 || q(best) < QMIN) { best = b; }
            if (q(best) < QMIN) {
                if (++quiet == (int)(2 * baud)) { flush(); }
            }
            else { quiet = 0; }
        }
    }

    void MfskMode::decoded(Track& tr, int bit) {
        tr.shreg = (tr.shreg << 1) | (unsigned)bit;
        if ((tr.shreg & 7) == 1) {
            int c = varidec(tr.shreg >> 1);
            tr.shreg = 1;
            if (c < 0 || &tr != &tracks[best] || std::max(tr.vit[0].quality, tr.vit[1].quality) < QMIN) { return; }
            if (c == '\r' || c == '\n') {
                flush();
                return;
            }
            if (c == 8) {
                if (!line.empty()) { line.pop_back(); }
                return;
            }
            if (c >= 32 && c < 127) {
                line += (char)c;
                chars++;
                if (line.size() >= 80) { flush(); }
            }
        }
        if (tr.shreg > 0xFFFFF) { tr.shreg = 1; }
    }

    void MfskMode::flush() {
        std::string t = line;
        line.clear();
        t.erase(0, t.find_first_not_of(' '));
        t.erase(t.find_last_not_of(' ') + 1);
        if (t.empty() || best < 0) { return; }
        double off = ((best % (2 * F + 1)) - F) * baud / 2;
        emit(baud > 20 ? "MFSK32" : "MFSK16", t, fmt("%+.0f Hz", off));
    }

    std::string MfskMode::status() {
        if (best < 0) { return "Listening"; }
        return fmt("Decoder fit %.2f (text above %.2f), %d characters", std::max(tracks[best].vit[0].quality, tracks[best].vit[1].quality), QMIN, chars);
    }
}
