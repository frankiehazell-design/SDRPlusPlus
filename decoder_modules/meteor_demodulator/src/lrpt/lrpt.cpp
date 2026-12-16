#include "lrpt.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace lrpt {

    // ---- Convolutional code -------------------------------------------------

    static inline uint8_t parity7(uint32_t x) {
        x ^= x >> 4;
        return (uint8_t)((0x6996 >> (x & 0xF)) & 1);
    }
    static const uint32_t G1 = 0x4F, G2 = 0x6D;   // 171 and 133 octal, newest bit at the LSB

    void convEncode(const uint8_t* bits, size_t n, std::vector<uint8_t>& out, uint8_t& state) {
        for (size_t i = 0; i < n; i++) {
            uint32_t reg = (((uint32_t)state << 1) | (bits[i] & 1)) & 0x7F;
            out.push_back(parity7(reg & G1));
            out.push_back(parity7(reg & G2));
            state = (uint8_t)(reg & 0x3F);
        }
    }

    void viterbiDecode(const int8_t* soft, size_t n, uint8_t* out) {
        static uint8_t outs[64][2];
        static bool init = false;
        if (!init) {
            for (int p = 0; p < 64; p++) {
                for (int b = 0; b < 2; b++) {
                    uint32_t reg = ((uint32_t)p << 1 | b) & 0x7F;
                    outs[p][b] = (uint8_t)(parity7(reg & G1) << 1 | parity7(reg & G2));
                }
            }
            init = true;
        }
        std::vector<uint64_t> dec(n);
        int32_t pm[64] = { 0 }, npm[64];
        for (size_t t = 0; t < n; t++) {
            int s1 = soft[2 * t], s2 = soft[2 * t + 1];
            int bm[4] = { -s1 - s2, -s1 + s2, s1 - s2, s1 + s2 };   // index = (o1 << 1) | o2
            uint64_t d = 0;
            for (int ns = 0; ns < 64; ns++) {
                int b = ns & 1, p0 = ns >> 1, p1 = p0 | 32;
                int32_t m0 = pm[p0] + bm[outs[p0][b]], m1 = pm[p1] + bm[outs[p1][b]];
                if (m1 > m0) {
                    npm[ns] = m1;
                    d |= 1ull << ns;
                }
                else { npm[ns] = m0; }
            }
            dec[t] = d;
            // Keep the metrics small
            int32_t mx = npm[0];
            for (int s = 1; s < 64; s++) { mx = std::max(mx, npm[s]); }
            for (int s = 0; s < 64; s++) { pm[s] = npm[s] - mx; }
        }
        int s = 0;
        for (int k = 1; k < 64; k++) {
            if (pm[k] > pm[s]) { s = k; }
        }
        for (size_t t = n; t-- > 0;) {
            out[t] = (uint8_t)(s & 1);
            int x = (int)((dec[t] >> s) & 1);
            s = (s >> 1) | (x << 5);
        }
    }

    // ---- Randomiser ---------------------------------------------------------

    const uint8_t* pnSequence() {
        static uint8_t pn[1020];
        static bool init = false;
        if (!init) {
            std::vector<uint8_t> s(8, 1);
            while (s.size() < 1020 * 8) {
                size_t n = s.size() - 8;
                s.push_back(s[n + 7] ^ s[n + 5] ^ s[n + 3] ^ s[n]);
            }
            for (int i = 0; i < 1020; i++) {
                uint8_t b = 0;
                for (int j = 0; j < 8; j++) { b = (uint8_t)(b << 1 | s[i * 8 + j]); }
                pn[i] = b;
            }
            init = true;
        }
        return pn;
    }

    // ---- Reed-Solomon -------------------------------------------------------

    namespace {
        struct Gf {
            uint8_t exp[512], log[256];
            uint8_t toConv[256], toDual[256];   // dual basis <-> conventional
            uint8_t gen[33];                     // generator polynomial, gen[0] = x^32 coefficient
            Gf() {
                int x = 1;
                for (int i = 0; i < 255; i++) {
                    exp[i] = (uint8_t)x;
                    log[x] = (uint8_t)i;
                    x <<= 1;
                    if (x & 0x100) { x ^= 0x187; }
                }
                for (int i = 255; i < 512; i++) { exp[i] = exp[i - 255]; }
                log[0] = 0;
                // CCSDS conversion matrix (as in Phil Karn's libfec)
                const uint8_t tal[8] = { 0x8d, 0xef, 0xec, 0x86, 0xfa, 0x99, 0xaf, 0x7b };
                for (int i = 0; i < 256; i++) {
                    uint8_t t = 0;
                    for (int j = 0; j < 8; j++) {
                        for (int k = 0; k < 8; k++) {
                            if (i & (1 << k)) { t ^= tal[7 - k] & (1 << j); }
                        }
                    }
                    toDual[i] = t;
                    toConv[t] = (uint8_t)i;
                }
                // g(x) = prod over j=112..143 of (x - alpha^(11 j))
                uint8_t g[33] = { 1 };
                int deg = 0;
                for (int j = 112; j < 144; j++) {
                    uint8_t r = exp[(11 * j) % 255];
                    // multiply g by (x + r): g has g[0] as highest degree
                    uint8_t ng[33] = { 0 };
                    for (int i = 0; i <= deg; i++) {
                        ng[i] ^= g[i];
                        ng[i + 1] ^= mul(g[i], r);
                    }
                    deg++;
                    memcpy(g, ng, sizeof(g));
                }
                memcpy(gen, g, sizeof(gen));
            }
            uint8_t mul(uint8_t a, uint8_t b) const { return (a && b) ? exp[log[a] + log[b]] : 0; }
            uint8_t div(uint8_t a, uint8_t b) const { return a ? exp[(log[a] + 255 - log[b]) % 255] : 0; }
            uint8_t pw(int e) const { return exp[((e % 255) + 255) % 255]; }   // alpha^e
        };
        const Gf& gf() {
            static Gf g;
            return g;
        }
    }

    void rsEncode(const uint8_t* data223, uint8_t* parity32) {
        const Gf& G = gf();
        uint8_t r[32] = { 0 };
        for (int i = 0; i < 223; i++) {
            uint8_t fb = G.toConv[data223[i]] ^ r[0];
            memmove(r, r + 1, 31);
            r[31] = 0;
            if (fb) {
                for (int j = 0; j < 32; j++) { r[j] ^= G.mul(fb, G.gen[j + 1]); }
            }
        }
        for (int j = 0; j < 32; j++) { parity32[j] = G.toDual[r[j]]; }
    }

    int rsDecode(uint8_t* cw) {
        const Gf& G = gf();
        uint8_t c[255];
        for (int i = 0; i < 255; i++) { c[i] = G.toConv[cw[i]]; }
        // Syndromes S_i = c(beta^(112+i)), beta = alpha^11; c[0] is the x^254 coefficient
        uint8_t S[32];
        bool zero = true;
        for (int i = 0; i < 32; i++) {
            int e = 11 * (112 + i);
            uint8_t s = 0;
            for (int k = 0; k < 255; k++) { s = G.mul(s, G.pw(e)) ^ c[k]; }
            S[i] = s;
            zero = zero && s == 0;
        }
        if (zero) { return 0; }
        // Berlekamp-Massey
        uint8_t L_[33] = { 1 }, B[33] = { 1 }, T[33];
        int L = 0, m = 1;
        uint8_t b = 1;
        for (int n = 0; n < 32; n++) {
            uint8_t d = S[n];
            for (int i = 1; i <= L; i++) { d ^= G.mul(L_[i], S[n - i]); }
            if (d == 0) {
                m++;
                continue;
            }
            uint8_t coef = G.div(d, b);
            memcpy(T, L_, sizeof(T));
            for (int i = 0; i + m < 33; i++) { L_[i + m] ^= G.mul(coef, B[i]); }
            if (2 * L <= n) {
                L = n + 1 - L;
                memcpy(B, T, sizeof(B));
                b = d;
                m = 1;
            }
            else { m++; }
        }
        if (L > 16) { return -1; }
        // Chien search: an error at the x^e coefficient has locator X = beta^e, a root of L_ at X^-1
        int pos[16], np = 0;
        for (int e = 0; e < 255; e++) {
            uint8_t xinv = G.pw(-11 * e);
            uint8_t v = 0, xp = 1;
            for (int i = 0; i <= L; i++) {
                v ^= G.mul(L_[i], xp);
                xp = G.mul(xp, xinv);
            }
            if (v == 0) {
                if (np == 16) { return -1; }
                pos[np++] = e;
            }
        }
        if (np != L) { return -1; }
        // Omega = S(x) L_(x) mod x^32
        uint8_t Om[32] = { 0 };
        for (int i = 0; i < 32; i++) {
            for (int j = 0; j <= std::min(i, L); j++) { Om[i] ^= G.mul(L_[j], S[i - j]); }
        }
        // Forney: Y = X^(1-112) Omega(X^-1) / L_'(X^-1)
        for (int k = 0; k < np; k++) {
            int e = pos[k];
            uint8_t xinv = G.pw(-11 * e);
            uint8_t om = 0, xp = 1;
            for (int i = 0; i < 32; i++) {
                om ^= G.mul(Om[i], xp);
                xp = G.mul(xp, xinv);
            }
            uint8_t der = 0;
            for (int i = 1; i <= L; i += 2) { der ^= G.mul(L_[i], G.pw(-11 * e * (i - 1))); }
            if (der == 0) { return -1; }
            uint8_t y = G.mul(G.pw(11 * e * (1 - 112)), G.div(om, der));
            c[254 - e] ^= y;
        }
        for (int i = 0; i < 255; i++) { cw[i] = G.toDual[c[i]]; }
        return np;
    }

    // ---- MSU-MR blocks (JPEG-style) -----------------------------------------

    namespace {
        const int ZIGZAG[64] = { 0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48,
                                 41, 34, 27, 20, 13, 6, 7, 14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23,
                                 30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63 };
        const int STD_QT[64] = { 16, 11, 10, 16, 24, 40, 51, 61, 12, 12, 14, 19, 26, 58, 60, 55, 14, 13, 16, 24, 40, 57,
                                 69, 56, 14, 17, 22, 29, 51, 87, 80, 62, 18, 22, 37, 56, 68, 109, 103, 77, 24, 35, 55, 64,
                                 81, 104, 113, 92, 49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103, 99 };
        const uint8_t DC_BITS[16] = { 0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0 };
        const uint8_t DC_VALS[12] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11 };
        const uint8_t AC_BITS[16] = { 0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d };
        const uint8_t AC_VALS[162] = {
            0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07, 0x22, 0x71, 0x14,
            0x32, 0x81, 0x91, 0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0, 0x24, 0x33, 0x62, 0x72, 0x82, 0x09,
            0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a,
            0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65,
            0x66, 0x67, 0x68, 0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88,
            0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7, 0xa8, 0xa9,
            0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca,
            0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea,
            0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8, 0xf9, 0xfa
        };

        struct Huff {
            int mincode[17], maxcode[17], valptr[17];
            const uint8_t* vals;
            uint16_t code[256];
            uint8_t len[256];
            Huff(const uint8_t* bits, const uint8_t* v) : vals(v) {
                int c = 0, k = 0;
                memset(len, 0, sizeof(len));
                for (int l = 1; l <= 16; l++) {
                    valptr[l] = k;
                    mincode[l] = c;
                    for (int i = 0; i < bits[l - 1]; i++) {
                        code[v[k]] = (uint16_t)c;
                        len[v[k]] = (uint8_t)l;
                        c++;
                        k++;
                    }
                    maxcode[l] = bits[l - 1] ? c - 1 : -1;
                    c <<= 1;
                }
            }
        };
        const Huff& dcHuff() {
            static Huff h(DC_BITS, DC_VALS);
            return h;
        }
        const Huff& acHuff() {
            static Huff h(AC_BITS, AC_VALS);
            return h;
        }

        struct BitReader {
            const uint8_t* d;
            size_t len, pos = 0;
            BitReader(const uint8_t* d, size_t len) : d(d), len(len) {}
            int bit() {
                if (pos >= len * 8) { return -1; }
                int b = (d[pos >> 3] >> (7 - (pos & 7))) & 1;
                pos++;
                return b;
            }
            int bits(int n) {
                int v = 0;
                for (int i = 0; i < n; i++) {
                    int b = bit();
                    if (b < 0) { return -1; }
                    v = v << 1 | b;
                }
                return v;
            }
            int huff(const Huff& h) {
                int c = 0;
                for (int l = 1; l <= 16; l++) {
                    int b = bit();
                    if (b < 0) { return -1; }
                    c = c << 1 | b;
                    if (h.maxcode[l] >= 0 && c >= h.mincode[l] && c <= h.maxcode[l]) { return h.vals[h.valptr[l] + c - h.mincode[l]]; }
                }
                return -1;
            }
        };

        inline int extend(int v, int s) { return v < (1 << (s - 1)) ? v - (1 << s) + 1 : v; }

        const float* cosTable() {
            static float c[64];
            static bool init = false;
            if (!init) {
                for (int x = 0; x < 8; x++) {
                    for (int u = 0; u < 8; u++) {
                        double cu = u == 0 ? std::sqrt(0.5) : 1.0;
                        c[x * 8 + u] = (float)(cu * std::cos((2 * x + 1) * u * 3.14159265358979 / 16.0) / 2.0);
                    }
                }
                init = true;
            }
            return c;
        }
    }

    void quantTable(int q, int table[64]) {
        if (q < 1) { q = 1; }
        double f = (q > 20 && q < 50) ? 5000.0 / q : 200.0 - 2.0 * q;
        for (int i = 0; i < 64; i++) { table[i] = std::max(1, (int)std::lround(f / 100.0 * STD_QT[i])); }
    }

    int decodeMcus(const uint8_t* data, size_t len, int q, uint8_t pixels[MCUS_PER_PACKET][64]) {
        int qt[64];
        quantTable(q, qt);
        const float* C = cosTable();
        BitReader br(data, len);
        int prevDc = 0;
        for (int m = 0; m < MCUS_PER_PACKET; m++) {
            int coef[64] = { 0 };
            int cat = br.huff(dcHuff());
            if (cat < 0 || cat > 11) { return m; }
            int diff = 0;
            if (cat) {
                int v = br.bits(cat);
                if (v < 0) { return m; }
                diff = extend(v, cat);
            }
            prevDc += diff;
            coef[0] = prevDc;
            for (int k = 1; k < 64;) {
                int rs = br.huff(acHuff());
                if (rs < 0) { return m; }
                int r = rs >> 4, s = rs & 15;
                if (s == 0) {
                    if (r == 15) {
                        k += 16;
                        continue;
                    }
                    break;   // end of block
                }
                k += r;
                if (k > 63) { return m; }
                int v = br.bits(s);
                if (v < 0) { return m; }
                coef[k++] = extend(v, s);
            }
            float F[64] = { 0 };
            for (int i = 0; i < 64; i++) { F[ZIGZAG[i]] = (float)(coef[i] * qt[ZIGZAG[i]]); }
            // Separable inverse DCT
            float tmp[64];
            for (int y = 0; y < 8; y++) {
                for (int u = 0; u < 8; u++) {
                    float s = 0;
                    for (int v = 0; v < 8; v++) { s += C[y * 8 + v] * F[v * 8 + u]; }
                    tmp[y * 8 + u] = s;
                }
            }
            for (int y = 0; y < 8; y++) {
                for (int x = 0; x < 8; x++) {
                    float s = 0;
                    for (int u = 0; u < 8; u++) { s += C[x * 8 + u] * tmp[y * 8 + u]; }
                    pixels[m][y * 8 + x] = (uint8_t)std::clamp((int)std::lround(s + 128.0f), 0, 255);
                }
            }
        }
        return MCUS_PER_PACKET;
    }

    std::vector<uint8_t> encodeMcus(const uint8_t pixels[][64], int count, int q) {
        int qt[64];
        quantTable(q, qt);
        const float* C = cosTable();
        std::vector<uint8_t> out;
        uint32_t acc = 0;
        int nacc = 0;
        auto put = [&](uint32_t v, int n) {
            for (int i = n - 1; i >= 0; i--) {
                acc = acc << 1 | ((v >> i) & 1);
                if (++nacc == 8) {
                    out.push_back((uint8_t)acc);
                    acc = 0;
                    nacc = 0;
                }
            }
        };
        auto putHuff = [&](const Huff& h, int sym) { put(h.code[sym], h.len[sym]); };
        auto category = [](int v) {
            int a = std::abs(v), s = 0;
            while (a) {
                s++;
                a >>= 1;
            }
            return s;
        };
        int prevDc = 0;
        for (int m = 0; m < count; m++) {
            float tmp[64], F[64];
            for (int y = 0; y < 8; y++) {
                for (int u = 0; u < 8; u++) {
                    float s = 0;
                    for (int x = 0; x < 8; x++) { s += C[x * 8 + u] * ((float)pixels[m][y * 8 + x] - 128.0f); }
                    tmp[y * 8 + u] = s;
                }
            }
            for (int v = 0; v < 8; v++) {
                for (int u = 0; u < 8; u++) {
                    float s = 0;
                    for (int y = 0; y < 8; y++) { s += C[y * 8 + v] * tmp[y * 8 + u]; }
                    F[v * 8 + u] = s;
                }
            }
            int coef[64];
            for (int i = 0; i < 64; i++) { coef[i] = (int)std::lround(F[ZIGZAG[i]] / qt[ZIGZAG[i]]); }
            int diff = coef[0] - prevDc;
            prevDc = coef[0];
            int cat = category(diff);
            putHuff(dcHuff(), cat);
            if (cat) { put((uint32_t)(diff < 0 ? diff + (1 << cat) - 1 : diff), cat); }
            int last = 63;
            while (last > 0 && coef[last] == 0) { last--; }
            int run = 0;
            for (int k = 1; k <= last; k++) {
                if (coef[k] == 0) {
                    run++;
                    continue;
                }
                while (run > 15) {
                    putHuff(acHuff(), 0xF0);
                    run -= 16;
                }
                int s = category(coef[k]);
                putHuff(acHuff(), (run << 4) | s);
                put((uint32_t)(coef[k] < 0 ? coef[k] + (1 << s) - 1 : coef[k]), s);
                run = 0;
            }
            if (last < 63) { putHuff(acHuff(), 0x00); }
        }
        while (nacc) { put(1, 1); }
        return out;
    }

    // ---- PNG ----------------------------------------------------------------

    bool writePng(const std::string& path, const std::vector<uint8_t>& px, int w, int h, int ch) {
        static uint32_t crcTable[256];
        static bool init = false;
        if (!init) {
            for (uint32_t n = 0; n < 256; n++) {
                uint32_t c = n;
                for (int k = 0; k < 8; k++) { c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1; }
                crcTable[n] = c;
            }
            init = true;
        }
        auto crc32 = [&](const uint8_t* d, size_t n, uint32_t c) {
            for (size_t i = 0; i < n; i++) { c = crcTable[(c ^ d[i]) & 0xFF] ^ (c >> 8); }
            return c;
        };
        std::vector<uint8_t> raw;
        raw.reserve((size_t)(w * ch + 1) * h);
        for (int y = 0; y < h; y++) {
            raw.push_back(0);
            raw.insert(raw.end(), px.begin() + (size_t)y * w * ch, px.begin() + (size_t)(y + 1) * w * ch);
        }
        std::vector<uint8_t> z = { 0x78, 0x01 };
        size_t off = 0;
        do {
            size_t n = std::min<size_t>(65535, raw.size() - off);
            z.push_back(off + n == raw.size() ? 1 : 0);
            z.push_back((uint8_t)(n & 0xFF));
            z.push_back((uint8_t)(n >> 8));
            z.push_back((uint8_t)(~n & 0xFF));
            z.push_back((uint8_t)((~n >> 8) & 0xFF));
            z.insert(z.end(), raw.begin() + off, raw.begin() + off + n);
            off += n;
        } while (off < raw.size());
        uint32_t a = 1, b = 0;
        for (uint8_t v : raw) {
            a = (a + v) % 65521;
            b = (b + a) % 65521;
        }
        uint32_t adler = (b << 16) | a;
        for (int s = 24; s >= 0; s -= 8) { z.push_back((uint8_t)(adler >> s)); }
        FILE* f = fopen(path.c_str(), "wb");
        if (!f) { return false; }
        auto be32 = [&](uint32_t v) {
            uint8_t b4[4] = { (uint8_t)(v >> 24), (uint8_t)(v >> 16), (uint8_t)(v >> 8), (uint8_t)v };
            fwrite(b4, 1, 4, f);
        };
        auto chunk = [&](const char* type, const std::vector<uint8_t>& d) {
            be32((uint32_t)d.size());
            fwrite(type, 1, 4, f);
            if (!d.empty()) { fwrite(d.data(), 1, d.size(), f); }
            uint32_t c = crc32((const uint8_t*)type, 4, 0xFFFFFFFFu);
            c = crc32(d.data(), d.size(), c);
            be32(c ^ 0xFFFFFFFFu);
        };
        const uint8_t sig[8] = { 0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n' };
        fwrite(sig, 1, 8, f);
        std::vector<uint8_t> ihdr = { (uint8_t)(w >> 24), (uint8_t)(w >> 16), (uint8_t)(w >> 8), (uint8_t)w,
                                      (uint8_t)(h >> 24), (uint8_t)(h >> 16), (uint8_t)(h >> 8), (uint8_t)h,
                                      8, (uint8_t)(ch == 3 ? 2 : 0), 0, 0, 0 };
        chunk("IHDR", ihdr);
        chunk("IDAT", z);
        chunk("IEND", {});
        bool ok = ferror(f) == 0;
        fclose(f);
        return ok;
    }

    // ---- Decoder ------------------------------------------------------------

    namespace {
        // The 26 coded symbols of sync word bits 6..31 (they no longer depend on the bits before the sync word),
        // as +-1 for (G1, G2). nrzm: the sync word as Meteor-M2-3 and later send it, differentially coded (NRZ-M:
        // each bit sent is the data bit XOR the bit sent before it) ahead of the convolutional code. The bit before
        // the sync word is not known, but the other choice inverts every bit, and so every coded symbol (both code
        // polynomials have odd weight): a 180 degree turn, which the 8 transforms already cover.
        struct SyncPattern {
            int p1[26], p2[26];
            SyncPattern(bool nrzm) {
                uint8_t bits[32];
                uint8_t prev = 0;
                for (int i = 0; i < 32; i++) {
                    bits[i] = (ASM >> (31 - i)) & 1;
                    if (nrzm) { bits[i] = prev = (uint8_t)(bits[i] ^ prev); }
                }
                std::vector<uint8_t> out;
                uint8_t st = 0;
                convEncode(bits, 32, out, st);
                for (int k = 0; k < 26; k++) {
                    p1[k] = out[2 * (k + 6)] ? 1 : -1;
                    p2[k] = out[2 * (k + 6) + 1] ? 1 : -1;
                }
            }
        };
        const SyncPattern& syncPattern(bool nrzm) {
            static SyncPattern plain(false), diff(true);
            return nrzm ? diff : plain;
        }
        const int MARGIN = 48;   // symbols of Viterbi run-in before a frame and run-out after it

        // The 8 ways QPSK can arrive: 4 rotations, with or without I and Q swapped
        inline void transform(int t, int i, int q, int& oi, int& oq) {
            if (t & 4) { std::swap(i, q); }
            switch (t & 3) {
            case 0: oi = i; oq = q; break;
            case 1: oi = q; oq = -i; break;
            case 2: oi = -i; oq = -q; break;
            default: oi = -q; oq = i; break;
            }
        }
    }

    void Decoder::reset() {
        std::lock_guard<std::mutex> lck(mtx_);
        st_ = Stats();
        buf_.clear();
        frameStart_ = 0;
        badRun_ = 0;
        vc_.clear();
        pk_.clear();
        layout_.clear();
        layoutN_ = 0;
        lines_.clear();
        linesN_ = 0;
        layoutStrips_ = 0;
    }

    // Sync word correlation for frame start `pos` (symbol of the sync word's first bit) under transform t,
    // and the sum of |soft| over the same symbols
    static void corrAt(const std::vector<int8_t>& b, size_t pos, int t, bool nrzm, int& c, int& mag) {
        const SyncPattern& P = syncPattern(nrzm);
        c = 0;
        mag = 0;
        for (int k = 0; k < 26; k++) {
            size_t s = pos + 6 + k;
            int i, q;
            transform(t, b[2 * s], b[2 * s + 1], i, q);
            c += P.p1[k] * i + P.p2[k] * q;
            mag += std::abs(i) + std::abs(q);
        }
        // Differentially coded, each frame's sync word comes inverted or not, as the last bit before it was sent
        if (nrzm) { c = std::abs(c); }
    }

    bool Decoder::search() {
        // Keep looking a frame further on until there is not enough data left: one look per push would fall behind
        // when pushes are bigger than a frame (decoding a file), and never reach the signal after a fade
        while (buf_.size() / 2 >= (size_t)(3 * FRAME_BITS + 64)) {
            if (searchOnce()) { return true; }
        }
        return false;
    }

    bool Decoder::searchOnce() {
        // Over three frames' worth of symbols: the offset and transform where the coded sync word shows up in all
        // three. With two frames and a 0.5 threshold, noise alone locked several times a minute.
        size_t nsym = buf_.size() / 2;
        if (nsym < (size_t)(3 * FRAME_BITS + 64)) { return false; }
        // Both ways the sync word may be sent: plain (Meteor-M2) and differentially coded (Meteor-M2-3 on)
        int bestT = 0, bestC = -1 << 30, bestMag = 1;
        bool bestD = false;
        size_t bestN = 0;
        for (int d = 0; d < 2; d++) {
            for (int t = 0; t < 8; t++) {
                for (size_t n = 0; n < (size_t)FRAME_BITS; n++) {
                    int c1, m1, c2, m2, c3, m3;
                    corrAt(buf_, n, t, d, c1, m1);
                    corrAt(buf_, n + FRAME_BITS, t, d, c2, m2);
                    if (c1 + c2 <= bestC - 2 * 26 * 127) { continue; }   // cannot win even with a perfect third
                    corrAt(buf_, n + 2 * FRAME_BITS, t, d, c3, m3);
                    if (c1 + c2 + c3 > bestC) {
                        bestC = c1 + c2 + c3;
                        bestMag = std::max(1, m1 + m2 + m3);
                        bestT = t;
                        bestD = d;
                        bestN = n;
                    }
                }
            }
        }
        // Noise gives a ratio of about 1/(0.8 sqrt(N)) per try (N = 156 soft values: 0.1); 0.62 is 6 sigma, and a
        // signal clean enough for Viterbi to work scores 0.7 or more
        if ((double)bestC / bestMag < 0.62) {
            // Nothing here: drop a frame's worth and wait for more
            buf_.erase(buf_.begin(), buf_.begin() + 2 * FRAME_BITS);
            return false;
        }
        st_.locked = true;
        st_.locks++;
        st_.transform = bestT;
        st_.differential = bestD;
        frameStart_ = bestN;
        badRun_ = 0;
        return true;
    }

    void Decoder::push(const int8_t* iq, size_t symbols) {
        std::lock_guard<std::mutex> lck(mtx_);
        st_.symbols += symbols;
        size_t old = buf_.size();
        buf_.resize(old + 2 * symbols);
        for (size_t i = 0; i < 2 * symbols; i++) { buf_[old + i] = (int8_t)std::max<int>(-127, iq[i]); }
        while (true) {
            if (!st_.locked && !search()) { return; }
            if (frameStart_ < (size_t)MARGIN) { frameStart_ += FRAME_BITS; }
            size_t nsym = buf_.size() / 2;
            if (frameStart_ + FRAME_BITS + MARGIN + 8 > nsym) { break; }
            // Follow small timing slips: the best sync correlation within +-8 symbols
            int t = st_.transform, best = -1 << 30, bestMag = 1;
            size_t at = frameStart_;
            for (int d = -8; d <= 8; d++) {
                int c, m;
                corrAt(buf_, frameStart_ + d, t, st_.differential, c, m);
                if (c > best) {
                    best = c;
                    bestMag = std::max(1, m);
                    at = frameStart_ + d;
                }
            }
            frameStart_ = at;
            // 0.5 as in search(): noise alone tops 0.3 on about 1 frame in 4 (best of 17 offsets), which kept a lost
            // lock from ever letting go
            decodeFrame(frameStart_, (double)best / bestMag >= 0.5);
            frameStart_ += FRAME_BITS;
            if (badRun_ >= 4) {
                // Lost it: search again from here
                st_.locked = false;
                buf_.erase(buf_.begin(), buf_.begin() + 2 * (frameStart_ - MARGIN));
                frameStart_ = 0;
                continue;
            }
        }
        // Drop what is behind the next frame's run-in
        if (st_.locked && frameStart_ > (size_t)(MARGIN + FRAME_BITS)) {
            size_t drop = frameStart_ - MARGIN;
            buf_.erase(buf_.begin(), buf_.begin() + 2 * drop);
            frameStart_ -= drop;
        }
    }

    // syncSeen: the coded sync word clearly shows at this position. Then a Viterbi error burst over the decoded
    // sync word does not cost the frame: Reed-Solomon decides whether its data are good.
    void Decoder::decodeFrame(size_t start, bool syncSeen) {
        size_t n = FRAME_BITS + 2 * MARGIN;
        std::vector<int8_t> soft(2 * n);
        for (size_t k = 0; k < n; k++) {
            size_t s = start - MARGIN + k;
            int i, q;
            transform(st_.transform, buf_[2 * s], buf_[2 * s + 1], i, q);
            soft[2 * k] = (int8_t)i;
            soft[2 * k + 1] = (int8_t)q;
        }
        std::vector<uint8_t> bits(n);
        viterbiDecode(soft.data(), n, bits.data());
        if (st_.differential) {
            // Undo NRZ-M: data bit = bit received XOR the one before it (the run-in gives the first one its neighbour)
            for (size_t k = MARGIN + FRAME_BITS - 1; k >= (size_t)MARGIN; k--) { bits[k] ^= bits[k - 1]; }
        }
        uint8_t frame[FRAME_BYTES];
        for (int b = 0; b < FRAME_BYTES; b++) {
            uint8_t v = 0;
            for (int j = 0; j < 8; j++) { v = (uint8_t)(v << 1 | bits[MARGIN + b * 8 + j]); }
            frame[b] = v;
        }
        st_.frames++;
        uint32_t sync = (uint32_t)frame[0] << 24 | (uint32_t)frame[1] << 16 | (uint32_t)frame[2] << 8 | frame[3];
        uint32_t x = sync ^ ASM;
        int errs = 0;
        while (x) {
            errs += x & 1;
            x >>= 1;
        }
        if (errs > 4 && !syncSeen) {
            st_.framesBadSync++;
            badRun_++;
            return;
        }
        badRun_ = 0;
        handleFrame(frame);
    }

    void Decoder::handleFrame(uint8_t* frame) {
        const uint8_t* pn = pnSequence();
        uint8_t* d = frame + 4;
        for (int i = 0; i < 1020; i++) { d[i] ^= pn[i]; }
        uint8_t cw[4][255];
        for (int i = 0; i < 1020; i++) { cw[i % 4][i / 4] = d[i]; }
        bool ok = true;
        for (int k = 0; k < 4; k++) {
            int r = rsDecode(cw[k]);
            if (r < 0) {
                st_.rsFailed++;
                ok = false;
            }
            else {
                st_.rsOk++;
                st_.rsCorrected += r;
            }
        }
        if (!ok) {
            // A damaged frame breaks the packet stream on every channel
            for (auto& [id, v] : vc_) { v.valid = false; }
            return;
        }
        uint8_t vcdu[892];
        for (int i = 0; i < 892; i++) { vcdu[i] = cw[i % 4][i / 4]; }
        handleVcdu(vcdu);
    }

    void Decoder::handleVcdu(const uint8_t* v) {
        st_.vcdus++;
        st_.spacecraft = (uint32_t)((v[0] & 0x3F) << 2 | v[1] >> 6);
        int vcid = v[1] & 0x3F;
        if (vcid == 63) { return; }   // fill
        int64_t count = (int64_t)v[2] << 16 | (int64_t)v[3] << 8 | v[4];
        VcState& s = vc_[vcid];
        if (s.lastCount >= 0 && count != ((s.lastCount + 1) & 0xFFFFFF)) { s.valid = false; }
        s.lastCount = count;
        int fhp = (v[8] & 7) << 8 | v[9];
        const uint8_t* data = v + 10;
        const int N = 882;
        auto drain = [&]() {
            while (s.buf.size() >= 6) {
                size_t len = ((size_t)s.buf[4] << 8 | s.buf[5]) + 7;
                if (s.buf.size() < len) { break; }
                handlePacket(std::vector<uint8_t>(s.buf.begin(), s.buf.begin() + len));
                s.buf.erase(s.buf.begin(), s.buf.begin() + len);
            }
        };
        if (fhp == 0x7FF) {
            // Only the middle of a packet in this frame
            if (s.valid) {
                s.buf.insert(s.buf.end(), data, data + N);
                drain();
            }
            return;
        }
        if (fhp >= N) {
            s.valid = false;
            return;
        }
        if (s.valid) {
            // Finish the packet carried over from the last frame
            s.buf.insert(s.buf.end(), data, data + fhp);
            drain();
        }
        s.buf.assign(data + fhp, data + N);
        s.valid = true;
        drain();
    }

    void Decoder::handlePacket(const std::vector<uint8_t>& p) {
        int apid = (p[0] & 7) << 8 | p[1];
        if (apid == 2047) { return; }   // idle
        st_.packets++;
        if (apid < FIRST_APID || apid > LAST_APID) { return; }
        if (p.size() < 21) {
            st_.packetsBad++;
            return;
        }
        int mcu = p[14], q = p[19];
        if (mcu % MCUS_PER_PACKET || mcu >= IMAGE_WIDTH / 8) {
            st_.packetsBad++;
            return;
        }
        Packet k;
        k.apid = apid;
        k.mcu = mcu;
        k.seq = (p[2] & 0x3F) << 8 | p[3];
        // Secondary header: day (2 bytes), milliseconds of the day (4), microseconds (2)
        uint32_t ms = (uint32_t)p[8] << 24 | (uint32_t)p[9] << 16 | (uint32_t)p[10] << 8 | p[11];
        uint32_t us = (uint32_t)p[12] << 8 | p[13];
        k.t = ms < 86400000u ? ms / 1000.0 + us / 1e6 : -1.0;
        k.got = decodeMcus(p.data() + 20, p.size() - 20, q, k.px);
        if (k.got < MCUS_PER_PACKET) { st_.packetsBad++; }
        if (k.got > 0) { pk_.push_back(k); }
    }

    // The layout only changes when packets arrive: keep the last one (the menu asks for it every frame)
    std::vector<int> Decoder::place(int& strips) {
        if (layoutN_ != pk_.size()) {
            layout_ = placeAll(layoutStrips_);
            layoutN_ = pk_.size();
        }
        strips = layoutStrips_;
        return layout_;
    }

    std::vector<int> Decoder::placeAll(int& strips) {
        std::vector<int> s(pk_.size(), 0);
        strips = 0;
        if (pk_.empty()) { return s; }
        // Strip period: the most common step between consecutive scan times of first-block packets
        std::vector<double> steps;
        std::map<int, double> lastT;
        for (const auto& k : pk_) {
            if (k.mcu != 0 || k.t < 0) { continue; }
            auto it = lastT.find(k.apid);
            if (it != lastT.end()) {
                double d = k.t - it->second;
                if (d < -43200) { d += 86400; }   // midnight
                if (d > 0.05 && d < 30) { steps.push_back(d); }
            }
            lastT[k.apid] = k.t;
        }
        double period = 0;
        if (steps.size() >= 2) {
            std::sort(steps.begin(), steps.end());
            period = steps[steps.size() / 2];   // median: single steps (gaps of several strips are the minority)
        }
        if (period > 0) {
            // Each timed packet moves on from the one before by the time between them, rounded to whole strips, so a
            // small error in the period does not build up over a pass. A jump of more than GAP_SEC either way (the
            // next pass, or a file decoded after live data) starts a new section 2 blank strips below the rest.
            // Going back a little (a recording that loops) lands on the same rows again.
            const double GAP_SEC = 300.0;
            double prevT = -1;
            int last = 0, minS = 0, maxSeen = 0;
            for (size_t i = 0; i < pk_.size(); i++) {
                double t = pk_[i].t;
                if (t >= 0) {
                    if (prevT >= 0) {
                        double d = t - prevT;
                        if (d < -43200) { d += 86400; }   // midnight
                        if (d > 43200) { d -= 86400; }
                        if (std::abs(d) > GAP_SEC) {
                            // Shift what came before so this section starts below all of it
                            last = maxSeen + 3;
                        }
                        else { last += (int)std::lround(d / period); }
                    }
                    prevT = t;
                }
                s[i] = last;
                minS = std::min(minS, last);
                maxSeen = std::max(maxSeen, last);
            }
            int maxS = 0;
            for (auto& v : s) {
                v -= minS;
                maxS = std::max(maxS, v);
            }
            // A corrupt time far from the rest would make the picture huge: fall back to counting
            if (maxS < 20 * (int)pk_.size() + 10) {
                strips = maxS + 1;
                return s;
            }
        }
        // Sequence counts: each channel's packets are numbered in turn, PER_STRIP of them a strip. A channel's first
        // packet takes its strip by counting (below); from there on its sequence count says how far it moved, which
        // still holds when whole frames were lost. A channel whose counts do not fit its block numbers is counted.
        const int PER_STRIP = IMAGE_WIDTH / 8 / MCUS_PER_PACKET;
        std::map<int, int> chStrip, chLast;      // counting state
        std::map<int, int> chBase, chN, chPrevSeq, chSeqOk;
        int g = -1;
        for (size_t i = 0; i < pk_.size(); i++) {
            const auto& k = pk_[i];
            int pos = k.mcu / MCUS_PER_PACKET;   // packet within its strip
            auto it = chLast.find(k.apid);
            if (it == chLast.end()) {
                // First packet of this channel: joins the leader's strip, or opens the next one if it cannot be in it
                g = std::max(g, 0);
                chStrip[k.apid] = g;
                chBase[k.apid] = g * PER_STRIP + pos;
                chN[k.apid] = 0;
                chPrevSeq[k.apid] = k.seq;
                chSeqOk[k.apid] = 1;
            }
            else {
                int d = (k.seq - chPrevSeq[k.apid]) & 0x3FFF;
                chPrevSeq[k.apid] = k.seq;
                chN[k.apid] += d;
                int expect = (chBase[k.apid] + chN[k.apid]) % PER_STRIP;
                // A fade of any length is fine (the count says how far it moved); a jump of more than about 5 minutes'
                // worth is another pass, which counting places right after this one
                if (d == 0 || d > 225 * PER_STRIP || expect != pos) { chSeqOk[k.apid] = 0; }
                if (k.mcu <= it->second) {
                    int cur = chStrip[k.apid];
                    if (cur >= g) { g = cur + 1; }
                    chStrip[k.apid] = g;
                }
            }
            chLast[k.apid] = k.mcu;
            s[i] = chStrip[k.apid];
        }
        // Channels whose sequence counts held up all the way: place from them
        bool any = false;
        for (size_t i = 0; i < pk_.size(); i++) { any = any || chSeqOk[pk_[i].apid]; }
        if (any) {
            std::map<int, int> n, prev;
            for (size_t i = 0; i < pk_.size(); i++) {
                const auto& k = pk_[i];
                if (!chSeqOk[k.apid]) { continue; }
                if (!prev.count(k.apid)) { n[k.apid] = 0; }
                else { n[k.apid] += (k.seq - prev[k.apid]) & 0x3FFF; }
                prev[k.apid] = k.seq;
                s[i] = (chBase[k.apid] + n[k.apid]) / PER_STRIP;
            }
        }
        strips = 0;
        for (int v : s) { strips = std::max(strips, v + 1); }
        return s;
    }

    std::vector<uint8_t> Decoder::render(int apid, const std::vector<int>& strip, int strips) {
        std::vector<uint8_t> px((size_t)strips * 8 * IMAGE_WIDTH, 0);
        for (size_t i = 0; i < pk_.size(); i++) {
            const auto& k = pk_[i];
            if (k.apid != apid) { continue; }
            uint8_t* row = &px[(size_t)strip[i] * 8 * IMAGE_WIDTH];
            for (int m = 0; m < k.got; m++) {
                int x0 = (k.mcu + m) * 8;
                if (x0 + 8 > IMAGE_WIDTH) { break; }
                for (int y = 0; y < 8; y++) { memcpy(row + (size_t)y * IMAGE_WIDTH + x0, &k.px[m][y * 8], 8); }
            }
        }
        return px;
    }

    Stats Decoder::stats() {
        std::lock_guard<std::mutex> lck(mtx_);
        return st_;
    }

    std::map<int, int> Decoder::channelLines() {
        std::lock_guard<std::mutex> lck(mtx_);
        if (linesN_ == pk_.size() && linesN_ > 0) { return lines_; }
        int strips;
        auto s = place(strips);
        std::map<int, std::vector<bool>> seen;
        for (size_t i = 0; i < pk_.size(); i++) {
            auto& v = seen[pk_[i].apid];
            v.resize(strips, false);
            v[s[i]] = true;
        }
        std::map<int, int> m;
        for (auto& [a, v] : seen) { m[a] = 8 * (int)std::count(v.begin(), v.end(), true); }
        lines_ = m;
        linesN_ = pk_.size();
        return m;
    }

    std::vector<uint8_t> Decoder::channel(int apid, int& lines) {
        std::lock_guard<std::mutex> lck(mtx_);
        bool any = false;
        for (const auto& k : pk_) { any = any || k.apid == apid; }
        lines = 0;
        if (!any) { return {}; }
        int strips;
        auto s = place(strips);
        lines = strips * 8;
        return render(apid, s, strips);
    }

    std::vector<uint8_t> Decoder::composite(int r, int g, int b, int& lines) {
        std::lock_guard<std::mutex> lck(mtx_);
        lines = 0;
        bool hr = false, hg = false, hb = false;
        for (const auto& k : pk_) {
            hr = hr || k.apid == r;
            hg = hg || k.apid == g;
            hb = hb || k.apid == b;
        }
        if (!hr || !hg || !hb) { return {}; }
        int strips;
        auto s = place(strips);
        auto R = render(r, s, strips), G = render(g, s, strips), B = render(b, s, strips);
        lines = strips * 8;
        std::vector<uint8_t> rgb((size_t)lines * IMAGE_WIDTH * 3);
        for (size_t i = 0; i < (size_t)lines * IMAGE_WIDTH; i++) {
            rgb[3 * i] = R[i];
            rgb[3 * i + 1] = G[i];
            rgb[3 * i + 2] = B[i];
        }
        return rgb;
    }

    std::vector<std::string> Decoder::saveAll(const std::string& prefix) {
        std::vector<std::string> files;
        for (int apid = FIRST_APID; apid <= LAST_APID; apid++) {
            int lines;
            auto px = channel(apid, lines);
            if (lines == 0) { continue; }
            std::string path = prefix + "_ch" + std::to_string(apid - FIRST_APID + 1) + ".png";
            if (writePng(path, px, IMAGE_WIDTH, lines, 1)) { files.push_back(path); }
        }
        int lines;
        auto rgb = composite(65, 65, 64, lines);
        if (lines > 0) {
            std::string path = prefix + "_rgb221.png";
            if (writePng(path, rgb, IMAGE_WIDTH, lines, 3)) { files.push_back(path); }
        }
        return files;
    }

}
