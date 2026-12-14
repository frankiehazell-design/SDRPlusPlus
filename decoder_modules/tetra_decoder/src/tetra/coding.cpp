#include "coding.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace tetra {
    const BlockParams BLK_SB1 = { 60, 120, 11 };
    const BlockParams BLK_HALF = { 124, 216, 101 };
    const BlockParams BLK_FULL = { 268, 432, 103 };

    // ---- Scrambling (clause 8.2.5) ----

    uint32_t scramblingCode(uint16_t mcc, uint16_t mnc, uint8_t colourCode) {
        uint32_t v = (uint32_t)(colourCode & 0x3f) | ((uint32_t)(mnc & 0x3fff) << 6) | ((uint32_t)(mcc & 0x3ff) << 20);
        return (v << 2) | 3;
    }

    void scramblingSequence(uint32_t lfsr, uint8_t* out, int len) {
        // Feedback taps 32 26 23 22 16 12 11 10 8 7 5 4 2 1
        static const int taps[] = { 32, 26, 23, 22, 16, 12, 11, 10, 8, 7, 5, 4, 2, 1 };
        for (int i = 0; i < len; i++) {
            uint32_t bit = 0;
            for (int t : taps) { bit ^= (lfsr >> (32 - t)) & 1; }
            lfsr = (lfsr >> 1) | (bit << 31);
            out[i] = (uint8_t)bit;
        }
    }

    // ---- CRC (clause 8.2.3.3): CRC-CCITT, preset to ones, complemented FCS ----

    uint16_t crc16(const uint8_t* bits, int len) {
        uint16_t crc = 0xffff;
        for (int i = 0; i < len; i++) {
            crc ^= (uint16_t)(bits[i] & 1) << 15;
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
        }
        return crc;
    }

    bool crcOk(const uint8_t* bits, int len) { return crc16(bits, len) == 0x1d0f; }

    void appendFcs(std::vector<uint8_t>& bits) {
        uint16_t fcs = (uint16_t)~crc16(bits.data(), (int)bits.size());
        for (int i = 15; i >= 0; i--) { bits.push_back((fcs >> i) & 1); }
    }

    uint32_t bitsToUint(const uint8_t* bits, int len) {
        uint32_t v = 0;
        for (int i = 0; i < len; i++) { v = (v << 1) | (bits[i] & 1); }
        return v;
    }

    void uintToBits(uint32_t v, int len, std::vector<uint8_t>& out) {
        for (int i = len - 1; i >= 0; i--) { out.push_back((v >> i) & 1); }
    }

    // ---- Convolutional code (clause 8.2.3.1) ----
    // Mother code rate 1/4, constraint length 5:
    // G1 = 1+D+D4, G2 = 1+D2+D3+D4, G3 = 1+D+D2+D4, G4 = 1+D+D3+D4
    // State bit k = input delayed by k+1.

    static inline void convOutputs(int state, int bit, uint8_t out[4]) {
        int d0 = state & 1, d1 = (state >> 1) & 1, d2 = (state >> 2) & 1, d3 = (state >> 3) & 1;
        out[0] = (uint8_t)(bit ^ d0 ^ d3);
        out[1] = (uint8_t)(bit ^ d1 ^ d2 ^ d3);
        out[2] = (uint8_t)(bit ^ d0 ^ d1 ^ d3);
        out[3] = (uint8_t)(bit ^ d0 ^ d2 ^ d3);
    }

    static inline int nextState(int state, int bit) { return ((state << 1) | bit) & 15; }

    // Rate 2/3 puncturing (clause 8.2.3.1.3): from every 8 mother bits keep 1, 2 and 5.
    // Returns the 0-based mother-code index of punctured bit j (0-based).
    static inline int punctIndex(int j) {
        static const int P[4] = { 0, 1, 2, 5 };
        int i = j + 1;
        int blk = (i - 1) / 3;
        return 8 * blk + P[i - 3 * blk] - 1;
    }

    // Block interleaver (clause 8.2.4.1): type-3 bit i (1-based) goes to position 1 + (a*i mod K)
    static inline int interleavePos(int i0, int K, int a) { return (int)(((int64_t)a * (i0 + 1)) % K); }

    std::vector<uint8_t> encodeBlock(const std::vector<uint8_t>& type1, const BlockParams& p, uint32_t scramb) {
        // type-2: information + FCS + 4 tail bits
        std::vector<uint8_t> t2 = type1;
        t2.resize(p.type1);
        appendFcs(t2);
        for (int i = 0; i < 4; i++) { t2.push_back(0); }

        std::vector<uint8_t> mother(t2.size() * 4);
        int state = 0;
        for (size_t n = 0; n < t2.size(); n++) {
            convOutputs(state, t2[n], &mother[n * 4]);
            state = nextState(state, t2[n]);
        }

        std::vector<uint8_t> t3(p.K), t5(p.K);
        for (int j = 0; j < p.K; j++) { t3[j] = mother[punctIndex(j)]; }
        for (int i = 0; i < p.K; i++) { t5[interleavePos(i, p.K, p.a)] = t3[i]; }

        std::vector<uint8_t> seq(p.K);
        scramblingSequence(scramb, seq.data(), p.K);
        for (int i = 0; i < p.K; i++) { t5[i] ^= seq[i]; }
        return t5;
    }

    // Soft-decision Viterbi over the depunctured mother code. Tail bits force the end state to 0.
    static void viterbi(const std::vector<float>& mother, int nBits, std::vector<uint8_t>& out) {
        const float NEG = -1e30f;
        float metric[16], next[16];
        std::vector<uint8_t> from((size_t)nBits * 16);
        for (int s = 0; s < 16; s++) { metric[s] = NEG; }
        metric[0] = 0.0f;

        // Expected output signs per (state, bit), built once (thread-safe static init)
        struct SignTable { float v[16][2][4]; };
        static const SignTable table = [] {
            SignTable t;
            for (int s = 0; s < 16; s++) {
                for (int b = 0; b < 2; b++) {
                    uint8_t o[4];
                    convOutputs(s, b, o);
                    for (int k = 0; k < 4; k++) { t.v[s][b][k] = o[k] ? -1.0f : 1.0f; }
                }
            }
            return t;
        }();
        const auto& sign = table.v;

        for (int n = 0; n < nBits; n++) {
            const float* m = &mother[(size_t)n * 4];
            for (int s = 0; s < 16; s++) { next[s] = NEG; }
            for (int s = 0; s < 16; s++) {
                if (metric[s] == NEG) { continue; }
                for (int b = 0; b < 2; b++) {
                    const float* sg = sign[s][b];
                    float bm = m[0] * sg[0] + m[1] * sg[1] + m[2] * sg[2] + m[3] * sg[3];
                    int ns = nextState(s, b);
                    float v = metric[s] + bm;
                    if (v > next[ns]) {
                        next[ns] = v;
                        from[(size_t)n * 16 + ns] = (uint8_t)s;
                    }
                }
            }
            memcpy(metric, next, sizeof(metric));
        }

        out.assign(nBits, 0);
        int s = 0;
        for (int n = nBits - 1; n >= 0; n--) {
            out[n] = (uint8_t)(s & 1);
            s = from[(size_t)n * 16 + s];
        }
    }

    bool decodeBlock(const float* soft, const BlockParams& p, uint32_t scramb, std::vector<uint8_t>& type1) {
        std::vector<uint8_t> seq(p.K);
        scramblingSequence(scramb, seq.data(), p.K);

        // Descramble and de-interleave in one pass
        std::vector<float> t3(p.K);
        for (int i = 0; i < p.K; i++) {
            int pos = interleavePos(i, p.K, p.a);
            t3[i] = seq[pos] ? -soft[pos] : soft[pos];
        }

        int nType2 = p.type1 + 16 + 4;
        std::vector<float> mother((size_t)nType2 * 4, 0.0f);
        for (int j = 0; j < p.K; j++) { mother[punctIndex(j)] = t3[j]; }

        std::vector<uint8_t> t2;
        viterbi(mother, nType2, t2);

        bool ok = crcOk(t2.data(), p.type1 + 16);
        type1.assign(t2.begin(), t2.begin() + p.type1);
        return ok;
    }

    // ---- AACH: shortened (30,14) Reed-Muller code (clause 8.2.3.2) ----

    static const uint8_t RM_GEN[14][16] = {
        { 1, 0, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 0, 0, 0, 0 },
        { 0, 0, 1, 0, 1, 1, 0, 1, 1, 1, 1, 0, 0, 0, 0, 0 },
        { 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0 },
        { 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 0, 0 },
        { 1, 0, 0, 1, 1, 0, 0, 0, 0, 0, 1, 1, 1, 0, 1, 0 },
        { 0, 1, 0, 1, 0, 1, 0, 0, 0, 0, 1, 1, 0, 1, 1, 0 },
        { 0, 0, 1, 0, 1, 1, 0, 0, 0, 0, 1, 0, 1, 1, 1, 0 },
        { 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1 },
        { 1, 0, 0, 0, 0, 0, 1, 1, 0, 0, 1, 1, 1, 0, 0, 1 },
        { 0, 1, 0, 0, 0, 0, 1, 0, 1, 0, 1, 1, 0, 1, 0, 1 },
        { 0, 0, 1, 0, 0, 0, 0, 1, 1, 0, 1, 0, 1, 1, 0, 1 },
        { 0, 0, 0, 1, 0, 0, 1, 0, 0, 1, 1, 1, 0, 0, 1, 1 },
        { 0, 0, 0, 0, 1, 0, 0, 1, 0, 1, 1, 0, 1, 0, 1, 1 },
        { 0, 0, 0, 0, 0, 1, 0, 0, 1, 1, 1, 0, 0, 1, 1, 1 }
    };

    // Codeword as a 30-bit integer, first transmitted bit in bit 29
    static uint32_t rmCodeword(uint16_t info) {
        uint32_t cw = (uint32_t)(info & 0x3fff) << 16;
        for (int i = 0; i < 14; i++) {
            if (!((info >> (13 - i)) & 1)) { continue; }
            for (int j = 0; j < 16; j++) { cw ^= (uint32_t)RM_GEN[i][j] << (15 - j); }
        }
        return cw;
    }

    static int popcount32(uint32_t v) {
        int c = 0;
        while (v) { v &= v - 1; c++; }
        return c;
    }

    std::vector<uint8_t> encodeAach(uint16_t info14, uint32_t scramb) {
        uint32_t cw = rmCodeword(info14);
        uint8_t seq[30];
        scramblingSequence(scramb, seq, 30);
        std::vector<uint8_t> out(30);
        for (int i = 0; i < 30; i++) { out[i] = (uint8_t)(((cw >> (29 - i)) & 1) ^ seq[i]); }
        return out;
    }

    bool decodeAach(const float* soft30, uint32_t scramb, uint16_t& info14) {
        // Thread-safe one-time table of all 16384 codewords
        static const std::vector<uint32_t> book = [] {
            std::vector<uint32_t> b(1 << 14);
            for (int i = 0; i < (1 << 14); i++) { b[i] = rmCodeword((uint16_t)i); }
            return b;
        }();
        uint8_t seq[30];
        scramblingSequence(scramb, seq, 30);
        uint32_t rx = 0;
        for (int i = 0; i < 30; i++) {
            int b = (soft30[i] < 0.0f) ? 1 : 0;
            rx |= (uint32_t)(b ^ seq[i]) << (29 - i);
        }
        // Minimum distance is 8: accept up to 3 errors
        int best = 99, bestI = 0;
        for (int i = 0; i < (1 << 14); i++) {
            int d = popcount32(book[i] ^ rx);
            if (d < best) {
                best = d;
                bestI = i;
                if (d == 0) { break; }
            }
        }
        info14 = (uint16_t)bestI;
        return best <= 3;
    }
}
