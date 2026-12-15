#include "nxdn.h"
#include <cstring>

namespace nxdn {
    void scramble(uint8_t* d, int n) {
        int lfsr = 0xE4;
        for (int i = 0; i < n; i++) {
            if (lfsr & 1) { d[i] ^= 2; }
            int fb = ((lfsr >> 4) ^ lfsr) & 1;
            lfsr = (lfsr >> 1) | (fb << 8);
        }
    }

    static int parity(unsigned v) {
        int p = 0;
        for (; v; v &= v - 1) { p ^= 1; }
        return p;
    }

    static const unsigned G1 = 0x19, G2 = 0x17;

    std::vector<uint8_t> convEncode(const std::vector<uint8_t>& bits) {
        std::vector<uint8_t> out;
        unsigned reg = 0;
        auto step = [&](int b) {
            reg = ((reg << 1) | (unsigned)b) & 0x1F;
            out.push_back((uint8_t)parity(reg & G1));
            out.push_back((uint8_t)parity(reg & G2));
        };
        for (uint8_t b : bits) { step(b & 1); }
        for (int i = 0; i < 4; i++) { step(0); }
        return out;
    }

    std::vector<uint8_t> viterbi(const std::vector<uint8_t>& coded, const std::vector<uint8_t>& erased, int infoBits) {
        const int steps = (int)coded.size() / 2, S = 16, INF = 1 << 28;
        std::vector<int> metric(S, INF), next(S);
        metric[0] = 0;
        std::vector<std::vector<uint8_t>> from(steps, std::vector<uint8_t>(S));
        for (int t = 0; t < steps; t++) {
            std::fill(next.begin(), next.end(), INF);
            for (int s = 0; s < S; s++) {
                if (metric[s] >= INF) { continue; }
                for (int b = 0; b < 2; b++) {
                    unsigned reg = ((unsigned)s << 1) | (unsigned)b;
                    int o1 = parity(reg & G1), o2 = parity(reg & G2);
                    int cost = 0;
                    if (!erased[2 * t] && o1 != coded[2 * t]) { cost++; }
                    if (!erased[2 * t + 1] && o2 != coded[2 * t + 1]) { cost++; }
                    int ns = reg & 0xF;
                    if (metric[s] + cost < next[ns]) {
                        next[ns] = metric[s] + cost;
                        from[t][ns] = (uint8_t)s;
                    }
                }
            }
            metric = next;
        }
        // The tail bits return the encoder to state 0
        std::vector<uint8_t> bits(steps);
        int s = 0;
        for (int t = steps - 1; t >= 0; t--) {
            bits[t] = (uint8_t)(s & 1);
            s = from[t][s];
        }
        bits.resize(infoBits);
        return bits;
    }

    // Shift registers as described for the NXDN CRCs: init all ones, s[0] is the MSB of the result
    int crc6(const uint8_t* buf, int n) {
        int s[6] = { 1, 1, 1, 1, 1, 1 };
        for (int i = 0; i < n; i++) {
            int a = buf[i] ^ s[0];
            s[0] = a ^ s[1];
            s[1] = s[2];
            s[2] = s[3];
            s[3] = a ^ s[4];
            s[4] = a ^ s[5];
            s[5] = a;
        }
        int v = 0;
        for (int i = 0; i < 6; i++) { v = (v << 1) | s[i]; }
        return v;
    }

    int crc12(const uint8_t* buf, int n) {
        int s[12];
        for (int i = 0; i < 12; i++) { s[i] = 1; }
        for (int i = 0; i < n; i++) {
            int a = buf[i] ^ s[0];
            s[0] = a ^ s[1];
            for (int k = 1; k < 8; k++) { s[k] = s[k + 1]; }
            s[8] = a ^ s[9];
            s[9] = a ^ s[10];
            s[10] = a ^ s[11];
            s[11] = a;
        }
        int v = 0;
        for (int i = 0; i < 12; i++) { v = (v << 1) | s[i]; }
        return v;
    }

    uint32_t bitsValue(const uint8_t* b, int at, int n) {
        uint32_t v = 0;
        for (int k = 0; k < n; k++) { v = (v << 1) | (b[at + k] & 1); }
        return v;
    }

    void putBits(uint8_t* b, int at, int n, uint32_t v) {
        for (int k = 0; k < n; k++) { b[at + k] = (uint8_t)((v >> (n - 1 - k)) & 1); }
    }

    // Block interleavers: deinterleaved[perm(i)] = channel[i], perm(rows*k + j) = cols*k... see below
    static int perm(int i, int rows, int cols) {   // PERM_cols_rows[rows*j + k] = cols*k + j
        int j = i / rows, k = i % rows;
        return cols * k + j;
    }

    static bool decodeBlock(const uint8_t* ch, int n, int rows, int cols, const int* punct, int pLen, int coded, int info, uint8_t* out) {
        std::vector<uint8_t> d(n);
        for (int i = 0; i < n; i++) { d[perm(i, rows, cols)] = ch[i]; }
        std::vector<uint8_t> c(coded, 0), e(coded, 1);
        int k = 0;
        for (int u = 0; u < coded && k < n; u++) {
            if (punct[u % pLen]) {
                c[u] = d[k++];
                e[u] = 0;
            }
        }
        auto bits = viterbi(c, e, info);
        memcpy(out, bits.data(), info);
        return true;
    }

    static void encodeBlock(const uint8_t* in, int info, int rows, int cols, const int* punct, int pLen, int n, uint8_t* ch) {
        std::vector<uint8_t> b(in, in + info);
        auto c = convEncode(b);
        std::vector<uint8_t> d;
        for (size_t u = 0; u < c.size(); u++) {
            if (punct[u % pLen]) { d.push_back(c[u]); }
        }
        for (int i = 0; i < n; i++) { ch[i] = d[perm(i, rows, cols)]; }
    }

    static const int SACCH_P[12] = { 1, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1, 0 };
    static const int FACCH1_P[4] = { 1, 0, 1, 1 };

    bool sacchDecode(const uint8_t* ch60, uint8_t* out26) {
        uint8_t b[32];
        decodeBlock(ch60, 60, 5, 12, SACCH_P, 12, 72, 32, b);
        if (crc6(b, 26) != (int)bitsValue(b, 26, 6)) { return false; }
        memcpy(out26, b, 26);
        return true;
    }

    void sacchEncode(const uint8_t* in26, uint8_t* ch60) {
        uint8_t b[32];
        memcpy(b, in26, 26);
        putBits(b, 26, 6, (uint32_t)crc6(b, 26));
        encodeBlock(b, 32, 5, 12, SACCH_P, 12, 60, ch60);
    }

    bool facch1Decode(const uint8_t* ch144, uint8_t* out80) {
        uint8_t b[92];
        decodeBlock(ch144, 144, 9, 16, FACCH1_P, 4, 192, 92, b);
        if (crc12(b, 80) != (int)bitsValue(b, 80, 12)) { return false; }
        memcpy(out80, b, 80);
        return true;
    }

    void facch1Encode(const uint8_t* in80, uint8_t* ch144) {
        uint8_t b[92];
        memcpy(b, in80, 80);
        putBits(b, 80, 12, (uint32_t)crc12(b, 80));
        encodeBlock(b, 92, 9, 16, FACCH1_P, 4, 144, ch144);
    }

    Message parseMessage(const uint8_t* m, int n) {
        Message r;
        if (n < 8) { return r; }
        r.type = (int)bitsValue(m, 2, 6);
        if ((r.type == 0x01 || r.type == 0x04 || r.type == 0x05) && n >= 64) {
            r.emergency = (bitsValue(m, 8, 8) & 0x80) != 0;
            r.callType = (int)bitsValue(m, 16, 3);
            r.group = r.callType != 4;
            r.src = bitsValue(m, 24, 16);
            r.dst = bitsValue(m, 40, 16);
            r.cipher = (int)bitsValue(m, 56, 2);
            r.keyId = (int)bitsValue(m, 58, 6);
        }
        else if ((r.type == 0x07 || r.type == 0x08) && n >= 56) {
            r.callType = (int)bitsValue(m, 16, 3);
            r.group = r.callType != 4;
            r.src = bitsValue(m, 24, 16);
            r.dst = bitsValue(m, 40, 16);
        }
        return r;
    }

    const char* messageName(int t) {
        switch (t) {
        case 0x01: return "Voice call";
        case 0x03: return "Voice call (IV)";
        case 0x04: return "Voice call assignment";
        case 0x05: return "Voice call assignment";
        case 0x07: return "Release (extended)";
        case 0x08: return "Release";
        case 0x10: return "Idle";
        case 0x11: return "Disconnect";
        default: return "Message";
        }
    }
}
