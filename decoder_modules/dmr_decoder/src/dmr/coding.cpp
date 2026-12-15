#include "coding.h"
#include <cstring>

namespace dmr {
    // ---- Golay(20,8): shortened Golay(23,12) with g(x) = 0xC75, plus an overall parity bit ----
    uint32_t golay2087Encode(uint8_t data) {
        uint32_t r = (uint32_t)data << 11;
        for (int b = 18; b >= 11; b--) {
            if (r & (1u << b)) { r ^= 0xC75u << (b - 11); }
        }
        uint32_t rem = r & 0x7FF;
        int w = 0;
        for (uint32_t v = ((uint32_t)data << 11) | rem; v; v &= v - 1) { w++; }
        return ((uint32_t)data << 12) | (rem << 1) | (uint32_t)(w & 1);
    }

    int golay2087Decode(uint32_t cw) {
        int best = -1, bestD = 99;
        for (int d = 0; d < 256; d++) {
            uint32_t x = golay2087Encode((uint8_t)d) ^ cw;
            int dist = 0;
            for (; x; x &= x - 1) { dist++; }
            if (dist < bestD) {
                bestD = dist;
                best = d;
            }
        }
        return bestD <= 3 ? best : -1;
    }

    // ---- BPTC(196,96) ----
    // Hamming(15,11,3) and (13,9,3) parity equations (data bit masks for each parity bit)
    static const uint16_t H15[4] = {
        (1 << 0) | (1 << 1) | (1 << 2) | (1 << 3) | (1 << 5) | (1 << 7) | (1 << 8),
        (1 << 1) | (1 << 2) | (1 << 3) | (1 << 4) | (1 << 6) | (1 << 8) | (1 << 9),
        (1 << 2) | (1 << 3) | (1 << 4) | (1 << 5) | (1 << 7) | (1 << 9) | (1 << 10),
        (1 << 0) | (1 << 1) | (1 << 2) | (1 << 4) | (1 << 6) | (1 << 7) | (1 << 10),
    };
    static const uint16_t H13[4] = {
        (1 << 0) | (1 << 1) | (1 << 3) | (1 << 5) | (1 << 6),
        (1 << 0) | (1 << 1) | (1 << 2) | (1 << 4) | (1 << 6) | (1 << 7),
        (1 << 0) | (1 << 1) | (1 << 2) | (1 << 3) | (1 << 5) | (1 << 7) | (1 << 8),
        (1 << 0) | (1 << 2) | (1 << 4) | (1 << 5) | (1 << 8),
    };

    static int parity(uint32_t v) {
        int p = 0;
        for (; v; v &= v - 1) { p ^= 1; }
        return p;
    }

    // Correct one error in a codeword of nData data bits + 4 parity bits (bits[0..nData-1] data, then parity)
    static bool hammingFix(uint8_t* bits, int nData, const uint16_t* eq) {
        uint32_t d = 0;
        for (int i = 0; i < nData; i++) { d |= (uint32_t)bits[i] << i; }
        int syn = 0;
        for (int p = 0; p < 4; p++) { syn |= (parity(d & eq[p]) ^ bits[nData + p]) << p; }
        if (!syn) { return false; }
        for (int i = 0; i < nData; i++) {
            int s = 0;
            for (int p = 0; p < 4; p++) { s |= ((eq[p] >> i) & 1) << p; }
            if (s == syn) {
                bits[i] ^= 1;
                return true;
            }
        }
        for (int p = 0; p < 4; p++) {
            if (syn == (1 << p)) {
                bits[nData + p] ^= 1;
                return true;
            }
        }
        return false;   // more than one error
    }

    static int infoPos(int k) {   // matrix position of info bit k
        int j = k + 3;
        return 15 * (j / 11) + 1 + (j % 11);
    }

    std::vector<uint8_t> bptc196Decode(const uint8_t* rx, int* corrected, bool* clean) {
        uint8_t m[196];
        for (int p = 0; p < 196; p++) { m[p] = rx[(181 * p) % 196] & 1; }
        int fixes = 0;
        uint8_t buf[15];
        // Columns (13,9) and rows (15,11), repeated: a fix in one direction can make the other correctable
        for (int pass = 0; pass < 3; pass++) {
            int before = fixes;
            for (int c = 0; c < 15; c++) {
                for (int r = 0; r < 13; r++) { buf[r] = m[1 + 15 * r + c]; }
                if (hammingFix(buf, 9, H13)) {
                    fixes++;
                    for (int r = 0; r < 13; r++) { m[1 + 15 * r + c] = buf[r]; }
                }
            }
            for (int r = 0; r < 9; r++) {
                if (hammingFix(&m[1 + 15 * r], 11, H15)) { fixes++; }
            }
            if (fixes == before) { break; }
        }
        if (corrected) { *corrected = fixes; }
        if (clean) {
            // Every row and column must now satisfy its parity checks
            bool ok = true;
            for (int c = 0; c < 15 && ok; c++) {
                uint32_t d = 0;
                for (int r = 0; r < 9; r++) { d |= (uint32_t)m[1 + 15 * r + c] << r; }
                for (int p = 0; p < 4; p++) { ok &= parity(d & H13[p]) == m[1 + 15 * (9 + p) + c]; }
            }
            for (int r = 0; r < 9 && ok; r++) {
                uint32_t d = 0;
                for (int i = 0; i < 11; i++) { d |= (uint32_t)m[1 + 15 * r + i] << i; }
                for (int p = 0; p < 4; p++) { ok &= parity(d & H15[p]) == m[1 + 15 * r + 11 + p]; }
            }
            *clean = ok;
        }
        std::vector<uint8_t> info(96);
        for (int k = 0; k < 96; k++) { info[k] = m[infoPos(k)]; }
        return info;
    }

    std::vector<uint8_t> bptc196Encode(const std::vector<uint8_t>& info) {
        uint8_t m[196] = {};
        for (int k = 0; k < 96; k++) { m[infoPos(k)] = info[k] & 1; }
        for (int r = 0; r < 9; r++) {
            uint32_t d = 0;
            for (int i = 0; i < 11; i++) { d |= (uint32_t)m[1 + 15 * r + i] << i; }
            for (int p = 0; p < 4; p++) { m[1 + 15 * r + 11 + p] = (uint8_t)parity(d & H15[p]); }
        }
        for (int c = 0; c < 15; c++) {
            uint32_t d = 0;
            for (int r = 0; r < 9; r++) { d |= (uint32_t)m[1 + 15 * r + c] << r; }
            for (int p = 0; p < 4; p++) { m[1 + 15 * (9 + p) + c] = (uint8_t)parity(d & H13[p]); }
        }
        std::vector<uint8_t> tx(196);
        for (int p = 0; p < 196; p++) { tx[(181 * p) % 196] = m[p]; }
        return tx;
    }

    // ---- RS(12,9) ----
    namespace {
        struct GF {
            uint8_t exp[512], log[256];
            GF() {
                int x = 1;
                for (int i = 0; i < 255; i++) {
                    exp[i] = (uint8_t)x;
                    log[x] = (uint8_t)i;
                    x <<= 1;
                    if (x & 0x100) { x ^= 0x11D; }
                }
                for (int i = 255; i < 512; i++) { exp[i] = exp[i - 255]; }
            }
            uint8_t mul(uint8_t a, uint8_t b) const { return (a && b) ? exp[log[a] + log[b]] : 0; }
        };
        const GF gf;
    }

    void rs129Parity(const uint8_t* data, uint8_t* out) {
        static const uint8_t POLY[3] = { 64, 56, 14 };
        uint8_t par[3] = { 0, 0, 0 };
        for (int i = 0; i < 9; i++) {
            uint8_t fb = data[i] ^ par[2];
            par[2] = par[1] ^ gf.mul(fb, POLY[2]);
            par[1] = par[0] ^ gf.mul(fb, POLY[1]);
            par[0] = gf.mul(fb, POLY[0]);
        }
        out[0] = par[2];
        out[1] = par[1];
        out[2] = par[0];
    }

    uint16_t crcCcitt(const uint8_t* d, int len, uint16_t init) {
        uint16_t crc = init;
        for (int i = 0; i < len; i++) {
            crc ^= (uint16_t)(d[i] << 8);
            for (int b = 0; b < 8; b++) { crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1); }
        }
        return (uint16_t)~crc;
    }

    std::vector<uint8_t> bitsToBytes(const std::vector<uint8_t>& bits) {
        std::vector<uint8_t> out(bits.size() / 8, 0);
        for (size_t i = 0; i < out.size() * 8; i++) {
            if (bits[i]) { out[i >> 3] |= (uint8_t)(0x80 >> (i & 7)); }
        }
        return out;
    }

    std::vector<uint8_t> bytesToBits(const uint8_t* bytes, int n) {
        std::vector<uint8_t> bits(n * 8);
        for (int i = 0; i < n * 8; i++) { bits[i] = (bytes[i >> 3] >> (7 - (i & 7))) & 1; }
        return bits;
    }

    // ---- Embedded LC: 8 x 16 matrix sent column by column ----
    static int embCell(int r, int c) { return r + 8 * c; }

    bool embeddedLcDecode(const std::vector<uint8_t>& b, uint8_t* lc9) {
        if (b.size() < 128) { return false; }
        std::vector<uint8_t> bits;
        int cs = 0;
        for (int r = 0; r < 7; r++) {
            int cols = (r < 2) ? 11 : 10;
            for (int c = 0; c < cols; c++) { bits.push_back(b[embCell(r, c)]); }
            if (r >= 2) { cs = (cs << 1) | b[embCell(r, 10)]; }
        }
        auto bytes = bitsToBytes(bits);
        int sum = 0;
        for (int i = 0; i < 9; i++) { sum += bytes[i]; }
        if ((sum % 31) != cs) { return false; }
        memcpy(lc9, bytes.data(), 9);
        return true;
    }

    std::vector<uint8_t> embeddedLcEncode(const uint8_t* lc9) {
        std::vector<uint8_t> b(128, 0);
        auto bits = bytesToBits(lc9, 9);
        int sum = 0;
        for (int i = 0; i < 9; i++) { sum += lc9[i]; }
        int cs = sum % 31;
        size_t k = 0;
        for (int r = 0; r < 7; r++) {
            int cols = (r < 2) ? 11 : 10;
            for (int c = 0; c < cols; c++) { b[embCell(r, c)] = bits[k++]; }
            if (r >= 2) { b[embCell(r, 10)] = (uint8_t)((cs >> (6 - r)) & 1); }
        }
        return b;
    }
}
