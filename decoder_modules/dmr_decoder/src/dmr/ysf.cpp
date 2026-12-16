#include "ysf.h"
#include "coding.h"
#include <bitset>

namespace ysf {
    // Golay(23,12), generator 0xC75, systematic: data in the top 12 bits; then an overall parity bit
    static uint32_t golay23(uint32_t d) {
        uint32_t r = d << 11;
        for (int i = 22; i >= 11; i--) {
            if (r & (1u << i)) { r ^= 0xC75u << (i - 11); }
        }
        return (d << 11) | r;
    }
    uint32_t golay24Encode(uint32_t d) {
        uint32_t c = golay23(d & 0xFFF);
        return (c << 1) | (std::bitset<32>(c).count() & 1);
    }
    int golay24Decode(uint32_t cw) {
        // Golay(23,12) is perfect: every syndrome belongs to exactly one pattern of up to 3 errors
        static std::vector<uint32_t> table;
        if (table.empty()) {
            table.assign(2048, 0);
            auto syn = [](uint32_t c) {
                for (int i = 22; i >= 11; i--) {
                    if (c & (1u << i)) { c ^= 0xC75u << (i - 11); }
                }
                return c;
            };
            for (int a = -1; a < 23; a++) {
                for (int b = a; b < 23; b++) {
                    for (int c = b; c < 23; c++) {
                        uint32_t e = 0;
                        if (a >= 0) { e |= 1u << a; }
                        if (b >= 0 && b != a) { e |= 1u << b; }
                        if (c >= 0 && c != b) { e |= 1u << c; }
                        uint32_t s = syn(e);
                        if (!table[s] && (e || s == 0)) { table[s] = e; }
                    }
                }
            }
        }
        uint32_t c23 = cw >> 1;
        uint32_t s = c23;
        for (int i = 22; i >= 11; i--) {
            if (s & (1u << i)) { s ^= 0xC75u << (i - 11); }
        }
        uint32_t e = table[s];
        c23 ^= e;
        int errs = (int)std::bitset<32>(e).count();
        // With 3 corrected, the overall parity must also agree (else 4 errors)
        if (errs == 3 && ((std::bitset<32>(c23).count() + (cw & 1)) & 1)) { return -1; }
        return (int)(c23 >> 11);
    }

    // Dibit j + 20k of the 100 holds coded pair 5j + k (MMDVMHost's table {0, 40, 80, 120, 160, 2, 42, ...})
    static int pairToDibit(int i) { return i / 5 + 20 * (i % 5); }

    std::vector<int> fichEncode(const uint8_t f4[4]) {
        uint8_t b[6] = { f4[0], f4[1], f4[2], f4[3], 0, 0 };
        uint16_t crc = dmr::crcCcitt(b, 4, 0x0000);
        b[4] = (uint8_t)(crc >> 8);
        b[5] = (uint8_t)crc;
        std::vector<int> bits;
        for (int g = 0; g < 4; g++) {
            uint32_t d = 0;
            for (int i = 0; i < 12; i++) {
                int k = 12 * g + i;
                d = d << 1 | ((b[k / 8] >> (7 - k % 8)) & 1);
            }
            uint32_t c = golay24Encode(d);
            for (int i = 23; i >= 0; i--) { bits.push_back((c >> i) & 1); }
        }
        for (int i = 0; i < 4; i++) { bits.push_back(0); }
        // K=5, g1 = 1 + D^3 + D^4, g2 = 1 + D + D^2 + D^4
        std::vector<int> out(100);
        int d1 = 0, d2 = 0, d3 = 0, d4 = 0;
        for (int i = 0; i < 100; i++) {
            int d = bits[i];
            int g1 = (d + d3 + d4) & 1, g2 = (d + d1 + d2 + d4) & 1;
            d4 = d3;
            d3 = d2;
            d2 = d1;
            d1 = d;
            out[pairToDibit(i)] = g1 << 1 | g2;
        }
        return out;
    }

    bool fichDecode(const int* dib, Fich& f) {
        // Viterbi, 16 states (d1..d4), hard decisions
        const int S = 16;
        std::vector<int> metric(S, 1 << 20), nm(S);
        metric[0] = 0;
        std::vector<std::vector<uint8_t>> from(100, std::vector<uint8_t>(S));
        for (int i = 0; i < 100; i++) {
            int r = dib[pairToDibit(i)];
            std::fill(nm.begin(), nm.end(), 1 << 20);
            for (int s = 0; s < S; s++) {
                if (metric[s] >= (1 << 20)) { continue; }
                int d1 = s & 1, d2 = (s >> 1) & 1, d3 = (s >> 2) & 1, d4 = (s >> 3) & 1;
                for (int d = 0; d < 2; d++) {
                    int g = ((d + d3 + d4) & 1) << 1 | ((d + d1 + d2 + d4) & 1);
                    int ns = ((s << 1) | d) & 15;
                    int m = metric[s] + ((g ^ r) & 1) + ((g ^ r) >> 1);
                    if (m < nm[ns]) {
                        nm[ns] = m;
                        from[i][ns] = (uint8_t)s;
                    }
                }
            }
            metric = nm;
        }
        // The tail ends in state 0
        std::vector<int> bits(100);
        int s = 0;
        for (int i = 99; i >= 0; i--) {
            bits[i] = s & 1;
            s = from[i][s];
        }
        uint8_t b[6] = {};
        for (int g = 0; g < 4; g++) {
            uint32_t c = 0;
            for (int i = 0; i < 24; i++) { c = c << 1 | (uint32_t)bits[24 * g + i]; }
            int d = golay24Decode(c);
            if (d < 0) { return false; }
            for (int i = 0; i < 12; i++) {
                int k = 12 * g + i;
                if ((d >> (11 - i)) & 1) { b[k / 8] |= (uint8_t)(0x80 >> (k % 8)); }
            }
        }
        uint16_t crc = dmr::crcCcitt(b, 4, 0x0000);
        if (b[4] != (uint8_t)(crc >> 8) || b[5] != (uint8_t)crc) { return false; }
        f.fi = b[0] >> 6;
        f.cs = (b[0] >> 4) & 3;
        f.cm = (b[0] >> 2) & 3;
        f.bn = b[0] & 3;
        f.bt = b[1] >> 6;
        f.fn = (b[1] >> 3) & 7;
        f.ft = b[1] & 7;
        f.dev = (b[2] >> 6) & 1;
        f.mr = (b[2] >> 3) & 7;
        f.voip = (b[2] >> 2) & 1;
        f.dt = b[2] & 3;
        f.sql = b[3] >> 7;
        f.sq = b[3] & 0x7F;
        return true;
    }

    void fichPack(const Fich& f, uint8_t o[4]) {
        o[0] = (uint8_t)(f.fi << 6 | f.cs << 4 | f.cm << 2 | f.bn);
        o[1] = (uint8_t)(f.bt << 6 | f.fn << 3 | f.ft);
        o[2] = (uint8_t)(f.dev << 6 | f.mr << 3 | f.voip << 2 | f.dt);
        o[3] = (uint8_t)(f.sql << 7 | f.sq);
    }

    const char* frameName(int fi) {
        static const char* n[] = { "Header", "Communication", "Terminator", "Test" };
        return n[fi & 3];
    }
    const char* dataTypeName(int dt) {
        static const char* n[] = { "V/D mode 1 (voice + data)", "Data full rate", "V/D mode 2 (voice + data)", "Voice full rate" };
        return n[dt & 3];
    }
    const char* callModeName(int cm) {
        static const char* n[] = { "group (CQ)", "radio ID", "reserved", "individual" };
        return n[cm & 3];
    }
}
