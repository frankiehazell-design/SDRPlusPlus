#include "dstar.h"
#include <array>
#include <bitset>

namespace util {
    namespace dstar {
        uint16_t crc(const uint8_t* b, int n) {
            uint16_t c = 0xFFFF;   // CRC-CCITT, reflected, sent low byte first
            for (int i = 0; i < n; i++) {
                c ^= b[i];
                for (int k = 0; k < 8; k++) { c = (c & 1) ? (uint16_t)((c >> 1) ^ 0x8408) : (uint16_t)(c >> 1); }
            }
            return (uint16_t)~c;
        }

        static void putField(std::vector<uint8_t>& b, const std::string& s, size_t n) {
            for (size_t i = 0; i < n; i++) { b.push_back((uint8_t)(i < s.size() ? s[i] : ' ')); }
        }

        std::vector<uint8_t> headerBytes(const Header& h) {
            std::vector<uint8_t> b(h.flags, h.flags + 3);
            putField(b, h.rpt2, 8);
            putField(b, h.rpt1, 8);
            putField(b, h.ur, 8);
            putField(b, h.my, 8);
            putField(b, h.suffix, 4);
            uint16_t c = crc(b.data(), 39);
            b.push_back((uint8_t)c);
            b.push_back((uint8_t)(c >> 8));
            return b;
        }

        // Interleaving: received bit i goes to position n, n stepping by 24 and wrapping (as in MMDVM)
        static const std::vector<int>& interleave() {
            static std::vector<int> t;
            if (t.empty()) {
                t.resize(660);
                int n = 0;
                for (int i = 0; i < 660; i++) {
                    t[i] = n;
                    n += 24;
                    if (n >= 672) { n -= 671; }
                    else if (n >= 660) { n -= 647; }
                }
            }
            return t;
        }
        static uint8_t scrambleBit(int i) {
            static std::vector<uint8_t> s;
            if (s.empty()) {
                int r = 0x7F;
                for (int k = 0; k < 660; k++) {
                    int b = ((r >> 6) ^ (r >> 3)) & 1;
                    r = ((r << 1) | b) & 0x7F;
                    s.push_back((uint8_t)b);
                }
            }
            return s[i];
        }

        std::vector<uint8_t> encodeHeader(const Header& h) {
            auto b = headerBytes(h);
            std::vector<int> in;
            for (uint8_t v : b) {
                for (int i = 0; i < 8; i++) { in.push_back((v >> i) & 1); }   // LSB first
            }
            in.push_back(0);
            in.push_back(0);
            std::vector<uint8_t> code;
            int d1 = 0, d2 = 0;
            for (int d : in) {
                code.push_back((uint8_t)((d + d1 + d2) & 1));   // 1 + D + D^2
                code.push_back((uint8_t)((d + d2) & 1));        // 1 + D^2
                d2 = d1;
                d1 = d;
            }
            const auto& t = interleave();
            std::vector<uint8_t> out(660);
            for (int i = 0; i < 660; i++) { out[i] = code[t[i]] ^ scrambleBit(i); }
            return out;
        }

        bool decodeHeader(const uint8_t* rx, Header& h) {
            const auto& t = interleave();
            std::vector<uint8_t> code(660);
            for (int i = 0; i < 660; i++) { code[t[i]] = rx[i] ^ scrambleBit(i); }
            // Viterbi, 4 states (d1, d2)
            std::vector<int> metric = { 0, 1 << 20, 1 << 20, 1 << 20 };
            std::vector<std::array<uint8_t, 4>> from(330);
            for (int i = 0; i < 330; i++) {
                std::vector<int> nm(4, 1 << 21);
                for (int s = 0; s < 4; s++) {
                    int d1 = s & 1, d2 = s >> 1;
                    for (int d = 0; d < 2; d++) {
                        int g1 = (d + d1 + d2) & 1, g2 = (d + d2) & 1;
                        int ns = (d1 << 1) | d;
                        int m = metric[s] + (g1 != code[2 * i]) + (g2 != code[2 * i + 1]);
                        if (m < nm[ns]) {
                            nm[ns] = m;
                            from[i][ns] = (uint8_t)s;
                        }
                    }
                }
                metric = nm;
            }
            std::vector<int> bits(330);
            int s = 0;
            for (int i = 329; i >= 0; i--) {
                bits[i] = s & 1;
                s = from[i][s];
            }
            uint8_t b[41] = {};
            for (int i = 0; i < 328; i++) {
                if (bits[i]) { b[i / 8] |= (uint8_t)(1 << (i % 8)); }
            }
            uint16_t c = crc(b, 39);
            if (b[39] != (uint8_t)c || b[40] != (uint8_t)(c >> 8)) { return false; }
            auto field = [&](int at, int n) {
                std::string v;
                for (int i = 0; i < n; i++) {
                    char ch = (char)b[at + i];
                    v += (ch >= 32 && ch < 127) ? ch : '?';
                }
                while (!v.empty() && v.back() == ' ') { v.pop_back(); }
                return v;
            };
            for (int i = 0; i < 3; i++) { h.flags[i] = b[i]; }
            h.rpt2 = field(3, 8);
            h.rpt1 = field(11, 8);
            h.ur = field(19, 8);
            h.my = field(27, 8);
            h.suffix = field(35, 4);
            return true;
        }
    }

    using namespace dstar;

    // Last 16 bits of bit sync (1010...) and the 15-bit frame sync
    static const uint32_t SYNC = 0xAAAAu << 15 | 0x7650u;   // 1010101010101010 111011001010000
    static const uint32_t MASK = (1u << 31) - 1;

    DstarMode::DstarMode() : slicer(48000.0, 4800.0, 3000.0) { reset(); }

    void DstarMode::reset() {
        slicer.reset();
        sh = 0;
        inHeader = false;
        bits.clear();
    }

    void DstarMode::process(const cf* iq, int n) {
        for (int i = 0; i < n; i++) {
            int b = slicer.push(iq[i]);
            if (b < 0) { continue; }
            if (inHeader) {
                bits.push_back((uint8_t)(b ^ (inverted ? 1 : 0)));
                if (bits.size() == 660) {
                    inHeader = false;
                    Header h;
                    if (!decodeHeader(bits.data(), h)) {
                        failed++;
                        continue;
                    }
                    headers++;
                    std::string from = h.my + (h.suffix.empty() ? "" : "/" + h.suffix);
                    last = from + " to " + h.ur;
                    std::string via;
                    if (h.flags[0] & 0x40) { via = "via " + h.rpt1 + (h.rpt2.empty() ? "" : " > " + h.rpt2); }
                    else { via = "direct (simplex)"; }
                    std::string flags;
                    if (h.flags[0] & 0x80) { flags += ", data"; }
                    if (h.flags[0] & 0x08) { flags += ", EMERGENCY"; }
                    emit("D-STAR", last, via + flags);
                }
                continue;
            }
            sh = ((sh << 1) | (uint32_t)b) & MASK;
            int e = (int)std::bitset<32>((sh ^ SYNC) & MASK).count(), ei = (int)std::bitset<32>((sh ^ ~SYNC) & MASK).count();
            if (e <= 1 || ei <= 1) {
                inHeader = true;
                inverted = ei < e;
                bits.clear();
            }
        }
    }

    std::string DstarMode::status() {
        if (!headers && !failed) { return "Waiting for a transmission header"; }
        return fmt("%d headers (%d failed CRC)%s", headers, failed, last.empty() ? "" : (", last: " + last).c_str());
    }
}
