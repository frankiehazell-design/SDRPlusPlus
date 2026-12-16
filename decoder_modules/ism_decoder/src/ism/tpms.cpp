#include "tpms.h"
#include "fsk.h"
#include <cmath>
#include <cstdio>
#include <string>

namespace ism {
    std::vector<uint8_t> bitsOf(const char* p) {
        std::vector<uint8_t> b;
        for (; *p; p++) {
            if (*p == '0' || *p == '1') { b.push_back((uint8_t)(*p - '0')); }
        }
        return b;
    }
    static std::vector<uint8_t> bitsOfBytes(const std::vector<uint8_t>& bytes, int nbits = -1) {
        std::vector<uint8_t> b;
        if (nbits < 0) { nbits = (int)bytes.size() * 8; }
        for (int i = 0; i < nbits; i++) { b.push_back((bytes[i / 8] >> (7 - i % 8)) & 1); }
        return b;
    }

    // Manchester as rtl_433 decodes it: each pair gives its second bit ("01" = 1, "10" = 0); stops at "00"/"11"
    static std::vector<uint8_t> manchester(const std::vector<uint8_t>& in, size_t pos, int maxBits) {
        std::vector<uint8_t> out;
        while (pos + 1 < in.size() && (int)out.size() < maxBits) {
            if (in[pos] == in[pos + 1]) { break; }
            out.push_back(in[pos + 1]);
            pos += 2;
        }
        return out;
    }
    // Differential Manchester as rtl_433 decodes it: a bit with a change at its start is 0, without one 1
    static std::vector<uint8_t> diffManchester(const std::vector<uint8_t>& in, size_t pos, int maxBits) {
        std::vector<uint8_t> out;
        while (pos + 2 < in.size() && (int)out.size() < maxBits) {
            uint8_t b1 = in[pos], b2 = in[pos + 1], b3 = in[pos + 2];
            if (b1 == b2) { break; }
            out.push_back(b2 != b3 ? 0 : 1);
            pos += 2;
        }
        return out;
    }

    std::vector<uint8_t> tpmsManchester(const std::vector<uint8_t>& preamble, const std::vector<uint8_t>& bytes, bool zeroBit) {
        std::vector<uint8_t> out = preamble;
        for (uint8_t b : bitsOfBytes(bytes)) {
            b ^= zeroBit ? 1 : 0;
            out.push_back(b ? 0 : 1);
            out.push_back(b ? 1 : 0);
        }
        return out;
    }
    std::vector<uint8_t> tpmsDiffManchester(const std::vector<uint8_t>& preamble, const std::vector<uint8_t>& bytes, int nbits) {
        // The inverse of diffManchester() started on the preamble's last chip: every pair changes in the middle,
        // and a 1 keeps the level across into the next pair
        std::vector<uint8_t> out = preamble;
        uint8_t level = out.back();
        for (uint8_t b : bitsOfBytes(bytes, nbits)) {
            level ^= 1;
            out.push_back(level);
            if (!b) { level ^= 1; }
            out.push_back(level);
        }
        out.push_back(level ^ 1);
        out.push_back(level);
        return out;
    }

    static std::vector<uint8_t> packBytes(const std::vector<uint8_t>& bits) {
        std::vector<uint8_t> b((bits.size() + 7) / 8, 0);
        for (size_t i = 0; i < bits.size(); i++) {
            if (bits[i]) { b[i / 8] |= (uint8_t)(0x80 >> (i % 8)); }
        }
        return b;
    }

    static std::vector<size_t> find(const std::vector<uint8_t>& bits, const std::vector<uint8_t>& pat) {
        std::vector<size_t> at;
        for (size_t i = 0; i + pat.size() <= bits.size(); i++) {
            size_t k = 0;
            while (k < pat.size() && bits[i + k] == pat[k]) { k++; }
            if (k == pat.size()) { at.push_back(i + pat.size()); }
        }
        return at;
    }

    static std::string shortId(uint32_t id) {
        char s[16];
        snprintf(s, sizeof(s), "...%03X", id & 0xFFF);
        return s;
    }

    static Reading make(const char* model, uint32_t id, double kPa, double tC, bool hasT, const std::string& more = "") {
        Reading r;
        r.model = std::string("TPMS ") + model;
        r.id = shortId(id);
        r.hasTemp = hasT;
        r.tempC = tC;
        char e[96];
        snprintf(e, sizeof(e), "%.0f kPa (%.1f psi)%s%s", kPa, kPa / 6.8948, more.empty() ? "" : ", ", more.c_str());
        r.extra = e;
        return r;
    }

    // Citroen / Peugeot and Hyundai (VDO): preamble ...55 55 55 56 (sent inverted), 10 Manchester bytes
    static bool vdo(const std::vector<uint8_t>& bits, Reading& r) {
        for (size_t p : find(bits, bitsOf("1010101010101001"))) {
            auto b = packBytes(manchester(bits, p, 80));
            if (b.size() < 10) { continue; }
            if (crc8(b.data(), 9, 0x07, 0xAA) == b[9]) {
                uint32_t id = (uint32_t)b[1] << 24 | b[2] << 16 | b[3] << 8 | b[4];
                r = make("Hyundai/Kia (VDO)", id, b[6] * 1.375, b[7] - 50.0, true);
                return true;
            }
            if ((b[1] ^ b[2] ^ b[3] ^ b[4] ^ b[5] ^ b[6] ^ b[7] ^ b[8] ^ b[9]) == 0 && b[6] && b[7]) {
                uint32_t id = (uint32_t)b[1] << 24 | b[2] << 16 | b[3] << 8 | b[4];
                r = make("Citroen/Peugeot (VDO)", id, b[6] * 1.364, b[7] - 50.0, true);
                return true;
            }
        }
        return false;
    }

    // Renault: same preamble, 9 bytes, CRC-8 0x07
    static bool renault(const std::vector<uint8_t>& bits, Reading& r) {
        for (size_t p : find(bits, bitsOf("1010101010101001"))) {
            auto b = packBytes(manchester(bits, p, 72));
            if (b.size() < 9 || crc8(b.data(), 8, 0x07, 0x00) != b[8]) { continue; }
            uint32_t id = (uint32_t)b[5] << 16 | b[4] << 8 | b[3];
            r = make("Renault", id, (((b[0] & 3) << 8) | b[1]) * 0.75, b[2] - 30.0, true);
            return true;
        }
        return false;
    }

    // Ford: same preamble, 8 bytes, sum of the first seven
    static bool ford(const std::vector<uint8_t>& bits, Reading& r) {
        for (size_t p : find(bits, bitsOf("1010101010101001"))) {
            auto b = packBytes(manchester(bits, p, 64));
            if (b.size() < 8) { continue; }
            if (((b[0] + b[1] + b[2] + b[3] + b[4] + b[5] + b[6]) & 0xFF) != b[7]) { continue; }
            uint32_t id = (uint32_t)b[0] << 24 | b[1] << 16 | b[2] << 8 | b[3];
            double psi = ((((b[6] & 0x20) << 3) | b[4])) * 0.25;
            bool hasT = (b[5] & 0x80) == 0;
            r = make("Ford", id, psi * 6.8948, (b[5] & 0x7F) - 56.0, hasT, (b[6] & 0x44) ? "moving" : "at rest");
            return true;
        }
        return false;
    }

    // Toyota (Pacific PMV-C210): sync 0101 0101 0011 11, 9 differential Manchester bytes, CRC-8 0x07 init 0x80
    static bool toyota(const std::vector<uint8_t>& bits, Reading& r) {
        for (size_t p : find(bits, bitsOf("101010011110"))) {
            auto b = packBytes(diffManchester(bits, p - 1, 72));
            if (b.size() < 9 || crc8(b.data(), 8, 0x07, 0x80) != b[8]) { continue; }
            unsigned p1 = (b[4] & 0x7F) << 1 | b[5] >> 7, t = (b[5] & 0x7F) << 1 | b[6] >> 7, p2 = b[7] ^ 0xFF;
            if (p1 != p2) { continue; }
            uint32_t id = (uint32_t)b[0] << 24 | b[1] << 16 | b[2] << 8 | b[3];
            r = make("Toyota (PMV-C210)", id, (p1 * 0.25 - 7.0) * 6.8948, t - 40.0, true);
            return true;
        }
        return false;
    }

    // Kia: preamble ED 71 (not Manchester), then 138 Manchester-coded bits; 5-bit CRC-8 0x07 init 0x76
    static bool kia(const std::vector<uint8_t>& bits, Reading& r) {
        for (size_t p : find(bits, bitsOf("1110110101110001"))) {
            auto m = manchester(bits, p, 69);
            if (m.size() < 69) { continue; }
            auto b = packBytes(m);
            if (crc8(b.data(), 8, 0x07, 0x76) != (b[8] & 0xF8)) { continue; }   // as rtl_433: the CRC's low 3 bits are 0
            uint8_t pr = (uint8_t)(b[0] << 4 | b[1] >> 4), t = (uint8_t)(b[1] << 4 | b[2] >> 4);
            uint32_t id = (uint32_t)b[2] << 28 | b[3] << 20 | b[4] << 12 | b[5] << 4 | b[6] >> 4;
            r = make("Kia/Hyundai", id, pr / 5.0 * 6.8948, t - 50.0, true);
            return true;
        }
        return false;
    }

    // BMW and Audi: preamble AA 59, Manchester with the bits inverted, 11 bytes (8 for an Audi pressure alert),
    // CRC-8 0x2F init 0xAA over everything including the CRC is zero
    static bool bmw(const std::vector<uint8_t>& bits, Reading& r) {
        for (size_t p : find(bits, bitsOf("1010101001011001"))) {
            auto m = manchester(bits, p, 88);
            for (auto& v : m) { v ^= 1; }
            auto b = packBytes(m);
            for (int len : { 11, 8 }) {
                if ((int)b.size() < len || crc8(b.data(), len, 0x2F, 0xAA) != 0) { continue; }
                const char* brand = b[0] == 0x03 ? "BMW (HUF)" : b[0] == 0x23 ? "BMW (Schrader)" : b[0] == 0x80 ? "BMW (Continental)"
                                  : b[0] == 0x00 || b[0] == 0x88 ? "Audi" : "BMW/Audi";
                uint32_t id = (uint32_t)b[1] << 24 | b[2] << 16 | b[3] << 8 | b[4];
                r = make(brand, id, b[5] * 2.45, b[6] - 52.0, true, len == 8 ? "pressure alert" : "");
                return true;
            }
        }
        return false;
    }

    std::vector<Reading> decodeTpms(const FskBurst& burst) {
        std::vector<Reading> out;
        for (int pol = 0; pol < 2 && out.empty(); pol++) {
            std::vector<uint8_t> bits = burst.bits;
            if (pol) {
                for (auto& b : bits) { b ^= 1; }
            }
            Reading r;
            if (vdo(bits, r) || renault(bits, r) || ford(bits, r) || toyota(bits, r) || kia(bits, r) || bmw(bits, r)) { out.push_back(r); }
        }
        return out;
    }
}
