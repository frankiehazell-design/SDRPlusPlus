#include "message.h"
#include <cstdio>
#include <ctime>

namespace acars {
    uint16_t crc16(const uint8_t* data, size_t len, uint16_t crc) {
        for (size_t i = 0; i < len; i++) {
            crc ^= data[i];
            for (int b = 0; b < 8; b++) {
                crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0x8408) : (uint16_t)(crc >> 1);
            }
        }
        return crc;
    }

    bool oddParity(uint8_t b) {
        b ^= b >> 4;
        b ^= b >> 2;
        b ^= b >> 1;
        return b & 1;
    }

    static bool crcOk(const RawBlock& b) {
        uint16_t c = crc16(b.bytes.data(), b.bytes.size());
        return crc16(b.bcs, 2, c) == 0;
    }

    // Try to make the CRC pass by flipping a small number of bits.
    // Kept deliberately conservative: each extra candidate raises the chance of
    // "fixing" garbage into a block that passes the 16-bit CRC by accident.
    static bool tryCorrect(RawBlock& b, int& corrected) {
        std::vector<size_t> bad;
        for (size_t i = 0; i < b.bytes.size(); i++) {
            if (!oddParity(b.bytes[i])) { bad.push_back(i); }
        }

        if (bad.empty()) {
            // Data parity is fine, so the error is most likely in the BCS (no parity there)
            for (int i = 0; i < 16; i++) {
                b.bcs[i / 8] ^= (uint8_t)(1 << (i % 8));
                if (crcOk(b)) { corrected = 1; return true; }
                b.bcs[i / 8] ^= (uint8_t)(1 << (i % 8));
            }
            return false;
        }

        if (bad.size() == 1) {
            for (int i = 0; i < 8; i++) {
                b.bytes[bad[0]] ^= (uint8_t)(1 << i);
                if (crcOk(b)) { corrected = 1; return true; }
                b.bytes[bad[0]] ^= (uint8_t)(1 << i);
            }
            return false;
        }

        if (bad.size() == 2) {
            for (int i = 0; i < 8; i++) {
                b.bytes[bad[0]] ^= (uint8_t)(1 << i);
                for (int j = 0; j < 8; j++) {
                    b.bytes[bad[1]] ^= (uint8_t)(1 << j);
                    if (crcOk(b)) { corrected = 2; return true; }
                    b.bytes[bad[1]] ^= (uint8_t)(1 << j);
                }
                b.bytes[bad[0]] ^= (uint8_t)(1 << i);
            }
            return false;
        }

        return false;
    }

    BlockResult decodeBlock(RawBlock block, Message& out) {
        if (block.bytes.size() < MIN_BLOCK_LEN) { return BlockResult::TOO_SHORT; }

        int corrected = 0;
        if (!crcOk(block) && !tryCorrect(block, corrected)) {
            return BlockResult::BAD_CRC;
        }

        // After a CRC pass every character must have odd parity
        for (uint8_t c : block.bytes) {
            if (!oddParity(c)) { return BlockResult::BAD_PARITY; }
        }

        // Strip parity bits
        std::vector<char> t(block.bytes.size());
        for (size_t i = 0; i < block.bytes.size(); i++) { t[i] = (char)(block.bytes[i] & 0x7F); }
        size_t len = t.size();

        out = Message();
        out.time = std::chrono::system_clock::now();
        out.correctedBits = corrected;

        out.mode = t[0];
        for (size_t i = 1; i < 8; i++) {
            if (t[i] != '.') { out.registration += t[i]; }
        }
        out.ack = (t[8] == CHR_NAK) ? '!' : t[8];
        out.label += t[9];
        out.label += (t[10] == CHR_DEL) ? 'd' : t[10];
        out.blockId = t[11];
        out.downlink = (out.blockId >= '0' && out.blockId <= '9');
        out.moreToFollow = (t[len - 1] == 0x17);

        // t[12] is STX when there is text, ETX when the block is empty
        if (t[12] == 0x02 && len > MIN_BLOCK_LEN) {
            size_t k = 13;
            size_t end = len - 1; // exclude ETX/ETB
            if (out.downlink) {
                for (int i = 0; i < 4 && k < end; i++, k++) { out.msgNo += t[k]; }
                for (int i = 0; i < 6 && k < end; i++, k++) { out.flightId += t[k]; }
            }
            out.text.assign(t.begin() + k, t.begin() + end);
        }

        return corrected ? BlockResult::CORRECTED : BlockResult::OK;
    }

    std::string Message::labelDescription() const {
        if (label == "_d") { return "General response / no info"; }
        if (label == "Q0") { return "Link test"; }
        if (label == "SQ") { return "Squitter (ground station)"; }
        if (label == "H1") { return "Message to/from avionics"; }
        if (label == "SA") { return "Media advisory"; }
        return "";
    }

    static void jsonEscape(std::string& out, const std::string& s) {
        out += '"';
        for (unsigned char c : s) {
            switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (c < 0x20 || c == 0x7F) {
                    char buf[8];
                    snprintf(buf, sizeof(buf), "\\u%04x", c);
                    out += buf;
                }
                else {
                    out += (char)c;
                }
            }
        }
        out += '"';
    }

    static std::string charStr(char c) {
        return c ? std::string(1, c) : std::string();
    }

    std::string Message::toJson() const {
        std::time_t tt = std::chrono::system_clock::to_time_t(time);
        std::tm tmv;
#ifdef _WIN32
        gmtime_s(&tmv, &tt);
#else
        gmtime_r(&tt, &tmv);
#endif
        char ts[32];
        strftime(ts, sizeof(ts), "%Y-%m-%dT%H:%M:%SZ", &tmv);

        std::string j = "{\"time\":";
        jsonEscape(j, ts);
        char num[64];
        snprintf(num, sizeof(num), ",\"freq_mhz\":%.3f,\"level_db\":%.1f,\"corrected_bits\":%d", frequency / 1e6, levelDb, correctedBits);
        j += num;
        j += ",\"mode\":"; jsonEscape(j, charStr(mode));
        j += ",\"reg\":"; jsonEscape(j, registration);
        j += ",\"ack\":"; jsonEscape(j, charStr(ack));
        j += ",\"label\":"; jsonEscape(j, label);
        j += ",\"block_id\":"; jsonEscape(j, charStr(blockId));
        j += ",\"downlink\":"; j += downlink ? "true" : "false";
        if (downlink) {
            j += ",\"msg_no\":"; jsonEscape(j, msgNo);
            j += ",\"flight\":"; jsonEscape(j, flightId);
        }
        j += ",\"text\":"; jsonEscape(j, text);
        j += ",\"more\":"; j += moreToFollow ? "true" : "false";
        j += "}";
        return j;
    }
}
