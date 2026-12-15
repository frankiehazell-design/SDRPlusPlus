#include "ax25.h"

namespace aprs {
    uint16_t crc16(const uint8_t* data, int len) {
        uint16_t crc = 0xFFFF;
        for (int i = 0; i < len; i++) {
            crc ^= data[i];
            for (int b = 0; b < 8; b++) { crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0x8408) : (uint16_t)(crc >> 1); }
        }
        return crc;
    }

    void Hdlc::reset() {
        prev = 0;
        shreg = 0;
        ones = 0;
        inFrame = false;
        bits.clear();
    }

    void Hdlc::push(int level) {
        int bit = (level == prev) ? 1 : 0;   // NRZI
        prev = level;
        shreg = ((shreg << 1) | (uint32_t)bit) & 0xFF;
        if (shreg == 0x7E) {
            // Shortest useful frame: two addresses (14) + control + FCS (2) = 17 bytes
            if (inFrame && bits.size() >= 7 + 17 * 8) {
                size_t n = bits.size() - 7;
                if (n % 8 == 0) {
                    std::vector<uint8_t> bytes(n / 8, 0);
                    for (size_t i = 0; i < n; i++) {
                        if (bits[i]) { bytes[i >> 3] |= (uint8_t)(1 << (i & 7)); }
                    }
                    if (crc16(bytes.data(), (int)bytes.size()) == CRC_RESIDUE && onFrame) { onFrame(bytes); }
                }
            }
            bits.clear();
            ones = 0;
            inFrame = true;
            return;
        }
        if (!inFrame) { return; }
        if (bit) {
            if (++ones > 6) {
                inFrame = false;
                bits.clear();
                return;
            }
            bits.push_back(1);
        }
        else {
            if (ones == 5) {
                ones = 0;
                return;
            }
            ones = 0;
            bits.push_back(0);
        }
        if (bits.size() > 8 * 340) {   // longer than any AX.25 frame
            inFrame = false;
            bits.clear();
        }
    }

    std::string Address::str() const {
        std::string s = call;
        if (ssid) { s += "-" + std::to_string(ssid); }
        return s;
    }

    std::string Frame::tnc2() const {
        std::string s = source.str() + ">" + dest.str();
        for (const auto& a : path) { s += "," + a.str() + (a.repeated ? "*" : ""); }
        return s + ":" + info;
    }

    static bool parseAddress(const uint8_t* p, Address& a) {
        a.call.clear();
        for (int i = 0; i < 6; i++) {
            char c = (char)(p[i] >> 1);
            if (p[i] & 1) { return false; }   // the extension bit is only allowed in the SSID byte
            if (c == ' ') { continue; }
            if (!((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9'))) { return false; }
            a.call += c;
        }
        a.ssid = (p[6] >> 1) & 0x0F;
        a.repeated = (p[6] & 0x80) != 0;
        return !a.call.empty();
    }

    Frame parseFrame(const std::vector<uint8_t>& b) {
        Frame f;
        if (b.size() < 15) { return f; }
        if (!parseAddress(&b[0], f.dest) || !parseAddress(&b[7], f.source)) { return f; }
        size_t pos = 14;
        bool last = b[13] & 1;
        while (!last) {
            if (pos + 7 > b.size() || f.path.size() >= 8) { return f; }
            Address a;
            if (!parseAddress(&b[pos], a)) { return f; }
            f.path.push_back(a);
            last = b[pos + 6] & 1;
            pos += 7;
        }
        if (pos >= b.size()) { return f; }
        f.control = b[pos++];
        if (f.isUI()) {
            if (pos >= b.size()) { return f; }
            f.pid = b[pos++];
        }
        f.info.assign(b.begin() + pos, b.end());
        f.valid = true;
        return f;
    }

    static void putAddress(std::vector<uint8_t>& out, const std::string& s, bool last, bool repeated = false) {
        std::string call = s;
        int ssid = 0;
        size_t dash = s.find('-');
        if (dash != std::string::npos) {
            call = s.substr(0, dash);
            ssid = std::stoi(s.substr(dash + 1));
        }
        for (int i = 0; i < 6; i++) { out.push_back((uint8_t)((i < (int)call.size() ? call[i] : ' ') << 1)); }
        out.push_back((uint8_t)(0x60 | (ssid << 1) | (last ? 1 : 0) | (repeated ? 0x80 : 0)));
    }

    std::vector<uint8_t> buildFrame(const std::string& src, const std::string& dest, const std::vector<std::string>& path, const std::string& info) {
        std::vector<uint8_t> out;
        putAddress(out, dest, false);
        putAddress(out, src, path.empty());
        for (size_t i = 0; i < path.size(); i++) {
            std::string p = path[i];
            bool rep = !p.empty() && p.back() == '*';
            if (rep) { p.pop_back(); }
            putAddress(out, p, i + 1 == path.size(), rep);
        }
        out.push_back(0x03);
        out.push_back(0xF0);
        out.insert(out.end(), info.begin(), info.end());
        return out;
    }
}
