#include "zwave.h"
#include <map>

namespace util {
    namespace zwave {
        static uint16_t crc16(const uint8_t* b, size_t n) {
            uint16_t c = 0x1D0F;
            for (size_t i = 0; i < n; i++) {
                c ^= (uint16_t)(b[i] << 8);
                for (int k = 0; k < 8; k++) { c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1); }
            }
            return c;
        }
        static uint8_t xorsum(const uint8_t* b, size_t n) {
            uint8_t c = 0xFF;
            for (size_t i = 0; i < n; i++) { c ^= b[i]; }
            return c;
        }

        std::vector<uint8_t> frame(uint32_t home, int src, int dst, int type, const std::vector<uint8_t>& payload, bool r3) {
            std::vector<uint8_t> f = { (uint8_t)(home >> 24), (uint8_t)(home >> 16), (uint8_t)(home >> 8), (uint8_t)home, (uint8_t)src,
                                       (uint8_t)(0x40 | type), 0x01, 0, (uint8_t)dst };
            f.insert(f.end(), payload.begin(), payload.end());
            f[7] = (uint8_t)(f.size() + (r3 ? 2 : 1));
            if (r3) {
                uint16_t c = crc16(f.data(), f.size());
                f.push_back((uint8_t)(c >> 8));
                f.push_back((uint8_t)c);
            }
            else { f.push_back(xorsum(f.data(), f.size())); }
            return f;
        }

        std::vector<uint8_t> chips(const std::vector<uint8_t>& mpdu, int rc) {
            std::vector<uint8_t> bits;
            auto put = [&](uint8_t v) {
                for (int i = 7; i >= 0; i--) { bits.push_back((v >> i) & 1); }
            };
            for (int i = 0; i < (rc == 3 ? 24 : 10); i++) { put(0x55); }
            put(0xF0);
            for (uint8_t v : mpdu) { put(v); }
            put(0x00);
            if (rc != 1) { return bits; }
            std::vector<uint8_t> c;   // Manchester: 1 = "10", 0 = "01"
            for (uint8_t b : bits) {
                c.push_back(b);
                c.push_back(b ^ 1);
            }
            return c;
        }

        std::string commandClass(int cc) {
            static const std::map<int, const char*> n = {
                { 0x00, "no operation" }, { 0x20, "Basic" }, { 0x25, "Switch Binary" }, { 0x26, "Switch Multilevel" }, { 0x27, "Switch All" },
                { 0x2B, "Scene Activation" }, { 0x30, "Sensor Binary" }, { 0x31, "Sensor Multilevel" }, { 0x32, "Meter" },
                { 0x40, "Thermostat Mode" }, { 0x43, "Thermostat Setpoint" }, { 0x5A, "Device Reset Locally" }, { 0x5E, "Z-Wave Plus Info" },
                { 0x60, "Multi Channel" }, { 0x62, "Door Lock" }, { 0x63, "User Code" }, { 0x6C, "Supervision" }, { 0x70, "Configuration" },
                { 0x71, "Notification" }, { 0x72, "Manufacturer Specific" }, { 0x73, "Powerlevel" }, { 0x80, "Battery" }, { 0x84, "Wake Up" },
                { 0x85, "Association" }, { 0x86, "Version" }, { 0x8E, "Multi Channel Association" }, { 0x98, "Security (S0, encrypted)" },
                { 0x9F, "Security 2 (encrypted)" }, { 0x01, "Z-Wave protocol" },
            };
            auto it = n.find(cc);
            return it == n.end() ? fmt("command class 0x%02X", cc) : it->second;
        }
    }

    using namespace zwave;

    ZwaveMode::ZwaveMode(bool r3) : r3(r3), s1(400000.0, 19200.0), s2(r3 ? 800000.0 : 400000.0, r3 ? 100000.0 : 40000.0) {
        s1.onBurst = [this](const std::vector<uint8_t>& c, double snr) { burst(c, snr, 1); };
        s2.onBurst = [this](const std::vector<uint8_t>& c, double snr) { burst(c, snr, this->r3 ? 3 : 2); };
        reset();
    }

    void ZwaveMode::reset() {
        s1.reset();
        s2.reset();
    }

    void ZwaveMode::process(const cf* iq, int n) {
        if (!r3) { s1.process(iq, n); }
        s2.process(iq, n);
    }

    void ZwaveMode::burst(const std::vector<uint8_t>& chips, double snr, int rc) {
        for (int pol = 0; pol < 2; pol++) {
            std::vector<uint8_t> c = chips;
            if (pol) {
                for (auto& v : c) { v ^= 1; }
            }
            if (rc != 1) {
                if (tryBits(c, snr, rc)) { return; }
                continue;
            }
            for (int off = 0; off < 2; off++) {
                std::vector<uint8_t> bits;
                for (size_t i = off; i + 1 < c.size(); i += 2) { bits.push_back(c[i]); }   // "10" = 1
                if (tryBits(bits, snr, rc)) { return; }
            }
        }
    }

    bool ZwaveMode::tryBits(const std::vector<uint8_t>& bits, double snr, int rc) {
        // Preamble 0x55 0x55, then start of frame 0xF0
        unsigned reg = 0;
        for (size_t i = 0; i < bits.size(); i++) {
            reg = ((reg << 1) | bits[i]) & 0xFFFFFF;
            if (reg != 0x5555F0 || i < 23) { continue; }
            std::vector<uint8_t> b;
            for (size_t p = i + 1; p + 8 <= bits.size(); p += 8) {
                unsigned v = 0;
                for (int k = 0; k < 8; k++) { v = v << 1 | bits[p + k]; }
                b.push_back((uint8_t)v);
            }
            if (b.size() < 10) { continue; }
            size_t L = b[7];
            if (L < 10 || L > b.size()) { continue; }
            bool ok;
            if (rc == 3) {
                uint16_t c = crc16(b.data(), L - 2);
                ok = c == (uint16_t)(b[L - 2] << 8 | b[L - 1]);
            }
            else { ok = xorsum(b.data(), L - 1) == b[L - 1]; }
            if (!ok) { continue; }
            int type = b[5] & 0x0F, src = b[4], dst = b[8];
            static const char* types[] = { "?", "singlecast", "multicast", "ack", "?", "?", "?", "?", "routed" };
            const char* t = type <= 8 ? types[type] : "?";
            size_t payload = L - (rc == 3 ? 2 : 1) - 9;
            std::string what = type == 3 ? "acknowledgement" : (payload > 0 ? commandClass(b[9]) : std::string("no payload"));
            last = fmt("node %d to %s", src, dst == 0xFF ? "all" : fmt("node %d", dst).c_str());
            emit("Z-Wave", last + ": " + what,
                 fmt("R%d (%s kbit/s), %s, network ...%02X, %.0f dB", rc, rc == 1 ? "9.6" : rc == 2 ? "40" : "100", t, b[3], snr));
            frames++;
            return true;
        }
        return false;
    }

    std::string ZwaveMode::status() { return fmt("%d frames%s", frames, last.empty() ? "" : (", last: " + last).c_str()); }
}
