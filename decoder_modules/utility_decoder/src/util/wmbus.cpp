#include "wmbus.h"
#include <map>

namespace util {
    namespace wmbus {
        uint16_t crc(const uint8_t* b, int n) {
            uint16_t c = 0;
            for (int i = 0; i < n; i++) {
                c ^= (uint16_t)(b[i] << 8);
                for (int k = 0; k < 8; k++) { c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x3D65) : (uint16_t)(c << 1); }
            }
            return (uint16_t)~c;
        }
        static bool crcOk(const uint8_t* b, int n) { return crc(b, n) == (uint16_t)(b[n] << 8 | b[n + 1]); }

        static std::string manufOf(const uint8_t* b) {
            unsigned m = (unsigned)b[1] << 8 | b[0];
            std::string s = { (char)(((m >> 10) & 0x1F) + 0x40), (char)(((m >> 5) & 0x1F) + 0x40), (char)((m & 0x1F) + 0x40) };
            for (char c : s) {
                if (c < 'A' || c > 'Z') { return "?"; }
            }
            return s;
        }

        bool parseA(const std::vector<uint8_t>& b, std::string& manuf, int& type, int& version, int& len) {
            if (b.size() < 12 || !crcOk(b.data(), 10)) { return false; }
            int L = b[0];
            if (L < 9) { return false; }
            int rest = L - 9, at = 12;
            while (rest > 0) {
                int n = std::min(rest, 16);
                if ((int)b.size() < at + n + 2 || !crcOk(&b[at], n)) { return false; }
                at += n + 2;
                rest -= n;
            }
            manuf = manufOf(&b[2]);
            version = b[8];
            type = b[9];
            len = L;
            return true;
        }

        bool parseB(const std::vector<uint8_t>& b, std::string& manuf, int& type, int& version, int& len) {
            int L = b.empty() ? 0 : b[0];
            if (L < 12 || (int)b.size() < L + 1) { return false; }
            int n = std::min(L - 1, 126);
            if (!crcOk(b.data(), n)) { return false; }
            manuf = manufOf(&b[2]);
            version = b[8];
            type = b[9];
            len = L;
            return true;
        }

        std::string typeName(int t) {
            static const std::map<int, const char*> names = {
                { 0x00, "other" }, { 0x01, "oil meter" }, { 0x02, "electricity meter" }, { 0x03, "gas meter" }, { 0x04, "heat meter" },
                { 0x05, "steam meter" }, { 0x06, "warm water meter" }, { 0x07, "water meter" }, { 0x08, "heat cost allocator" },
                { 0x09, "compressed air" }, { 0x0A, "cooling meter" }, { 0x0B, "cooling meter" }, { 0x0C, "heat meter" },
                { 0x0D, "heat/cooling meter" }, { 0x0E, "bus/system component" }, { 0x15, "hot water meter" }, { 0x16, "cold water meter" },
                { 0x17, "hot/cold water meter" }, { 0x18, "pressure sensor" }, { 0x19, "A/D converter" }, { 0x1A, "smoke detector" },
                { 0x1B, "room sensor" }, { 0x1C, "gas detector" }, { 0x20, "electricity breaker" }, { 0x21, "valve" },
                { 0x25, "display unit" }, { 0x28, "waste water meter" }, { 0x2A, "CO2 sensor" }, { 0x31, "communication controller" },
                { 0x32, "repeater" }, { 0x33, "repeater" }, { 0x36, "radio converter" }, { 0x37, "radio converter" },
            };
            auto it = names.find(t);
            return it == names.end() ? fmt("device type 0x%02X", t) : it->second;
        }

        std::string manufName(const std::string& c) {
            static const std::map<std::string, const char*> names = {
                { "KAM", "Kamstrup" }, { "ITW", "Itron" }, { "ITR", "Itron" }, { "DME", "Diehl" }, { "HYD", "Diehl (Hydrometer)" },
                { "SON", "Sontex" }, { "TCH", "Techem" }, { "QDS", "Qundis" }, { "ELS", "Elster" }, { "LUG", "Landis+Gyr" },
                { "SEN", "Sensus" }, { "APA", "Apator" }, { "ZRI", "Zenner" }, { "EFE", "Engelmann" }, { "BMT", "BMETERS" },
                { "IST", "ista" }, { "EIE", "Electronic Instruments" }, { "AXI", "Axioma" }, { "MAD", "Maddalena" }, { "WEH", "Wehrle" },
            };
            auto it = names.find(c);
            return it == names.end() ? c : std::string(it->second) + " (" + c + ")";
        }

        std::vector<uint8_t> frameA(const std::vector<uint8_t>& block1, const std::vector<uint8_t>& data) {
            std::vector<uint8_t> f = block1;
            f[0] = (uint8_t)(9 + data.size());
            uint16_t c = crc(f.data(), 10);
            f.push_back((uint8_t)(c >> 8));
            f.push_back((uint8_t)c);
            for (size_t at = 0; at < data.size(); at += 16) {
                size_t n = std::min<size_t>(16, data.size() - at);
                std::vector<uint8_t> blk(data.begin() + at, data.begin() + at + n);
                uint16_t cc = crc(blk.data(), (int)n);
                f.insert(f.end(), blk.begin(), blk.end());
                f.push_back((uint8_t)(cc >> 8));
                f.push_back((uint8_t)cc);
            }
            return f;
        }

        static void put(std::vector<uint8_t>& out, unsigned v, int n) {
            for (int i = n - 1; i >= 0; i--) { out.push_back((v >> i) & 1); }
        }
        static const uint8_t ENC36[16] = { 22, 13, 14, 11, 28, 25, 26, 19, 44, 37, 38, 35, 52, 49, 50, 41 };

        std::vector<uint8_t> chipsC(const std::vector<uint8_t>& frame, bool formatB) {
            std::vector<uint8_t> out;
            for (int i = 0; i < 4; i++) { put(out, 0x55, 8); }
            put(out, 0x543D, 16);
            put(out, 0x54, 8);
            put(out, formatB ? 0x3D : 0xCD, 8);
            for (uint8_t v : frame) { put(out, v, 8); }
            put(out, 0x55, 8);
            return out;
        }
        std::vector<uint8_t> chipsT(const std::vector<uint8_t>& frame) {
            std::vector<uint8_t> out;
            for (int i = 0; i < 4; i++) { put(out, 0x55, 8); }
            put(out, 0x543D, 16);
            for (uint8_t v : frame) {
                put(out, ENC36[v >> 4], 6);
                put(out, ENC36[v & 15], 6);
            }
            put(out, 0x55, 8);
            return out;
        }
        std::vector<uint8_t> chipsS(const std::vector<uint8_t>& frame) {
            // Preamble chips 01 repeated, then 54 76 96 (already in chips), then Manchester data ("01" = 1, "10" = 0)
            std::vector<uint8_t> out;
            for (int i = 0; i < 30; i++) { put(out, 1, 2); }
            put(out, 0x547696, 24);
            for (uint8_t v : frame) {
                for (int i = 7; i >= 0; i--) { put(out, ((v >> i) & 1) ? 1 : 2, 2); }
            }
            put(out, 0x55, 8);
            return out;
        }

        static std::vector<size_t> find(const std::vector<uint8_t>& c, unsigned pat, int n) {
            std::vector<size_t> at;
            unsigned reg = 0, mask = (n >= 32) ? 0xFFFFFFFFu : ((1u << n) - 1);
            for (size_t i = 0; i < c.size(); i++) {
                reg = ((reg << 1) | c[i]) & mask;
                if (i + 1 >= (size_t)n && reg == pat) { at.push_back(i + 1); }
            }
            return at;
        }
        static std::vector<uint8_t> bytesAt(const std::vector<uint8_t>& c, size_t p) {
            std::vector<uint8_t> b;
            for (; p + 8 <= c.size(); p += 8) {
                unsigned v = 0;
                for (int k = 0; k < 8; k++) { v = v << 1 | c[p + k]; }
                b.push_back((uint8_t)v);
            }
            return b;
        }
    }

    using namespace wmbus;

    WmbusMode::WmbusMode(bool modeS) : modeS(modeS), slicer(modeS ? 327680.0 : 800000.0, modeS ? 32768.0 : 100000.0) {
        slicer.onBurst = [this](const std::vector<uint8_t>& c, double snr) { burst(c, snr); };
        reset();
    }

    void WmbusMode::reset() { slicer.reset(); }

    void WmbusMode::process(const cf* iq, int n) { slicer.process(iq, n); }

    void WmbusMode::burst(const std::vector<uint8_t>& chipsIn, double snr) {
        bursts++;
        for (int pol = 0; pol < 2; pol++) {
            std::vector<uint8_t> c = chipsIn;
            if (pol) {
                for (auto& v : c) { v ^= 1; }
            }
            std::string manuf, mode;
            int type = 0, ver = 0, len = 0;
            bool ok = false;
            if (modeS) {
                for (size_t p : find(c, 0x547696, 24)) {
                    std::vector<uint8_t> bits;
                    for (size_t i = p; i + 1 < c.size() && c[i] != c[i + 1]; i += 2) { bits.push_back(c[i + 1]); }
                    if ((ok = parseA(bytesAt(bits, 0), manuf, type, ver, len))) {
                        mode = "S";
                        break;
                    }
                }
            }
            else {
                for (size_t p : find(c, 0x543D, 16)) {
                    auto b = bytesAt(c, p);
                    if (b.size() >= 2 && b[0] == 0x54 && (b[1] == 0xCD || b[1] == 0x3D)) {
                        std::vector<uint8_t> fr(b.begin() + 2, b.end());
                        ok = b[1] == 0xCD ? parseA(fr, manuf, type, ver, len) : parseB(fr, manuf, type, ver, len);
                        mode = b[1] == 0xCD ? "C, format A" : "C, format B";
                    }
                    if (!ok) {
                        // Mode T: 12 chips a byte
                        std::vector<uint8_t> fr;
                        for (size_t q = p; q + 12 <= c.size(); q += 12) {
                            int nib[2];
                            bool bad = false;
                            for (int h = 0; h < 2; h++) {
                                unsigned v = 0;
                                for (int k = 0; k < 6; k++) { v = v << 1 | c[q + 6 * h + k]; }
                                nib[h] = -1;
                                for (int j = 0; j < 16; j++) {
                                    if (ENC36[j] == v) { nib[h] = j; }
                                }
                                bad |= nib[h] < 0;
                            }
                            if (bad) { break; }
                            fr.push_back((uint8_t)(nib[0] << 4 | nib[1]));
                        }
                        ok = parseA(fr, manuf, type, ver, len);
                        mode = "T";
                    }
                    if (ok) { break; }
                }
            }
            if (ok) {
                frames++;
                last = manufName(manuf) + " " + typeName(type);
                emit("wM-Bus", last, fmt("mode %s, version 0x%02X, %d bytes, %.0f dB", mode.c_str(), ver, len, snr));
                return;
            }
        }
    }

    std::string WmbusMode::status() {
        return fmt("%d bursts, %d meter telegrams%s", bursts, frames, last.empty() ? "" : (", last: " + last).c_str());
    }
}
