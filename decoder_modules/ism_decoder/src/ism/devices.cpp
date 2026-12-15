#include "devices.h"
#include <cstdio>
#include <map>

namespace ism {
    std::vector<Bits> repeatedRows(const Analysis& a, int bitCount, int n) {
        std::map<std::vector<uint8_t>, int> seen;
        std::vector<Bits> out;
        for (const auto& r : a.rows) {
            if ((int)r.b.size() != bitCount) { continue; }
            if (++seen[r.b] == n) { out.push_back(r); }
        }
        return out;
    }

    static double signed12(uint32_t v) { return (v & 0x800) ? (double)((int)v - 4096) : (double)v; }

    // Nexus-TH and compatible: PPM, ~500 us pulses, 1000/2000 us gaps, 36 bits:
    // id(8) battery(1) 0(1) channel(2) temp(12, 0.1 C) 1111(4) humidity(8)
    static bool nexus(const Analysis& a, std::vector<Reading>& out) {
        if (a.coding != Coding::PPM || a.gapShortUs < 700 || a.gapShortUs > 1400) { return false; }
        bool any = false;
        for (const auto& r : repeatedRows(a, 36, 2)) {
            if (r.get(24, 4) != 0xF || r.get(9, 1) != 0) { continue; }
            int hum = (int)r.get(28, 8);
            double t = signed12(r.get(12, 12)) / 10.0;
            if (hum > 100 || t < -50 || t > 70) { continue; }
            Reading x;
            x.model = "Nexus-TH";
            x.id = std::to_string(r.get(0, 8));
            x.channel = (int)r.get(10, 2) + 1;
            x.hasBattery = true;
            x.batteryOk = r.get(8, 1) == 1;
            x.hasTemp = true;
            x.tempC = t;
            x.hasHumidity = hum > 0;
            x.humidity = hum;
            out.push_back(x);
            any = true;
        }
        return any;
    }

    // Prologue: PPM, ~500 us pulses, 2000/4000 us gaps, 36 bits:
    // type(4)=9 id(8) battery(1) button(1) channel(2) temp(12, 0.1 C) humidity(8)
    static bool prologue(const Analysis& a, std::vector<Reading>& out) {
        if (a.coding != Coding::PPM || a.gapShortUs < 1500 || a.gapShortUs > 2600) { return false; }
        bool any = false;
        for (const auto& r : repeatedRows(a, 36, 2)) {
            if (r.get(0, 4) != 0x9) { continue; }
            int hum = (int)r.get(28, 8);
            double t = signed12(r.get(16, 12)) / 10.0;
            if (hum > 100 || t < -50 || t > 70) { continue; }
            Reading x;
            x.model = "Prologue";
            x.id = std::to_string(r.get(4, 8));
            x.channel = (int)r.get(14, 2) + 1;
            x.hasBattery = true;
            x.batteryOk = r.get(12, 1) == 1;
            x.hasTemp = true;
            x.tempC = t;
            x.hasHumidity = hum > 0 && hum != 0xCC;
            x.humidity = hum;
            if (r.get(13, 1)) { x.extra = "button pressed"; }
            out.push_back(x);
            any = true;
        }
        return any;
    }

    // EV1527 / PT2262-style remotes, doorbells and PIR/door sensors: PWM with 1:3 timing, 24 bits
    // (20-bit device code, 4 data bits). The sync pulse before each repeat shows up as a trailing 0.
    static bool ev1527(const Analysis& a, std::vector<Reading>& out) {
        if (a.coding != Coding::PWM || a.longUs < a.shortUs * 2.2 || a.longUs > a.shortUs * 4) { return false; }
        std::map<std::vector<uint8_t>, int> seen;
        for (const auto& r : a.rows) {
            Bits b = r;
            if (b.b.size() == 25 && b.b.back() == 0) { b.b.pop_back(); }
            if (b.b.size() != 24) { continue; }
            if (++seen[b.b] != 2) { continue; }
            uint32_t code = b.get(0, 24);
            if (code == 0 || code == 0xFFFFFF) { continue; }
            Reading x;
            x.model = "EV1527 / PT2262";
            char id[16];
            snprintf(id, sizeof(id), "%05X", code >> 4);
            x.id = id;
            char e[64];
            snprintf(e, sizeof(e), "code %06X, data bits %X, bit time %d us", code, code & 0xF, a.shortUs);
            x.extra = e;
            out.push_back(x);
            return true;
        }
        return false;
    }

    std::vector<Reading> decodeDevices(const Analysis& a) {
        std::vector<Reading> out;
        if (nexus(a, out)) { return out; }
        if (prologue(a, out)) { return out; }
        ev1527(a, out);
        return out;
    }
}
