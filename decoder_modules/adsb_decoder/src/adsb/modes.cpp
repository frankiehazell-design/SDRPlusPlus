#include "modes.h"
#include <climits>
#include <cmath>
#include <vector>

namespace adsb {
    static const double PI = 3.14159265358979323846;

    uint32_t getBits(const uint8_t* msg, int first, int last) {
        uint32_t v = 0;
        for (int b = first; b <= last; b++) {
            int i = b - 1;
            v = (v << 1) | ((msg[i >> 3] >> (7 - (i & 7))) & 1);
        }
        return v;
    }

    uint32_t crc24(const uint8_t* msg, int bits) {
        uint32_t crc = 0;
        for (int i = 0; i < bits - 24; i++) {
            uint32_t bit = (msg[i >> 3] >> (7 - (i & 7))) & 1;
            uint32_t top = (crc >> 23) & 1;
            crc = (crc << 1) & 0xffffff;
            if (top ^ bit) { crc ^= 0xfff409; }
        }
        return crc;
    }

    uint32_t residue(const uint8_t* msg, int bits) {
        int n = bits / 8;
        uint32_t parity = ((uint32_t)msg[n - 3] << 16) | ((uint32_t)msg[n - 2] << 8) | msg[n - 1];
        return crc24(msg, bits) ^ parity;
    }

    int fixSingleBit(uint8_t* msg) {
        // Syndrome of every single-bit error in a 112-bit frame (built once)
        static const std::vector<uint32_t> syndromes = [] {
            std::vector<uint32_t> s(112);
            for (int b = 0; b < 112; b++) {
                uint8_t m[14] = { 0 };
                m[b >> 3] = (uint8_t)(1 << (7 - (b & 7)));
                s[b] = residue(m, 112);
            }
            return s;
        }();
        uint32_t r = residue(msg, 112);
        if (r == 0) { return -1; }
        // Never touch the 5 DF bits: a wrong DF changes the frame length and meaning
        for (int b = 5; b < 112; b++) {
            if (syndromes[b] == r) {
                msg[b >> 3] ^= (uint8_t)(1 << (7 - (b & 7)));
                return b;
            }
        }
        return -1;
    }

    std::string callsign(const uint8_t* me) {
        static const char* CHARSET = "#ABCDEFGHIJKLMNOPQRSTUVWXYZ##### ###############0123456789######";
        std::string s;
        for (int i = 0; i < 8; i++) {
            char c = CHARSET[getBits(me, 9 + 6 * i, 14 + 6 * i)];
            if (c != '#') { s += c; }
        }
        while (!s.empty() && s.back() == ' ') { s.pop_back(); }
        return s;
    }

    int modeAToModeC(uint32_t modeA) {
        // modeA layout: A4 A2 A1 in 0x4000/0x2000/0x1000, B in 0x0400/0x0200/0x0100,
        // C in 0x0040/0x0020/0x0010, D in 0x0004/0x0002/0x0001
        if ((modeA & 0xffff8889) || (modeA & 0x00f0) == 0) { return INT_MIN; }
        unsigned oneHundreds = 0, fiveHundreds = 0;
        if (modeA & 0x0010) { oneHundreds ^= 7; }
        if (modeA & 0x0020) { oneHundreds ^= 3; }
        if (modeA & 0x0040) { oneHundreds ^= 1; }
        if ((oneHundreds & 5) == 5) { oneHundreds ^= 2; }
        if (oneHundreds > 5) { return INT_MIN; }
        if (modeA & 0x0002) { fiveHundreds ^= 0xff; }
        if (modeA & 0x0004) { fiveHundreds ^= 0x7f; }
        if (modeA & 0x1000) { fiveHundreds ^= 0x3f; }
        if (modeA & 0x2000) { fiveHundreds ^= 0x1f; }
        if (modeA & 0x4000) { fiveHundreds ^= 0x0f; }
        if (modeA & 0x0100) { fiveHundreds ^= 0x07; }
        if (modeA & 0x0200) { fiveHundreds ^= 0x03; }
        if (modeA & 0x0400) { fiveHundreds ^= 0x01; }
        if (fiveHundreds & 1) { oneHundreds = 6 - oneHundreds; }
        return (int)(fiveHundreds * 5 + oneHundreds) - 13;
    }

    // 13-bit identity/altitude field order: C1 A1 C2 A2 C4 A4 X B1 D1 B2 D2 B4 D4
    static uint32_t id13ToModeA(uint32_t f) {
        auto bit = [&](int pos) { return (f >> (13 - pos)) & 1; };   // pos 1..13
        uint32_t a = 0;
        if (bit(1)) { a |= 0x0010; }   // C1
        if (bit(2)) { a |= 0x1000; }   // A1
        if (bit(3)) { a |= 0x0020; }   // C2
        if (bit(4)) { a |= 0x2000; }   // A2
        if (bit(5)) { a |= 0x0040; }   // C4
        if (bit(6)) { a |= 0x4000; }   // A4
        if (bit(8)) { a |= 0x0100; }   // B1
        if (bit(9)) { a |= 0x0001; }   // D1
        if (bit(10)) { a |= 0x0200; }  // B2
        if (bit(11)) { a |= 0x0002; }  // D2
        if (bit(12)) { a |= 0x0400; }  // B4
        if (bit(13)) { a |= 0x0004; }  // D4
        return a;
    }

    int squawk(uint32_t id13) {
        uint32_t a = id13ToModeA(id13);
        int A = (a >> 12) & 7, B = (a >> 8) & 7, C = (a >> 4) & 7, D = a & 7;
        return A * 1000 + B * 100 + C * 10 + D;
    }

    int altitudeAc13(uint32_t ac) {
        if (ac == 0) { return INT_MIN; }
        bool m = (ac >> 6) & 1;   // bit 7
        bool q = (ac >> 4) & 1;   // bit 9
        if (m) { return INT_MIN; } // metric altitude: rare, not handled
        if (q) {
            uint32_t n = ((ac & 0x1f80) >> 2) | ((ac & 0x0020) >> 1) | (ac & 0x000f);
            return (int)n * 25 - 1000;
        }
        int c = modeAToModeC(id13ToModeA(ac));
        return c == INT_MIN ? INT_MIN : c * 100;
    }

    int altitudeEs12(uint32_t alt) {
        if (alt == 0) { return INT_MIN; }
        bool q = (alt >> 4) & 1;   // bit 8 of 12
        if (q) {
            uint32_t n = ((alt & 0x0fe0) >> 1) | (alt & 0x000f);
            return (int)n * 25 - 1000;
        }
        // Gillham: insert the (zero) M bit to rebuild the 13-bit field
        uint32_t ac13 = ((alt & 0x0fc0) << 1) | (alt & 0x003f);
        int c = modeAToModeC(id13ToModeA(ac13));
        return c == INT_MIN ? INT_MIN : c * 100;
    }

    // ---- CPR ----

    int cprNL(double lat) {
        if (lat < 0) { lat = -lat; }
        if (lat == 0) { return 59; }
        if (lat == 87) { return 2; }
        if (lat > 87) { return 1; }
        const double NZ = 15.0;
        double a = 1.0 - std::cos(PI / (2.0 * NZ));
        double b = std::pow(std::cos(PI / 180.0 * lat), 2.0);
        return (int)std::floor(2.0 * PI / std::acos(1.0 - a / b));
    }

    static double modPos(double a, double b) {
        double r = std::fmod(a, b);
        return r < 0 ? r + b : r;
    }

    bool cprGlobal(int latE, int lonE, int latO, int lonO, bool oddNewest, double& lat, double& lon) {
        const double S = 131072.0;
        double yE = latE / S, yO = latO / S, xE = lonE / S, xO = lonO / S;
        double dE = 360.0 / 60.0, dO = 360.0 / 59.0;
        double j = std::floor(59.0 * yE - 60.0 * yO + 0.5);
        double latEven = dE * (modPos(j, 60.0) + yE);
        double latOdd = dO * (modPos(j, 59.0) + yO);
        if (latEven >= 270.0) { latEven -= 360.0; }
        if (latOdd >= 270.0) { latOdd -= 360.0; }
        if (latEven < -90 || latEven > 90 || latOdd < -90 || latOdd > 90) { return false; }
        if (cprNL(latEven) != cprNL(latOdd)) { return false; }   // the pair straddles a zone boundary

        lat = oddNewest ? latOdd : latEven;
        int nl = cprNL(lat);
        double m = std::floor(xE * (nl - 1) - xO * nl + 0.5);
        int ni = std::max(oddNewest ? nl - 1 : nl, 1);
        lon = (360.0 / ni) * (modPos(m, ni) + (oddNewest ? xO : xE));
        if (lon >= 180.0) { lon -= 360.0; }
        return true;
    }

    void cprLocal(double refLat, double refLon, int latCpr, int lonCpr, bool odd, double& lat, double& lon) {
        const double S = 131072.0;
        int i = odd ? 1 : 0;
        double y = latCpr / S, x = lonCpr / S;
        double dLat = 360.0 / (60.0 - i);
        double j = std::floor(refLat / dLat) + std::floor(0.5 + modPos(refLat, dLat) / dLat - y);
        lat = dLat * (j + y);
        int nl = cprNL(lat) - i;
        double dLon = nl > 0 ? 360.0 / nl : 360.0;
        double m = std::floor(refLon / dLon) + std::floor(0.5 + modPos(refLon, dLon) / dLon - x);
        lon = dLon * (m + x);
    }

    void cprEncode(double lat, double lon, bool odd, int& latCpr, int& lonCpr) {
        const double S = 131072.0;
        int i = odd ? 1 : 0;
        double dLat = 360.0 / (60.0 - i);
        double yz = std::floor(S * modPos(lat, dLat) / dLat + 0.5);
        double rlat = dLat * (yz / S + std::floor(lat / dLat));
        int nl = cprNL(rlat) - i;
        double dLon = nl > 0 ? 360.0 / nl : 360.0;
        double xz = std::floor(S * modPos(lon, dLon) / dLon + 0.5);
        latCpr = (int)modPos(yz, S);
        lonCpr = (int)modPos(xz, S);
    }

    // ---- Message decoding ----

    static void decodeExtendedSquitter(const uint8_t* msg, Message& m) {
        const uint8_t* me = msg + 4;   // ME field: bits 33-88 of the frame
        auto meBits = [&](int a, int b) { return getBits(me, a, b); };
        int tc = (int)meBits(1, 5);
        m.typeCode = tc;

        if (tc >= 1 && tc <= 4) {
            m.category = tc * 10 + (int)meBits(6, 8);   // e.g. A3 -> 43 (category set D=1..A=4)
            m.callsign = callsign(me);
        }
        else if ((tc >= 9 && tc <= 18) || (tc >= 20 && tc <= 22)) {
            int alt = altitudeEs12(meBits(9, 20));
            if (tc >= 20) {
                // GNSS height in metres -> feet
                uint32_t h = meBits(9, 20);
                alt = h ? (int)std::lround(h * 3.28084) : INT_MIN;
                m.altitudeGnss = true;
            }
            if (alt != INT_MIN) {
                m.hasAltitude = true;
                m.altitudeFt = alt;
            }
            m.cprOdd = meBits(22, 22) != 0;
            m.cprLat = (int)meBits(23, 39);
            m.cprLon = (int)meBits(40, 56);
            m.hasPosition = true;
        }
        else if (tc >= 5 && tc <= 8) {
            // Surface position: only the ground flag is used (surface CPR needs a reference)
            m.onGround = true;
        }
        else if (tc == 19) {
            int st = (int)meBits(6, 8);
            if (st == 1 || st == 2) {
                int mult = (st == 2) ? 4 : 1;
                int vew = (int)meBits(15, 24), vns = (int)meBits(26, 35);
                if (vew && vns) {
                    double ve = (vew - 1) * mult * (meBits(14, 14) ? -1.0 : 1.0);
                    double vn = (vns - 1) * mult * (meBits(25, 25) ? -1.0 : 1.0);
                    m.groundSpeedKt = std::sqrt(ve * ve + vn * vn);
                    m.trackDeg = modPos(std::atan2(ve, vn) * 180.0 / PI, 360.0);
                    m.hasVelocity = true;
                }
            }
            else if (st == 3 || st == 4) {
                int mult = (st == 4) ? 4 : 1;
                if (meBits(14, 14)) { m.headingDeg = meBits(15, 24) * 360.0 / 1024.0; }
                int as = (int)meBits(26, 35);
                if (as) {
                    m.airspeedKt = (as - 1) * mult;
                    m.airspeedTrue = meBits(25, 25) != 0;
                }
                m.hasVelocity = m.headingDeg >= 0 || m.airspeedKt >= 0;
            }
            int vr = (int)meBits(38, 46);
            if (vr) {
                m.hasVerticalRate = true;
                m.verticalRateFpm = (vr - 1) * 64 * (meBits(37, 37) ? -1 : 1);
            }
        }
        else if (tc == 28) {
            if (meBits(6, 8) == 1) {
                m.emergency = (int)meBits(9, 11);
                uint32_t id = meBits(12, 24);
                if (id) {
                    m.hasSquawk = true;
                    m.squawk = squawk(id);
                }
            }
        }
    }

    // Bits of the MB field, counted from 1
    static uint32_t mbBits(const uint8_t* mb, int first, int last) {
        uint32_t v = 0;
        for (int i = first; i <= last; i++) { v = v << 1 | ((mb[(i - 1) / 8] >> (7 - (i - 1) % 8)) & 1); }
        return v;
    }
    // A field with a status bit: when the status is 0 the value bits must be 0 too
    static bool statusOk(const uint8_t* mb, int status, int first, int last) { return mbBits(mb, status, status) || mbBits(mb, first, last) == 0; }
    static double signedVal(const uint8_t* mb, int sign, int first, int last, double lsb) {
        double v = mbBits(mb, first, last) * lsb;
        if (mbBits(mb, sign, sign)) { v -= (1u << (last - first + 1)) * lsb; }
        return v;
    }

    void decodeCommB(const uint8_t* mb, Message& m) {
        bool zero = true;
        for (int i = 0; i < 7; i++) { zero = zero && mb[i] == 0; }
        if (zero) { return; }

        // 2,0: aircraft identification
        if (mbBits(mb, 1, 8) == 0x20) {
            static const char* cs = "#ABCDEFGHIJKLMNOPQRSTUVWXYZ##### ###############0123456789######";
            std::string id;
            bool ok = true;
            for (int i = 0; i < 8; i++) {
                char c = cs[mbBits(mb, 9 + 6 * i, 14 + 6 * i)];
                ok = ok && c != '#';
                id += c;
            }
            while (!id.empty() && id.back() == ' ') { id.pop_back(); }
            if (ok && !id.empty() && id[0] != ' ') {
                m.bds = 0x20;
                m.callsign = id;
            }
            return;
        }

        // 4,0: selected vertical intention
        bool is40 = statusOk(mb, 1, 2, 13) && statusOk(mb, 14, 15, 26) && statusOk(mb, 27, 28, 39) && mbBits(mb, 40, 47) == 0 &&
                    statusOk(mb, 48, 49, 51) && mbBits(mb, 52, 53) == 0 && statusOk(mb, 54, 55, 56);
        int mcp = mbBits(mb, 1, 1) ? (int)mbBits(mb, 2, 13) * 16 : -1;
        int fms = mbBits(mb, 14, 14) ? (int)mbBits(mb, 15, 26) * 16 : -1;
        double baro = mbBits(mb, 27, 27) ? mbBits(mb, 28, 39) * 0.1 + 800.0 : -1;
        is40 = is40 && (mcp >= 0 || fms >= 0) && mcp <= 50000 && fms <= 50000 && (baro < 0 || (baro > 900 && baro < 1100));
        if (is40) {
            m.bds = 0x40;
            m.selectedAltFt = mcp >= 0 ? mcp : fms;
            return;
        }

        // 5,0: track and turn
        bool s50 = statusOk(mb, 1, 2, 11) && statusOk(mb, 12, 13, 23) && statusOk(mb, 24, 25, 34) && statusOk(mb, 35, 36, 45) && statusOk(mb, 46, 47, 56);
        double roll = signedVal(mb, 2, 3, 11, 45.0 / 256.0);
        double trk = signedVal(mb, 13, 14, 23, 90.0 / 512.0);
        if (trk < 0) { trk += 360.0; }
        double gs = mbBits(mb, 25, 34) * 2.0, tas = mbBits(mb, 47, 56) * 2.0;
        bool ok50 = s50 && mbBits(mb, 1, 1) && mbBits(mb, 24, 24) && mbBits(mb, 46, 46) && std::abs(roll) <= 50.0 && gs > 50 && gs <= 600 &&
                    tas > 50 && tas <= 500 && std::abs(gs - tas) < 200;

        // 6,0: heading and speed
        bool s60 = statusOk(mb, 1, 2, 12) && statusOk(mb, 13, 14, 23) && statusOk(mb, 24, 25, 34) && statusOk(mb, 35, 36, 45) && statusOk(mb, 46, 47, 56);
        double hdg = signedVal(mb, 2, 3, 12, 90.0 / 512.0);
        if (hdg < 0) { hdg += 360.0; }
        double ias = mbBits(mb, 14, 23), mach = mbBits(mb, 25, 34) * 2.048 / 512.0;
        double vr1 = signedVal(mb, 36, 37, 45, 32.0), vr2 = signedVal(mb, 47, 48, 56, 32.0);
        bool ok60 = s60 && mbBits(mb, 13, 13) && mbBits(mb, 24, 24) && ias > 50 && ias <= 500 && mach > 0.1 && mach <= 1.0 &&
                    (!mbBits(mb, 35, 35) || std::abs(vr1) <= 6000) && (!mbBits(mb, 46, 46) || std::abs(vr2) <= 6000);
        // IAS and Mach must roughly agree: at any height, Mach/IAS lies between about 1/660 (sea level) and 1/190 (45,000 ft)
        ok60 = ok60 && mach / ias > 1.0 / 700.0 && mach / ias < 1.0 / 180.0;

        if (ok50 == ok60) { return; }
        if (ok50) {
            m.bds = 0x50;
            m.rollDeg = roll;
            m.tasKt = tas;
            m.hasVelocity = true;
            m.groundSpeedKt = gs;
            m.trackDeg = trk;
        }
        else {
            m.bds = 0x60;
            m.iasKt = ias;
            m.mach = mach;
            if (mbBits(mb, 1, 1)) { m.magHeadingDeg = hdg; }
        }
    }

    Message decode(const uint8_t* msg, uint32_t addressFromParity) {
        Message m;
        m.df = (int)getBits(msg, 1, 5);
        switch (m.df) {
        case 17:
        case 18:
            if (m.df == 18 && getBits(msg, 6, 8) != 0) { return m; }   // only CF=0 carries an ICAO address
            m.icao = getBits(msg, 9, 32);
            m.valid = true;
            decodeExtendedSquitter(msg, m);
            break;
        case 11:
            m.icao = getBits(msg, 9, 32);
            m.valid = true;
            break;
        case 0:
        case 4:
        case 16:
        case 20: {
            m.icao = addressFromParity;
            m.valid = true;
            int alt = altitudeAc13(getBits(msg, 20, 32));
            if (alt != INT_MIN) {
                m.hasAltitude = true;
                m.altitudeFt = alt;
            }
            if (m.df == 4 || m.df == 20) { m.onGround = (getBits(msg, 6, 8) == 1); }
            if (m.df == 20) { decodeCommB(msg + 4, m); }
            break;
        }
        case 5:
        case 21: {
            m.icao = addressFromParity;
            m.valid = true;
            uint32_t id = getBits(msg, 20, 32);
            if (id) {
                m.hasSquawk = true;
                m.squawk = squawk(id);
            }
            m.onGround = (getBits(msg, 6, 8) == 1);
            if (m.df == 21) { decodeCommB(msg + 4, m); }
            break;
        }
        default:
            break;
        }
        return m;
    }

    const char* emergencyName(int e) {
        static const char* names[] = { "", "General emergency", "Medical", "Minimum fuel", "No communications",
                                       "Unlawful interference", "Downed aircraft", "" };
        return names[e & 7];
    }

    const char* countryForIcao(uint32_t a) {
        struct R { uint32_t lo, hi; const char* name; };
        // Larger national blocks from the ICAO 24-bit address allocation (Annex 10 Vol III)
        static const R table[] = {
            { 0x400000, 0x43ffff, "United Kingdom" }, { 0x4ca000, 0x4cafff, "Ireland" },
            { 0x3c0000, 0x3fffff, "Germany" }, { 0x380000, 0x3bffff, "France" },
            { 0x480000, 0x487fff, "Netherlands" }, { 0x448000, 0x44ffff, "Belgium" },
            { 0x340000, 0x37ffff, "Spain" }, { 0x300000, 0x33ffff, "Italy" },
            { 0x4b0000, 0x4b7fff, "Switzerland" }, { 0x440000, 0x447fff, "Austria" },
            { 0x458000, 0x45ffff, "Denmark" }, { 0x4a8000, 0x4affff, "Sweden" },
            { 0x478000, 0x47ffff, "Norway" }, { 0x460000, 0x467fff, "Finland" },
            { 0x488000, 0x48ffff, "Poland" }, { 0x490000, 0x497fff, "Portugal" },
            { 0x498000, 0x49ffff, "Czechia" }, { 0x470000, 0x477fff, "Hungary" },
            { 0x468000, 0x46ffff, "Greece" }, { 0x4b8000, 0x4bffff, "Turkey" },
            { 0x4cc000, 0x4ccfff, "Iceland" }, { 0x4d0000, 0x4d03ff, "Luxembourg" },
            { 0x4d2000, 0x4d23ff, "Malta" }, { 0x100000, 0x1fffff, "Russia" },
            { 0xa00000, 0xafffff, "United States" }, { 0xc00000, 0xc3ffff, "Canada" },
            { 0x780000, 0x7bffff, "China" }, { 0x7c0000, 0x7fffff, "Australia" },
            { 0x840000, 0x87ffff, "Japan" }, { 0x800000, 0x83ffff, "India" },
            { 0x896000, 0x896fff, "United Arab Emirates" }, { 0x06a000, 0x06a3ff, "Qatar" },
            { 0x710000, 0x717fff, "Saudi Arabia" }, { 0x738000, 0x73ffff, "Israel" },
            { 0xe40000, 0xe7ffff, "Brazil" }, { 0x0d0000, 0x0d7fff, "Mexico" },
            { 0x880000, 0x887fff, "Thailand" }, { 0x750000, 0x757fff, "Malaysia" },
            { 0x768000, 0x76ffff, "Singapore" }, { 0xc80000, 0xc87fff, "New Zealand" },
            { 0x008000, 0x00ffff, "South Africa" }, { 0x4c0000, 0x4c7fff, "Serbia" },
        };
        for (const auto& r : table) {
            if (a >= r.lo && a <= r.hi) { return r.name; }
        }
        return "";
    }
}
