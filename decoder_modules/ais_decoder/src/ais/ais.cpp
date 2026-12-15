#include "ais.h"
#include <cstdio>

namespace ais {
    uint16_t crc16(const uint8_t* data, int len) {
        uint16_t crc = 0xFFFF;
        for (int i = 0; i < len; i++) {
            crc ^= data[i];
            for (int b = 0; b < 8; b++) { crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0x8408) : (uint16_t)(crc >> 1); }
        }
        return crc;
    }

    uint32_t getBits(const std::vector<uint8_t>& p, int start, int len) {
        uint32_t v = 0;
        for (int i = start; i < start + len; i++) {
            int bit = ((size_t)(i >> 3) < p.size()) ? (p[i >> 3] >> (7 - (i & 7))) & 1 : 0;
            v = (v << 1) | (uint32_t)bit;
        }
        return v;
    }

    int32_t getSigned(const std::vector<uint8_t>& p, int start, int len) {
        uint32_t v = getBits(p, start, len);
        if (v & (1u << (len - 1))) { return (int32_t)v - (int32_t)(1u << len); }
        return (int32_t)v;
    }

    std::string getText(const std::vector<uint8_t>& p, int start, int len) {
        std::string s;
        for (int i = 0; i + 6 <= len; i += 6) {
            int c = (int)getBits(p, start + i, 6);
            s += (char)(c < 32 ? c + 64 : c);
        }
        // '@' is padding; trim it and trailing spaces
        size_t at = s.find('@');
        if (at != std::string::npos) { s.resize(at); }
        while (!s.empty() && s.back() == ' ') { s.pop_back(); }
        while (!s.empty() && s.front() == ' ') { s.erase(s.begin()); }
        return s;
    }

    std::string armour(const std::vector<uint8_t>& payload, int bits, int& fillBits) {
        std::string s;
        int chars = (bits + 5) / 6;
        fillBits = chars * 6 - bits;
        for (int i = 0; i < chars; i++) {
            int v = (int)getBits(payload, i * 6, 6);
            if (i * 6 + 6 > bits) { v &= ~((1 << fillBits) - 1); }
            v += 48;
            if (v > 87) { v += 8; }
            s += (char)v;
        }
        return s;
    }

    std::vector<uint8_t> dearmour(const std::string& s, int fillBits, int& bits) {
        std::vector<uint8_t> p((s.size() * 6 + 7) / 8, 0);
        int pos = 0;
        for (char ch : s) {
            int v = (int)ch - 48;
            if (v > 40) { v -= 8; }
            for (int b = 5; b >= 0; b--, pos++) {
                if ((v >> b) & 1) { p[pos >> 3] |= (uint8_t)(0x80 >> (pos & 7)); }
            }
        }
        bits = pos - fillBits;
        return p;
    }

    std::vector<std::string> toNmea(const std::vector<uint8_t>& payload, int bits, char channel, int seqId) {
        int fill;
        std::string body = armour(payload, bits, fill);
        const size_t MAXC = 60;
        int parts = (int)((body.size() + MAXC - 1) / MAXC);
        if (parts < 1) { parts = 1; }
        std::vector<std::string> out;
        for (int i = 0; i < parts; i++) {
            std::string chunk = body.substr(i * MAXC, MAXC);
            char seq[8] = "";
            if (parts > 1) { snprintf(seq, sizeof(seq), "%d", seqId % 10); }
            char head[64];
            snprintf(head, sizeof(head), "AIVDM,%d,%d,%s,%c,", parts, i + 1, seq, channel);
            std::string s = std::string(head) + chunk + "," + std::to_string(i == parts - 1 ? fill : 0);
            uint8_t cs = 0;
            for (char c : s) { cs ^= (uint8_t)c; }
            char tail[8];
            snprintf(tail, sizeof(tail), "*%02X", cs);
            out.push_back("!" + s + tail);
        }
        return out;
    }

    // Longitude/latitude in 1/10000 minute; 181 / 91 degrees mean "not available"
    static bool position(const std::vector<uint8_t>& p, int lonStart, int lonBits, int latStart, int latBits, double scale, double& lat, double& lon) {
        lon = getSigned(p, lonStart, lonBits) / scale;
        lat = getSigned(p, latStart, latBits) / scale;
        return lon >= -180.0 && lon <= 180.0 && lat >= -90.0 && lat <= 90.0 && !(lat == 0.0 && lon == 0.0);
    }

    static void velocity(Message& m, const std::vector<uint8_t>& p, int sog, int cog, int hdg) {
        uint32_t s = getBits(p, sog, 10), c = getBits(p, cog, 12), h = getBits(p, hdg, 9);
        if (s != 1023) { m.sogKt = s / 10.0; }
        if (c < 3600) { m.cogDeg = c / 10.0; }
        if (h < 360) { m.headingDeg = (int)h; }
    }

    static void dimensions(Message& m, const std::vector<uint8_t>& p, int start) {
        m.dimBow = (int)getBits(p, start, 9);
        m.dimStern = (int)getBits(p, start + 9, 9);
        m.dimPort = (int)getBits(p, start + 18, 6);
        m.dimStarboard = (int)getBits(p, start + 24, 6);
    }

    Message decode(const std::vector<uint8_t>& p, int bits) {
        Message m;
        m.bits = bits;
        if (bits < 38) { return m; }
        m.type = (int)getBits(p, 0, 6);
        m.mmsi = getBits(p, 8, 30);
        switch (m.type) {
        case 1:
        case 2:
        case 3:
            if (bits < 168) { return m; }
            m.navStatus = (int)getBits(p, 38, 4);
            m.rot = getSigned(p, 42, 8);
            m.accurate = getBits(p, 60, 1);
            m.hasPosition = position(p, 61, 28, 89, 27, 600000.0, m.lat, m.lon);
            velocity(m, p, 50, 116, 128);
            break;
        case 4:
        case 11:
            if (bits < 168) { return m; }
            m.year = (int)getBits(p, 38, 14);
            m.month = (int)getBits(p, 52, 4);
            m.day = (int)getBits(p, 56, 5);
            m.hour = (int)getBits(p, 61, 5);
            m.minute = (int)getBits(p, 66, 6);
            m.second = (int)getBits(p, 72, 6);
            m.accurate = getBits(p, 78, 1);
            m.hasPosition = position(p, 79, 28, 107, 27, 600000.0, m.lat, m.lon);
            break;
        case 5:
            if (bits < 420) { return m; }
            m.imo = (int)getBits(p, 40, 30);
            m.callsign = getText(p, 70, 42);
            m.name = getText(p, 112, 120);
            m.shipType = (int)getBits(p, 232, 8);
            dimensions(m, p, 240);
            m.etaMonth = (int)getBits(p, 274, 4);
            m.etaDay = (int)getBits(p, 278, 5);
            m.etaHour = (int)getBits(p, 283, 5);
            m.etaMinute = (int)getBits(p, 288, 6);
            m.draughtM = getBits(p, 294, 8) / 10.0;
            m.destination = getText(p, 302, 120);
            break;
        case 9:   // SAR aircraft: SOG in whole knots
            if (bits < 168) { return m; }
            {
                uint32_t s = getBits(p, 50, 10), c = getBits(p, 116, 12);
                if (s != 1023) { m.sogKt = s; }
                if (c < 3600) { m.cogDeg = c / 10.0; }
            }
            m.accurate = getBits(p, 60, 1);
            m.hasPosition = position(p, 61, 28, 89, 27, 600000.0, m.lat, m.lon);
            break;
        case 18:
        case 19:
            if (bits < 168) { return m; }
            m.accurate = getBits(p, 56, 1);
            m.hasPosition = position(p, 57, 28, 85, 27, 600000.0, m.lat, m.lon);
            velocity(m, p, 46, 112, 124);
            if (m.type == 19 && bits >= 306) {
                m.name = getText(p, 143, 120);
                m.shipType = (int)getBits(p, 263, 8);
                dimensions(m, p, 271);
            }
            break;
        case 21:
            if (bits < 272) { return m; }
            m.aidType = (int)getBits(p, 38, 5);
            m.name = getText(p, 43, 120);
            m.accurate = getBits(p, 163, 1);
            m.hasPosition = position(p, 164, 28, 192, 27, 600000.0, m.lat, m.lon);
            dimensions(m, p, 219);
            break;
        case 24:
            if (bits < 160) { return m; }
            m.partNumber = (int)getBits(p, 38, 2);
            if (m.partNumber == 0) { m.name = getText(p, 40, 120); }
            else if (m.partNumber == 1) {
                m.shipType = (int)getBits(p, 40, 8);
                m.callsign = getText(p, 90, 42);
                dimensions(m, p, 132);
            }
            break;
        case 27:
            if (bits < 96) { return m; }
            m.accurate = getBits(p, 38, 1);
            m.navStatus = (int)getBits(p, 40, 4);
            m.hasPosition = position(p, 44, 18, 62, 17, 600.0, m.lat, m.lon);
            {
                uint32_t s = getBits(p, 79, 6), c = getBits(p, 85, 9);
                if (s != 63) { m.sogKt = s; }
                if (c != 511) { m.cogDeg = c; }
            }
            break;
        default:
            break;
        }
        m.valid = m.mmsi != 0;
        return m;
    }

    const char* messageTypeName(int type) {
        switch (type) {
        case 1: case 2: case 3: return "Position report (class A)";
        case 4: return "Base station report";
        case 5: return "Static and voyage data";
        case 6: return "Addressed binary";
        case 7: return "Binary acknowledge";
        case 8: return "Broadcast binary";
        case 9: return "SAR aircraft position";
        case 10: return "UTC inquiry";
        case 11: return "UTC response";
        case 12: return "Addressed safety message";
        case 14: return "Safety broadcast";
        case 15: return "Interrogation";
        case 16: return "Assignment";
        case 17: return "DGNSS broadcast";
        case 18: return "Position report (class B)";
        case 19: return "Extended class B report";
        case 20: return "Data link management";
        case 21: return "Aid to navigation";
        case 22: return "Channel management";
        case 24: return "Static data (class B)";
        case 27: return "Long-range position";
        default: return "Other";
        }
    }

    const char* navStatusName(int s) {
        static const char* names[] = { "Under way (engine)", "At anchor", "Not under command", "Restricted manoeuvrability",
                                       "Constrained by draught", "Moored", "Aground", "Fishing", "Under way (sail)", "Reserved (HSC)",
                                       "Reserved (WIG)", "Towing astern", "Pushing / towing", "Reserved", "AIS-SART active", "" };
        return (s >= 0 && s < 16) ? names[s] : "";
    }

    std::string shipTypeName(int t) {
        if (t <= 0 || t > 99) { return ""; }
        switch (t) {
        case 30: return "Fishing";
        case 31: case 32: return "Towing";
        case 33: return "Dredging";
        case 34: return "Diving";
        case 35: return "Military";
        case 36: return "Sailing";
        case 37: return "Pleasure craft";
        case 50: return "Pilot";
        case 51: return "Search and rescue";
        case 52: return "Tug";
        case 53: return "Port tender";
        case 54: return "Anti-pollution";
        case 55: return "Law enforcement";
        case 58: return "Medical transport";
        default: break;
        }
        switch (t / 10) {
        case 2: return "Wing in ground";
        case 4: return "High-speed craft";
        case 6: return "Passenger";
        case 7: return "Cargo";
        case 8: return "Tanker";
        case 9: return "Other";
        default: return "Type " + std::to_string(t);
        }
    }

    const char* aidTypeName(int t) {
        if (t >= 1 && t <= 3) { return "Reference point / RACON / structure"; }
        if (t >= 5 && t <= 19) { return "Fixed beacon"; }
        if (t >= 20 && t <= 31) { return "Floating buoy"; }
        return "Aid to navigation";
    }

    struct Mid { int mid; const char* country; };
    static const Mid MIDS[] = {
        { 201, "Albania" }, { 205, "Belgium" }, { 209, "Cyprus" }, { 210, "Cyprus" }, { 211, "Germany" }, { 212, "Cyprus" },
        { 215, "Malta" }, { 218, "Germany" }, { 219, "Denmark" }, { 220, "Denmark" }, { 224, "Spain" }, { 225, "Spain" },
        { 226, "France" }, { 227, "France" }, { 228, "France" }, { 229, "Malta" }, { 230, "Finland" }, { 231, "Faroe Islands" },
        { 232, "United Kingdom" }, { 233, "United Kingdom" }, { 234, "United Kingdom" }, { 235, "United Kingdom" },
        { 236, "Gibraltar" }, { 237, "Greece" }, { 238, "Croatia" }, { 239, "Greece" }, { 240, "Greece" }, { 241, "Greece" },
        { 244, "Netherlands" }, { 245, "Netherlands" }, { 246, "Netherlands" }, { 247, "Italy" }, { 248, "Malta" },
        { 249, "Malta" }, { 250, "Ireland" }, { 251, "Iceland" }, { 253, "Luxembourg" }, { 255, "Portugal (Madeira)" },
        { 256, "Malta" }, { 257, "Norway" }, { 258, "Norway" }, { 259, "Norway" }, { 261, "Poland" }, { 263, "Portugal" },
        { 265, "Sweden" }, { 266, "Sweden" }, { 271, "Turkey" }, { 272, "Ukraine" }, { 273, "Russia" }, { 275, "Latvia" },
        { 276, "Estonia" }, { 277, "Lithuania" }, { 304, "Antigua and Barbuda" }, { 305, "Antigua and Barbuda" },
        { 308, "Bahamas" }, { 309, "Bahamas" }, { 311, "Bahamas" }, { 316, "Canada" }, { 319, "Cayman Islands" },
        { 338, "United States" }, { 341, "St Kitts and Nevis" }, { 351, "Panama" }, { 352, "Panama" }, { 353, "Panama" },
        { 354, "Panama" }, { 355, "Panama" }, { 356, "Panama" }, { 357, "Panama" }, { 366, "United States" },
        { 367, "United States" }, { 368, "United States" }, { 369, "United States" }, { 370, "Panama" }, { 371, "Panama" },
        { 372, "Panama" }, { 373, "Panama" }, { 374, "Panama" }, { 375, "St Vincent" }, { 376, "St Vincent" },
        { 377, "St Vincent" }, { 412, "China" }, { 413, "China" }, { 414, "China" }, { 416, "Taiwan" }, { 419, "India" },
        { 431, "Japan" }, { 432, "Japan" }, { 440, "South Korea" }, { 441, "South Korea" }, { 477, "Hong Kong" },
        { 503, "Australia" }, { 512, "New Zealand" }, { 525, "Indonesia" }, { 533, "Malaysia" }, { 538, "Marshall Islands" },
        { 548, "Philippines" }, { 563, "Singapore" }, { 564, "Singapore" }, { 565, "Singapore" }, { 566, "Singapore" },
        { 567, "Thailand" }, { 574, "Vietnam" }, { 577, "Vanuatu" }, { 620, "Comoros" }, { 636, "Liberia" }, { 637, "Liberia" },
        { 667, "Sierra Leone" }, { 710, "Brazil" }, { 725, "Chile" },
    };

    const char* countryForMmsi(uint32_t mmsi) {
        // The MID (three digits) sits in a different place depending on the station type
        int mid = -1;
        if (mmsi >= 200000000 && mmsi < 800000000) { mid = (int)(mmsi / 1000000); }               // MIDxxxxxx ships
        else if (mmsi >= 1000000 && mmsi < 10000000) { mid = (int)(mmsi / 10000); }               // 00MIDxxxx coast stations
        else if (mmsi >= 980000000 && mmsi < 1000000000) { mid = (int)(mmsi / 10000) % 1000; }    // 98/99MIDxxxx
        else if (mmsi >= 111000000 && mmsi < 112000000) { mid = (int)(mmsi / 1000) % 1000; }      // 111MIDxxx SAR aircraft
        else if (mmsi >= 800000000 && mmsi < 900000000) { mid = (int)(mmsi / 100000) % 1000; }    // 8MIDxxxxx handhelds
        for (const auto& m : MIDS) {
            if (m.mid == mid) { return m.country; }
        }
        return "";
    }

    const char* stationKind(uint32_t mmsi, int lastType) {
        if (lastType == 4 || lastType == 11 || mmsi < 10000000) { return "Base station"; }
        if (lastType == 21 || mmsi / 10000000 == 99) { return "Aid to navigation"; }
        if (lastType == 9 || mmsi / 1000000 == 111) { return "SAR aircraft"; }
        if (mmsi / 1000000 == 970) { return "AIS-SART"; }
        if (mmsi / 1000000 == 972) { return "MOB device"; }
        if (mmsi / 1000000 == 974) { return "EPIRB"; }
        if (lastType == 18 || lastType == 19 || lastType == 24) { return "Class B"; }
        return "Class A";
    }
}
