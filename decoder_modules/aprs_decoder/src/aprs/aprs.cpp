#include "aprs.h"
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstring>

namespace aprs {
    static bool digit(char c) { return c >= '0' && c <= '9'; }

    // "4903.50N" (spaces allowed for position ambiguity)
    static bool parseLat(const std::string& s, size_t p, double& lat) {
        if (p + 8 > s.size()) { return false; }
        char buf[9];
        for (int i = 0; i < 7; i++) { buf[i] = s[p + i] == ' ' ? '0' : s[p + i]; }
        buf[7] = 0;
        if (!digit(buf[0]) || !digit(buf[1]) || !digit(buf[2]) || !digit(buf[3]) || buf[4] != '.' || !digit(buf[5]) || !digit(buf[6])) { return false; }
        double deg = (buf[0] - '0') * 10 + (buf[1] - '0');
        double min = atof(buf + 2);
        char h = s[p + 7];
        if ((h != 'N' && h != 'S') || deg > 90 || min >= 60) { return false; }
        lat = (deg + min / 60.0) * (h == 'S' ? -1 : 1);
        return true;
    }

    // "07201.75W"
    static bool parseLon(const std::string& s, size_t p, double& lon) {
        if (p + 9 > s.size()) { return false; }
        char buf[10];
        for (int i = 0; i < 8; i++) { buf[i] = s[p + i] == ' ' ? '0' : s[p + i]; }
        buf[8] = 0;
        for (int i : { 0, 1, 2, 3, 4, 6, 7 }) {
            if (!digit(buf[i])) { return false; }
        }
        if (buf[5] != '.') { return false; }
        double deg = (buf[0] - '0') * 100 + (buf[1] - '0') * 10 + (buf[2] - '0');
        double min = atof(buf + 3);
        char h = s[p + 8];
        if ((h != 'E' && h != 'W') || deg > 180 || min >= 60) { return false; }
        lon = (deg + min / 60.0) * (h == 'W' ? -1 : 1);
        return true;
    }

    static int b91(const std::string& s, size_t p, int n) {
        int v = 0;
        for (int i = 0; i < n; i++) {
            int c = (unsigned char)s[p + i] - 33;
            if (c < 0 || c > 90) { return -1; }
            v = v * 91 + c;
        }
        return v;
    }

    // Altitude "/A=001234" anywhere in the comment, and course/speed "088/036" at its start
    static void parseExtensions(Packet& pk) {
        std::string& c = pk.comment;
        if (c.size() >= 7 && digit(c[0]) && digit(c[1]) && digit(c[2]) && c[3] == '/' && digit(c[4]) && digit(c[5]) && digit(c[6]) && pk.symCode != '_') {
            int crs = atoi(c.substr(0, 3).c_str()), spd = atoi(c.substr(4, 3).c_str());
            if (crs >= 1 && crs <= 360) { pk.courseDeg = crs % 360; }
            pk.speedKt = spd;
            c.erase(0, 7);
        }
        size_t a = c.find("/A=");
        if (a != std::string::npos && a + 9 <= c.size()) {
            pk.altitudeFt = atof(c.substr(a + 3, 6).c_str());
            c.erase(a, 9);
        }
    }

    // Weather report fields after a position with symbol '_': "220/004g005t077r000p000P000h50b09900"
    static void parseWeather(Packet& pk, std::string& s, bool positionless) {
        Weather& w = pk.wx;
        size_t p = 0;
        if (!positionless && s.size() >= 7 && s[3] == '/') {
            if (digit(s[0])) { w.windDirDeg = atoi(s.substr(0, 3).c_str()); }
            if (digit(s[4])) { w.windSpeedMph = atoi(s.substr(4, 3).c_str()); }
            p = 7;
            w.valid = true;
        }
        auto num = [&](size_t at, int len, double& out) {
            if (at + len > s.size()) { return false; }
            std::string v = s.substr(at, len);
            if (v.find_first_not_of(" .") == std::string::npos) { return true; }
            out = atof(v.c_str());
            return true;
        };
        while (p < s.size()) {
            char k = s[p];
            int len = (k == 'h') ? 2 : (k == 'b') ? 5 : (k == 't') ? 3 : 3;
            if (k == 'c' || k == 's' || k == 'g' || k == 't' || k == 'r' || k == 'p' || k == 'P' || k == 'h' || k == 'b') {
                double v = -1e9;
                if (k == 't' && p + 1 < s.size() && s[p + 1] == '-') {
                    len = 3;
                }
                if (!num(p + 1, len, v)) { break; }
                if (v > -1e8) {
                    switch (k) {
                    case 'c': w.windDirDeg = (int)v; break;
                    case 's': w.windSpeedMph = v; break;
                    case 'g': w.gustMph = v; break;
                    case 't': w.tempF = v; break;
                    case 'r': w.rain1hIn = v / 100.0; break;
                    case 'p': w.rain24hIn = v / 100.0; break;
                    case 'P': w.rainMidnightIn = v / 100.0; break;
                    case 'h': w.humidityPct = (v == 0) ? 100 : (int)v; break;
                    case 'b': w.pressureHpa = v / 10.0; break;
                    }
                }
                w.valid = true;
                p += 1 + len;
            }
            else { break; }
        }
        s.erase(0, p);
    }

    // Position at s[p]: uncompressed "4903.50N/07201.75W-" or compressed "/5L!!<*e7>7P["
    static bool parsePosition(Packet& pk, const std::string& s, size_t p, size_t& end) {
        if (p < s.size() && (digit(s[p]) || s[p] == ' ')) {
            if (!parseLat(s, p, pk.lat) || p + 19 > s.size() || !parseLon(s, p + 9, pk.lon)) { return false; }
            pk.symTable = s[p + 8];
            pk.symCode = s[p + 18];
            end = p + 19;
            pk.hasPosition = true;
            return true;
        }
        if (p + 13 <= s.size()) {
            char t = s[p];
            if (!(t == '/' || t == '\\' || (t >= 'A' && t <= 'Z') || (t >= 'a' && t <= 'j'))) { return false; }
            int y = b91(s, p + 1, 4), x = b91(s, p + 5, 4);
            if (y < 0 || x < 0) { return false; }
            pk.lat = 90.0 - y / 380926.0;
            pk.lon = -180.0 + x / 190463.0;
            pk.symTable = (t >= 'a' && t <= 'j') ? (char)('0' + t - 'a') : t;
            pk.symCode = s[p + 9];
            char c = s[p + 10], sp = s[p + 11], ty = s[p + 12];
            if (c != ' ') {
                int tb = ty - 33;
                if (c >= '!' && c <= 'z' && ((tb >> 3) & 3) == 2) {
                    pk.altitudeFt = std::pow(1.002, (c - 33) * 91 + (sp - 33));   // GGA altitude
                }
                else if (c >= '!' && c <= 'z') {
                    pk.courseDeg = (c - 33) * 4;
                    pk.speedKt = std::pow(1.08, sp - 33) - 1.0;
                }
            }
            end = p + 13;
            pk.hasPosition = pk.lat >= -90 && pk.lat <= 90 && pk.lon >= -180 && pk.lon <= 180;
            return pk.hasPosition;
        }
        return false;
    }

    static bool parseMicE(Packet& pk, const std::string& dest, const std::string& info) {
        if (dest.size() < 6 || info.size() < 9) { return false; }
        int d[6];
        bool north = false, offset = false, west = false;
        for (int i = 0; i < 6; i++) {
            char c = dest[i];
            if (digit(c)) { d[i] = c - '0'; }
            else if (c >= 'A' && c <= 'J') { d[i] = c - 'A'; }
            else if (c >= 'P' && c <= 'Y') { d[i] = c - 'P'; }
            else if (c == 'K' || c == 'L' || c == 'Z') { d[i] = 0; }   // position ambiguity
            else { return false; }
            bool high = (c >= 'P' && c <= 'Z');
            if (i == 3) { north = high; }
            if (i == 4) { offset = high; }
            if (i == 5) { west = high; }
        }
        double lat = d[0] * 10 + d[1] + (d[2] * 10 + d[3] + (d[4] * 10 + d[5]) / 100.0) / 60.0;
        pk.lat = north ? lat : -lat;

        int lonDeg = (unsigned char)info[1] - 28;
        if (offset) { lonDeg += 100; }
        if (lonDeg >= 180 && lonDeg <= 189) { lonDeg -= 80; }
        else if (lonDeg >= 190 && lonDeg <= 199) { lonDeg -= 190; }
        int lonMin = (unsigned char)info[2] - 28;
        if (lonMin >= 60) { lonMin -= 60; }
        int lonHun = (unsigned char)info[3] - 28;
        double lon = lonDeg + (lonMin + lonHun / 100.0) / 60.0;
        pk.lon = west ? -lon : lon;

        int sp = (unsigned char)info[4] - 28, dc = (unsigned char)info[5] - 28, se = (unsigned char)info[6] - 28;
        int speed = sp * 10 + dc / 10;
        if (speed >= 800) { speed -= 800; }
        int course = (dc % 10) * 100 + se;
        if (course >= 400) { course -= 400; }
        pk.speedKt = speed;
        if (course > 0 && course <= 360) { pk.courseDeg = course % 360; }
        pk.symCode = info[7];
        pk.symTable = info[8];
        pk.hasPosition = lat <= 90 && lon <= 180;
        pk.comment = info.substr(9);
        // Altitude in base 91, metres + 10000, followed by '}'
        if (pk.comment.size() >= 4 && pk.comment[3] == '}') {
            int a = b91(pk.comment, 0, 3);
            if (a >= 0) { pk.altitudeFt = (a - 10000) * 3.28084; }
            pk.comment.erase(0, 4);
        }
        else if (pk.comment.size() >= 5 && pk.comment[4] == '}') {
            int a = b91(pk.comment, 1, 3);
            if (a >= 0) { pk.altitudeFt = (a - 10000) * 3.28084; }
            pk.comment.erase(0, 5);
        }
        // Radio type markers: Kenwood ']' / '>' at the start (with '=' or '^' at the end), Yaesu and others "`..." / "'..." two-char suffixes
        std::string& cm = pk.comment;
        if (!cm.empty() && (cm[0] == ']' || cm[0] == '>')) {
            cm.erase(0, 1);
            if (!cm.empty() && (cm.back() == '=' || cm.back() == '^')) { cm.pop_back(); }
        }
        else if (!cm.empty() && (cm[0] == '`' || cm[0] == '\'') && cm.size() >= 3) {
            cm.erase(0, 1);
            cm.erase(cm.size() - 2);
        }
        pk.type = PacketType::MicE;
        return pk.hasPosition;
    }

    Packet parse(const std::string& dest, const std::string& info) {
        Packet pk;
        if (info.empty()) { return pk; }
        char dti = info[0];
        size_t end = 0;
        switch (dti) {
        case '!':
        case '=':
        case '/':
        case '@': {
            size_t p = (dti == '/' || dti == '@') ? 8 : 1;   // skip the timestamp
            if (dti == '!' && info.size() > 1 && !digit(info[1]) && info[1] != ' ' && info.size() > 1) {
                // could be compressed; parsePosition handles both
            }
            if (!parsePosition(pk, info, p, end)) {
                pk.type = PacketType::Other;
                pk.comment = info;
                return pk;
            }
            pk.type = PacketType::Position;
            pk.comment = info.substr(end);
            if (pk.symCode == '_') {
                pk.type = PacketType::Weather;
                parseWeather(pk, pk.comment, false);
            }
            else { parseExtensions(pk); }
            break;
        }
        case '`':
        case '\'':
        case 0x1C:
        case 0x1D:
            if (!parseMicE(pk, dest, info)) { pk.type = PacketType::Other; }
            break;
        case ';':   // object: ;NAME_____*DDHHMMz<position>
            if (info.size() >= 18) {
                pk.type = PacketType::Object;
                pk.objectName = info.substr(1, 9);
                while (!pk.objectName.empty() && pk.objectName.back() == ' ') { pk.objectName.pop_back(); }
                pk.killed = info[10] == '_';
                if (parsePosition(pk, info, 18, end)) {
                    pk.comment = info.substr(end);
                    if (pk.symCode == '_') { parseWeather(pk, pk.comment, false); }
                    else { parseExtensions(pk); }
                }
            }
            break;
        case ')': {   // item: )NAME!position or )NAME_position
            size_t bang = info.find_first_of("!_", 1);
            if (bang != std::string::npos && bang >= 4 && bang <= 10) {
                pk.type = PacketType::Item;
                pk.objectName = info.substr(1, bang - 1);
                pk.killed = info[bang] == '_';
                if (parsePosition(pk, info, bang + 1, end)) {
                    pk.comment = info.substr(end);
                    parseExtensions(pk);
                }
            }
            break;
        }
        case ':':   // message: :ADDRESSEE:text{id
            if (info.size() >= 11 && info[10] == ':') {
                pk.type = PacketType::Message;
                pk.addressee = info.substr(1, 9);
                while (!pk.addressee.empty() && pk.addressee.back() == ' ') { pk.addressee.pop_back(); }
                pk.messageText = info.substr(11);
                size_t brace = pk.messageText.rfind('{');
                if (brace != std::string::npos && pk.messageText.size() - brace <= 6) {
                    pk.messageId = pk.messageText.substr(brace + 1);
                    pk.messageText.resize(brace);
                }
            }
            break;
        case '>':
            pk.type = PacketType::Status;
            pk.comment = info.substr(1);
            break;
        case '_': {   // positionless weather: _MMDDHHMMc...
            pk.type = PacketType::Weather;
            std::string s = info.size() > 9 ? info.substr(9) : "";
            parseWeather(pk, s, true);
            pk.comment = s;
            break;
        }
        case 'T':
            pk.type = PacketType::Telemetry;
            pk.comment = info;
            break;
        default:
            pk.type = PacketType::Other;
            pk.comment = info;
            break;
        }
        return pk;
    }

    const char* typeName(PacketType t) {
        switch (t) {
        case PacketType::Position: return "Position";
        case PacketType::MicE: return "Mic-E";
        case PacketType::Object: return "Object";
        case PacketType::Item: return "Item";
        case PacketType::Message: return "Message";
        case PacketType::Status: return "Status";
        case PacketType::Weather: return "Weather";
        case PacketType::Telemetry: return "Telemetry";
        case PacketType::Other: return "Other";
        default: return "";
        }
    }

    const char* symbolName(char table, char code) {
        if (table == '/') {
            switch (code) {
            case '!': return "Police";
            case '#': return "Digipeater";
            case '$': return "Phone";
            case '&': return "HF gateway";
            case '\'': return "Small aircraft";
            case '-': return "House";
            case '<': return "Motorcycle";
            case '=': return "Railway";
            case '>': return "Car";
            case '?': return "Server";
            case 'O': return "Balloon";
            case 'R': return "Recreational vehicle";
            case 'U': return "Bus";
            case 'X': return "Helicopter";
            case 'Y': return "Yacht";
            case '[': return "Person";
            case '^': return "Large aircraft";
            case '_': return "Weather station";
            case 'a': return "Ambulance";
            case 'b': return "Bicycle";
            case 'f': return "Fire truck";
            case 'j': return "Jeep";
            case 'k': return "Truck";
            case 'r': return "Repeater";
            case 's': return "Ship";
            case 'u': return "Truck (18 wheeler)";
            case 'v': return "Van";
            case 'y': return "Yagi at QTH";
            default: return "";
            }
        }
        switch (code) {
        case '#': return "Digipeater";
        case '&': return "Gateway";
        case '-': return "House";
        case '>': return "Car";
        case '_': return "Weather station";
        case 'a': return "ARRL / ARES";
        case 'k': return "SUV";
        case 'u': return "Truck";
        default: return "";
        }
    }
}
