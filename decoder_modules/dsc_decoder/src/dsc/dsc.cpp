#include "dsc.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace dsc {
    static const double PI = 3.14159265358979323846;
    static const int SPB = 20;   // samples per bit at 24 kS/s

    // ---- Character code (ITU-R M.493 Table A1-1) ----------------------------------------------------
    int encodeChar(int s) {
        int zeros = 0;
        for (int i = 0; i < 7; i++) { zeros += ((s >> i) & 1) ? 0 : 1; }
        int w = s & 0x7F;   // bits 1..7: information, LSB first
        // bits 8..10: number of B (0) elements, MSB first
        w |= ((zeros >> 2) & 1) << 7;
        w |= ((zeros >> 1) & 1) << 8;
        w |= (zeros & 1) << 9;
        return w;
    }

    int decodeChar(int w) {
        int s = w & 0x7F;
        return encodeChar(s) == (w & 0x3FF) ? s : -1;
    }

    // ---- Names --------------------------------------------------------------------------------------
    std::string formatName(int f) {
        switch (f) {
        case 102: return "Geographic area";
        case 112: return "DISTRESS";
        case 114: return "Group";
        case 116: return "All ships";
        case 120: return "Individual";
        case 123: return "Individual (automatic)";
        default: return "Format " + std::to_string(f);
        }
    }

    std::string categoryName(int c) {
        switch (c) {
        case 100: return "Routine";
        case 108: return "Safety";
        case 110: return "Urgency";
        case 112: return "Distress";
        case -1: return "";
        default: return "Category " + std::to_string(c);
        }
    }

    std::string natureName(int n) {
        static const char* names[] = { "Fire, explosion", "Flooding", "Collision", "Grounding", "Listing, in danger of capsizing",
                                       "Sinking", "Disabled and adrift", "Undesignated distress", "Abandoning ship",
                                       "Piracy/armed robbery attack", "Man overboard" };
        if (n >= 100 && n <= 110) { return names[n - 100]; }
        return n < 0 ? "" : "Nature " + std::to_string(n);
    }

    std::string telecommandName(int t) {
        switch (t) {
        case 100: return "F3E/G3E all modes TP";
        case 101: return "F3E/G3E duplex TP";
        case 103: return "Polling";
        case 104: return "Unable to comply";
        case 105: return "End of call";
        case 106: return "Data";
        case 109: return "J3E TP";
        case 110: return "Distress acknowledgement";
        case 112: return "Distress alert relay";
        case 113: return "F1B/J2B TTY-FEC";
        case 115: return "F1B/J2B TTY-ARQ";
        case 118: return "Test";
        case 121: return "Ship position / location update";
        case 126: return "No information";
        case -1: return "";
        default: return "Telecommand " + std::to_string(t);
        }
    }

    std::string eosName(int e) {
        switch (e) {
        case 117: return "Ack requested";
        case 122: return "Acknowledgement";
        case 127: return "End";
        default: return "?";
        }
    }

    std::string mmsiCountry(const std::string& mmsi) {
        if (mmsi.size() < 9) { return ""; }
        std::string m = mmsi;
        std::string kind;
        if (m.compare(0, 2, "00") == 0) {
            kind = "coast station";
            m = m.substr(2);
        }
        else if (m[0] == '0') {
            kind = "group";
            m = m.substr(1);
        }
        else if (m.compare(0, 3, "970") == 0) { return "AIS-SART"; }
        else if (m.compare(0, 3, "972") == 0) { return "MOB device"; }
        int mid = atoi(m.substr(0, 3).c_str());
        static const struct { int lo, hi; const char* name; } mids[] = {
            { 201, 201, "Albania" }, { 209, 210, "Cyprus" }, { 211, 211, "Germany" }, { 212, 212, "Cyprus" }, { 215, 215, "Malta" },
            { 218, 218, "Germany" }, { 219, 220, "Denmark" }, { 224, 225, "Spain" }, { 226, 228, "France" }, { 229, 229, "Malta" },
            { 230, 230, "Finland" }, { 231, 231, "Faroe Islands" }, { 232, 235, "United Kingdom" }, { 236, 236, "Gibraltar" },
            { 237, 241, "Greece" }, { 244, 246, "Netherlands" }, { 247, 247, "Italy" }, { 248, 249, "Malta" }, { 250, 250, "Ireland" },
            { 251, 251, "Iceland" }, { 253, 253, "Luxembourg" }, { 254, 254, "Monaco" }, { 255, 255, "Portugal (Madeira)" },
            { 256, 256, "Malta" }, { 257, 259, "Norway" }, { 261, 261, "Poland" }, { 263, 263, "Portugal" }, { 265, 266, "Sweden" },
            { 269, 269, "Switzerland" }, { 271, 271, "Turkey" }, { 273, 273, "Russia" }, { 275, 275, "Latvia" }, { 276, 276, "Estonia" },
            { 277, 277, "Lithuania" }, { 305, 305, "Antigua and Barbuda" }, { 308, 311, "Bahamas" }, { 316, 316, "Canada" },
            { 338, 338, "United States" }, { 351, 357, "Panama" }, { 366, 369, "United States" }, { 370, 373, "Panama" },
            { 412, 414, "China" }, { 431, 432, "Japan" }, { 440, 441, "South Korea" }, { 477, 477, "Hong Kong" },
            { 503, 503, "Australia" }, { 512, 512, "New Zealand" }, { 538, 538, "Marshall Islands" }, { 563, 566, "Singapore" },
            { 636, 637, "Liberia" },
        };
        for (const auto& e : mids) {
            if (mid >= e.lo && mid <= e.hi) { return kind.empty() ? e.name : kind + ", " + e.name; }
        }
        return kind;
    }

    // ---- Parsing ------------------------------------------------------------------------------------
    static std::string digits(const std::vector<int>& c, size_t at, size_t n, bool& ok) {
        std::string s;
        for (size_t i = 0; i < n; i++) {
            if (at + i >= c.size() || c[at + i] < 0 || c[at + i] > 99) {
                ok = false;
                s += "??";
                continue;
            }
            char b[3];
            snprintf(b, sizeof(b), "%02d", c[at + i]);
            s += b;
        }
        return s;
    }

    static std::string mmsiAt(const std::vector<int>& c, size_t at) {
        bool ok = true;
        std::string d = digits(c, at, 5, ok);
        return d.substr(0, 9);   // the tenth digit is padding
    }

    static std::string positionText(const std::string& d) {
        if (d.size() < 10 || d.find('?') != std::string::npos) { return "?"; }
        if (d == "9999999999") { return "not given"; }
        int q = d[0] - '0';
        const char* ns = (q == 2 || q == 3) ? "S" : "N";
        const char* ew = (q == 1 || q == 3) ? "W" : "E";
        char b[64];
        snprintf(b, sizeof(b), "%s %s%s %s %s%s", d.substr(1, 2).c_str(), d.substr(3, 2).c_str(), ns, d.substr(5, 3).c_str(),
                 d.substr(8, 2).c_str(), ew);
        return std::string(b);   // degrees then minutes
    }

    static std::string channelText(const std::vector<int>& c, size_t at) {
        if (at + 3 > c.size()) { return ""; }
        if (c[at] == 126 && c[at + 1] == 126 && c[at + 2] == 126) { return ""; }
        bool ok = true;
        std::string d = digits(c, at, 3, ok);
        if (!ok) { return "?"; }
        if (d[0] == '9') {
            std::string ch = "ch " + std::to_string(atoi(d.substr(3).c_str()));
            if (d[2] == '1') { ch += " (ship simplex)"; }
            if (d[2] == '2') { ch += " (coast simplex)"; }
            return ch;
        }
        if (d[0] == '3') { return "HF/MF ch " + std::to_string(atoi(d.substr(1).c_str())); }
        char b[32];
        snprintf(b, sizeof(b), "%.1f kHz", atoi(d.c_str()) / 10.0);
        return b;
    }

    bool parseCall(const std::vector<int>& m, Call& c) {
        c = Call();
        c.symbols = m;
        if (m.size() < 5) { return false; }
        // The format specifier is sent twice. Two good copies that differ mean a broken call.
        if (m[0] >= 0 && m[1] >= 0 && m[0] != m[1]) { return false; }
        int f = m[0] >= 100 ? m[0] : m[1];
        if (f < 100) { return false; }
        // ITU-R M.493 §4.2: distress and all-ships calls are only accepted when both copies were received
        if ((f == 112 || f == 116) && m[0] != m[1]) { return false; }
        c.format = f;
        // ECC: even parity over one format specifier and everything after it up to EOS
        size_t eos = 0;
        for (size_t i = 2; i + 1 < m.size(); i++) {
            if (m[i] == 117 || m[i] == 122 || m[i] == 127) { eos = i; }
        }
        if (!eos) { return false; }
        c.eos = m[eos];
        int x = f;
        bool complete = m[eos + 1] >= 0;
        for (size_t i = 2; i <= eos; i++) {
            if (m[i] < 0) { complete = false; }
            x ^= std::max(m[i], 0);
        }
        c.eccOk = complete && (x & 0x7F) == m[eos + 1];   // a character lost in both copies can't be checked

        size_t p = 2;
        bool ok = true;
        if (f == 112) {
            c.to = "all stations";
            c.category = 112;
            c.from = mmsiAt(m, p);
            p += 5;
            c.nature = p < eos ? m[p] : -1;
            p++;
            c.position = positionText(digits(m, p, 5, ok));
            p += 5;
            std::string t = digits(m, p, 2, ok);
            c.utc = t == "8888" ? "not given" : t;
            p += 2;
            c.tc1 = p < eos ? m[p] : -1;
            return true;
        }
        if (f == 116) { c.to = "all ships"; }
        else if (f == 102) {
            std::string d = digits(m, p, 5, ok);
            if (d.size() >= 10 && d.find('?') == std::string::npos) {
                int q = d[0] - '0';
                c.to = "area from " + positionText(d.substr(0, 3) + "00" + d.substr(3, 3) + "00") + ", " + d.substr(6, 2) + " x " + d.substr(8, 2) + " deg";
                (void)q;
            }
            else { c.to = "area ?"; }
            p += 5;
        }
        else {
            c.to = mmsiAt(m, p);
            p += 5;
        }
        c.category = p < eos ? m[p] : -1;
        p++;
        c.from = mmsiAt(m, p);
        p += 5;
        c.tc1 = p < eos ? m[p] : -1;
        p++;
        if (c.category == 112 && (c.tc1 == 112 || c.tc1 == 110)) {
            // Distress relay or acknowledgement: the ship in distress and its alert
            c.distressId = (p + 5 <= eos) ? mmsiAt(m, p) : "";
            if (p + 5 <= eos && m[p] == 126) { c.distressId = "unknown"; }
            p += 5;
            c.nature = p < eos ? m[p] : -1;
            p++;
            c.position = positionText(digits(m, p, 5, ok));
            p += 5;
            std::string t = digits(m, p, 2, ok);
            c.utc = t == "8888" ? "not given" : t;
            p += 2;
            c.tc2 = p < eos ? m[p] : -1;
            return true;
        }
        c.tc2 = p < eos ? m[p] : -1;
        p++;
        std::string a = channelText(m, p), b = (p + 3 < eos) ? channelText(m, p + 3) : "";
        c.channel = a;
        if (!b.empty() && b != a) { c.channel += c.channel.empty() ? b : " / " + b; }
        return true;
    }

    // ---- Receiver -----------------------------------------------------------------------------------
    Receiver::Receiver() { reset(); }

    void Receiver::reset() {
        prevIq = 0;
        phY = phB = 0;
        bufY.assign(SPB, 0);
        bufB.assign(SPB, 0);
        bufP.assign(SPB, 0);
        sP = 0;
        bi = 0;
        sY = sB = 0;
        prevD = 0;
        clk = 0;
        hist = 0;
        synced = false;
        bitInChar = word = 0;
        streamIdx = 0;
        dx.clear();
        rx.clear();
        badRun = 0;
        havePending = false;
    }

    void Receiver::process(const cf* iq, int n) {
        double wY = 2 * PI * 1300.0 / IQ_RATE, wB = 2 * PI * 2100.0 / IQ_RATE;
        for (int i = 0; i < n; i++) {
            float a = std::arg(iq[i] * std::conj(prevIq));   // FM discriminator
            prevIq = iq[i];
            cf y = a * cf((float)cos(phY), (float)-sin(phY));
            cf b = a * cf((float)cos(phB), (float)-sin(phB));
            phY = std::remainder(phY + wY, 2 * PI);
            phB = std::remainder(phB + wB, 2 * PI);
            sY += y - bufY[bi];
            sB += b - bufB[bi];
            sP += a * a - bufP[bi];
            bufY[bi] = y;
            bufB[bi] = b;
            bufP[bi] = a * a;
            bi = (bi + 1) % SPB;
            float my = std::abs(sY), mb = std::abs(sB);
            float d = (my - mb) / (my + mb + 1e-12f);

            // Bit clock: a tone change crosses zero half a bit after the edge; sample half a bit after that.
            // Only clean tones steer it (tone energy against all discriminator energy), so noise bursts can't slip it.
            float q = (my * my + mb * mb) / (SPB * (float)std::max(sP, 1e-12));
            if ((d > 0) != (prevD > 0) && q > 0.25f) { clk += (0.5 - clk) * 0.08; }
            prevD = d;
            clk += BAUD / IQ_RATE;
            if (clk >= 1.0) {
                clk -= 1.0;
                bitCount++;
                bit(d > 0 ? 1 : 0);   // 1300 Hz (Y) = 1
            }
        }
    }

    static int lastWord(unsigned long long h, int back) {
        int w = 0;
        for (int i = 0; i < 10; i++) { w |= (int)((h >> (back * 10 + 9 - i)) & 1) << i; }   // bit 1 was sent first
        return w;
    }

    void Receiver::bit(int b) {
        hist = (hist << 1) | (unsigned long long)b;
        if (!synced) {
            // Phasing: DX 125 alternating with RX 111, 110 ... 104. Look for DX-RX-DX or RX-DX-RX.
            int c0 = decodeChar(lastWord(hist, 2)), c1 = decodeChar(lastWord(hist, 1)), c2 = decodeChar(lastWord(hist, 0));
            int idx = -1;
            if (c0 == 125 && c2 == 125 && c1 >= 106 && c1 <= 111) { idx = 2 * (111 - c1) + 1 + 1; }
            else if (c1 == 125 && c0 >= 106 && c0 <= 111 && c2 == c0 - 1) { idx = 2 * (111 - c2) + 1; }
            if (idx >= 0) {
                synced = true;
                streamIdx = idx;
                bitInChar = 0;
                word = 0;
                dx.clear();
                rx.clear();
                badRun = 0;
                havePending = false;
            }
            return;
        }
        word |= b << bitInChar;
        if (++bitInChar == 10) {
            character(word);
            word = 0;
            bitInChar = 0;
        }
    }

    void Receiver::character(int w) {
        streamIdx++;
        int c = decodeChar(w);
        if (streamIdx % 2 == 0) {
            if (streamIdx / 2 >= 6) { dx.push_back(c); }   // DX slots 0..5 are phasing
        }
        else if ((streamIdx - 1) / 2 >= 8) {
            rx.push_back(c);   // RX slots 0..7 are phasing; message RX copy runs two slots behind DX
        }
        else { return; }

        // Merged message so far: DX, or the RX copy where DX failed its check bits. Count runs where both failed.
        size_t n = rx.size();
        if (n > 0 && streamIdx % 2 == 1) {
            int k = (int)n - 1;
            int m = (k < (int)dx.size() && dx[k] >= 0) ? dx[k] : rx[k];
            badRun = m < 0 ? badRun + 1 : 0;
        }
        if (badRun >= 6 || dx.size() > 60) {
            finishCall();   // the transmission is over (or lost): report the best candidate, if any
            return;
        }
        // A character equal to an EOS code (117/122/127) may also be data, e.g. a telecommand 122. A call only
        // ends at once where the EOS is followed by a good ECC and by the DX copy's two extra EOS repeats.
        // Other candidates are kept (the latest wins, as in parseCall) and reported if sync is lost.
        auto at = [&](size_t i) { return (i < dx.size() && dx[i] >= 0) ? dx[i] : (i < rx.size() ? rx[i] : -1); };
        for (size_t k = 3; k + 1 < std::max(rx.size(), dx.size()); k++) {
            int e = at(k);
            if (e != 117 && e != 122 && e != 127) { continue; }
            bool trailing = (k + 2 < dx.size() && dx[k + 2] == e) || (k + 3 < dx.size() && dx[k + 3] == e);
            bool bothCopies = k < rx.size() && rx[k] == e && k < dx.size() && dx[k] == e;
            std::vector<int> msg;
            int fromRx = 0;
            for (size_t i = 0; i <= k + 1; i++) {
                msg.push_back(at(i));
                if ((i >= dx.size() || dx[i] < 0) && i < rx.size() && rx[i] >= 0) { fromRx++; }
            }
            Call call;
            if (!parseCall(msg, call)) { continue; }
            if (!trailing && !bothCopies && !call.eccOk) { continue; }   // nothing says this is the end
            call.correctedByRepeat = fromRx;
            if (call.eccOk && trailing) {
                havePending = false;
                if (onCall) { onCall(call); }
                synced = false;
                hist = 0;
                return;
            }
            bool better = !havePending || (call.eccOk && !pending.eccOk) || (call.eccOk == pending.eccOk && (int)k >= pendingK);
            if (better) {
                pending = call;
                pendingK = (int)k;
                havePending = true;
            }
        }
    }

    void Receiver::finishCall() {
        if (havePending && onCall) { onCall(pending); }
        havePending = false;
        synced = false;
        hist = 0;
    }

    // ---- Generator ----------------------------------------------------------------------------------
    static void pushMmsi(std::vector<int>& m, const std::string& mmsi) {
        std::string d = mmsi + std::string(10 - std::min<size_t>(10, mmsi.size()), '0');
        for (int i = 0; i < 5; i++) { m.push_back(atoi(d.substr(i * 2, 2).c_str())); }
    }

    std::vector<int> buildCall(int format, const std::string& to, int category, const std::string& from, const std::vector<int>& body, int eos) {
        std::vector<int> m = { format, format };
        if (format != 112 && format != 116) { pushMmsi(m, to); }
        if (format != 112) { m.push_back(category); }
        pushMmsi(m, from);
        m.insert(m.end(), body.begin(), body.end());
        m.push_back(eos);
        int x = format;
        for (size_t i = 2; i < m.size(); i++) { x ^= m[i]; }
        m.push_back(x & 0x7F);
        return m;
    }

    std::vector<cf> modulate(const std::vector<int>& message, double clockPpm) {
        std::vector<int> dxs = { 125, 125, 125, 125, 125, 125 }, rxs = { 111, 110, 109, 108, 107, 106, 105, 104 };
        dxs.insert(dxs.end(), message.begin(), message.end());
        int eos = message.size() >= 2 ? message[message.size() - 2] : 127;
        dxs.push_back(eos);
        dxs.push_back(eos);
        rxs.insert(rxs.end(), message.begin(), message.end());
        std::vector<int> bits;
        for (int i = 0; i < 20; i++) { bits.push_back(i & 1 ? 0 : 1); }   // dot pattern
        for (size_t s = 0; s < std::max(dxs.size(), rxs.size()); s++) {
            for (int which = 0; which < 2; which++) {
                const auto& v = which ? rxs : dxs;
                int w = encodeChar(s < v.size() ? v[s] : 126);
                for (int i = 0; i < 10; i++) { bits.push_back((w >> i) & 1); }
            }
        }
        std::vector<cf> out;
        double ph = 0, aph = 0, t = 0, step = BAUD * (1.0 + clockPpm * 1e-6) / IQ_RATE;
        auto carrier = [&](int n) {
            for (int i = 0; i < n; i++) { out.push_back(cf((float)cos(ph), (float)sin(ph))); }
        };
        carrier((int)(0.15 * IQ_RATE));
        size_t k = 0;
        while (k < bits.size()) {
            double f = bits[k] ? 1300.0 : 2100.0;
            aph += 2 * PI * f / IQ_RATE;
            ph += 2 * PI * 3000.0 * cos(aph) / IQ_RATE;   // 3 kHz deviation
            out.push_back(cf((float)cos(ph), (float)sin(ph)));
            t += step;
            if (t >= 1.0) {
                t -= 1.0;
                k++;
            }
        }
        carrier((int)(0.15 * IQ_RATE));
        return out;
    }
}
