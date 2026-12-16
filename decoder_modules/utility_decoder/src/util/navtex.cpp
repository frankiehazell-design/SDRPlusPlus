#include "navtex.h"
#include <algorithm>

namespace util {
    namespace ccir476 {
        // fldigi's tables: code -> letter / figure ('_' none). '\a' is the bell.
        static const char LT[129] =
            "________________"
            "_______J___F_CK_"
            "_______W___Y_PQ_"
            "_____G___MX_V___"
            "_______A___S_IU_"
            "___D_RE__N__ ___"
            "___Z_L___H__\n___"
            "_OB_T___\r_______";
        static const char FG[129] =
            "________________"
            "_______'___!_:(_"
            "_______2___6_01_"
            "_____&___./_;___"
            "_______-___\a_87_"
            "___$_43__,__ ___"
            "___\"_)___#__\n___"
            "_95_?___\r_______";

        bool valid(int code) {
            int c = 0;
            for (int v = code & 0x7F; v; v &= v - 1) { c++; }
            return c == 4;
        }

        int toChar(int code, bool figs) {
            char c = (figs ? FG : LT)[code & 0x7F];
            return c == '_' ? -1 : (unsigned char)c;
        }

        std::vector<int> encode(const std::string& text, bool& figs) {
            std::vector<int> out;
            for (char ch : text) {
                int c = (unsigned char)std::toupper((unsigned char)ch);
                int lt = -1, fg = -1;
                for (int k = 0; k < 128; k++) {
                    if (valid(k) && LT[k] == c) { lt = k; }
                    if (valid(k) && FG[k] == c) { fg = k; }
                }
                if (lt >= 0 && (!figs || fg < 0)) {
                    if (figs && LT[lt] != ' ' && LT[lt] != '\r' && LT[lt] != '\n') {
                        out.push_back(LTRS);
                        figs = false;
                    }
                    out.push_back(lt);
                }
                else if (fg >= 0) {
                    if (!figs) {
                        out.push_back(FIGS);
                        figs = true;
                    }
                    out.push_back(fg);
                }
            }
            return out;
        }

        std::string subject(char b2) {
            switch (b2) {
            case 'A': return "Navigational warning";
            case 'B': return "Meteorological warning";
            case 'C': return "Ice report";
            case 'D': return "Search and rescue / piracy";
            case 'E': return "Weather forecast";
            case 'F': return "Pilot service";
            case 'G': return "AIS";
            case 'H': return "LORAN";
            case 'J': return "Satellite navigation";
            case 'K': return "Other navigation aids";
            case 'L': return "Navigational warning (more)";
            case 'T': return "Test";
            case 'Z': return "No messages on hand";
            default: return std::string("Subject ") + b2;
            }
        }
    }

    // ---- NAVTEX ----------------------------------------------------------------------------------------

    const double NavtexMode::IQ_RATE = 1000.0;   // 10 samples a bit

    NavtexMode::NavtexMode() : fm(IQ_RATE) { reset(); }

    void NavtexMode::reset() {
        fm.reset();
        lp.lowpass(110.0, IQ_RATE);
        lp.reset();
        phase = 0;
        prevD = 0;
        bits.clear();
        locked = false;
        groups.clear();
        slotParity = -1;
        figs = false;
        msg.clear();
        header.clear();
        inMessage = false;
        badRun = 0;
    }

    void NavtexMode::process(const cf* iq, int n) {
        const double sps = IQ_RATE / 100.0;
        for (int i = 0; i < n; i++) {
            float f = lp.step(fm.step(iq[i]));
            int d = f > 0 ? 1 : 0;
            if (d != prevD) {
                double err = phase < 0.5 ? phase : phase - 1.0;
                phase -= 0.3 * err;
                if (phase < 0) { phase += 1.0; }
            }
            prevD = d;
            double before = phase;
            phase += 1.0 / sps;
            if (phase >= 1.0) { phase -= 1.0; }
            if (before < 0.5 && (phase >= 0.5 || phase < before)) { bit(d); }
        }
    }

    void NavtexMode::bit(int b) {
        bits.push_back(b);
        if (!locked) {
            if (bits.size() < 147) { return; }
            if (bits.size() > 4000) { bits.erase(bits.begin(), bits.end() - 147); }
            size_t base = bits.size() - 147;
            int best = -1, bOff = 0, bPol = 0;
            for (int pol = 0; pol < 2; pol++) {
                for (int off = 0; off < 7; off++) {
                    int score = 0;
                    for (int g = 0; g < 20; g++) {
                        int code = 0;
                        for (int i = 0; i < 7; i++) { code |= (bits[base + off + 7 * g + i] ^ pol) << i; }
                        score += ccir476::valid(code);
                    }
                    if (score > best) {
                        best = score;
                        bOff = off;
                        bPol = pol;
                    }
                }
            }
            if (best < 18) { return; }
            locked = true;
            pol = bPol;
            groupPhase = (int)((base + bOff) % 7);
            groups.clear();
            slotParity = -1;
            badRun = 0;
            for (size_t s = base + bOff; s + 7 <= bits.size(); s += 7) {
                int code = 0;
                for (int i = 0; i < 7; i++) { code |= (bits[s + i] ^ pol) << i; }
                group(code);
            }
            return;
        }
        if ((int)(bits.size() % 7) == groupPhase) {
            int code = 0;
            for (int i = 0; i < 7; i++) { code |= (bits[bits.size() - 7 + i] ^ pol) << i; }
            group(code);
        }
    }

    void NavtexMode::group(int code) {
        groups.push_back(code);
        if (groups.size() > 4000) { groups.erase(groups.begin(), groups.begin() + 2000); }   // keeps parity: 2000 is even
        int i = (int)groups.size() - 1;
        if (slotParity < 0) {
            if (groups.size() < 16) { return; }
            // DX slots: where a group matches the one five slots earlier (its RX copy)
            int m[2] = { 0, 0 };
            for (int k = 5; k < (int)groups.size(); k++) {
                if (ccir476::valid(groups[k]) && groups[k] == groups[k - 5]) { m[k & 1]++; }
            }
            if (std::max(m[0], m[1]) < 4) { return; }
            slotParity = m[1] > m[0] ? 1 : 0;
            for (int k = 5; k < i; k++) {
                if ((k & 1) == slotParity) { dx(k); }
            }
        }
        if (i >= 5 && (i & 1) == slotParity) { dx(i); }
    }

    void NavtexMode::dx(int i) {
        int c = ccir476::valid(groups[i]) ? groups[i] : (ccir476::valid(groups[i - 5]) ? groups[i - 5] : -1);
        if (c < 0) {
            if (inMessage) { msg += '?'; }
            if (++badRun >= 12) {
                endMessage(false);
                locked = false;
                bits.clear();
                groups.clear();
                slotParity = -1;
            }
            return;
        }
        badRun = 0;
        if (c == ccir476::ALPHA || c == ccir476::REP || c == ccir476::BETA) { return; }
        if (c == ccir476::LTRS) {
            figs = false;
            return;
        }
        if (c == ccir476::FIGS) {
            figs = true;
            return;
        }
        int ch = ccir476::toChar(c, figs);
        if (ch > 0) { text((char)ch); }
    }

    void NavtexMode::text(char c) {
        if (c == '\r' || c == '\a') { return; }
        msg += c;
        if (msg.size() > 6000) { msg.erase(0, msg.size() - 6000); }
        if (!inMessage) {
            size_t z = msg.find("ZCZC");
            if (z != std::string::npos && msg.size() >= z + 9) {
                std::string h = msg.substr(z + 4);
                h.erase(0, h.find_first_not_of(' '));
                if (h.size() >= 4) {
                    header = h.substr(0, 4);
                    inMessage = true;
                    msg.clear();
                }
            }
            else if (msg.size() > 200) { msg.erase(0, msg.size() - 20); }
            return;
        }
        if (msg.size() >= 4 && msg.compare(msg.size() - 4, 4, "NNNN") == 0) {
            msg.erase(msg.size() - 4);
            endMessage(true);
        }
    }

    void NavtexMode::endMessage(bool complete) {
        if (inMessage && header.size() == 4) {
            std::string t = msg;
            for (auto& ch : t) {
                if (ch == '\n') { ch = ' '; }
            }
            t.erase(0, t.find_first_not_of(' '));
            while (t.find("  ") != std::string::npos) { t.erase(t.find("  "), 1); }
            emit("NAVTEX", fmt("station %c, %s, no. %s", header[0], ccir476::subject(header[1]).c_str(), header.substr(2).c_str()),
                 (complete ? "" : "(incomplete) ") + t.substr(0, 400), header[1] == 'D');
            lastText = header;
        }
        inMessage = false;
        header.clear();
        msg.clear();
    }

    std::string NavtexMode::status() {
        if (!locked) { return lastText.empty() ? "Searching for NAVTEX" : "Searching; last message " + lastText; }
        return inMessage ? "Receiving message " + header : "In sync, waiting for ZCZC";
    }

    // ---- MSF -------------------------------------------------------------------------------------------

    namespace msf {
        static void bcd(int v, const int* w, int n, int* a, int at) {
            for (int i = 0; i < n; i++) {
                if (v >= w[i]) {
                    a[at + i] = 1;
                    v -= w[i];
                }
                else { a[at + i] = 0; }
            }
        }
        static int unbcd(const int* w, int n, const int* a, int at) {
            int v = 0;
            for (int i = 0; i < n; i++) { v += a[at + i] ? w[i] : 0; }
            return v;
        }
        static const int WY[8] = { 80, 40, 20, 10, 8, 4, 2, 1 }, WM[5] = { 10, 8, 4, 2, 1 }, WD[6] = { 20, 10, 8, 4, 2, 1 },
                         WW[3] = { 4, 2, 1 }, WH[6] = { 20, 10, 8, 4, 2, 1 }, WN[7] = { 40, 20, 10, 8, 4, 2, 1 };
        static int ones(const int* a, int from, int to) {
            int c = 0;
            for (int i = from; i <= to; i++) { c += a[i]; }
            return c;
        }

        void encode(int year, int month, int day, int dow, int hour, int minute, bool bst, int a[60], int b[60]) {
            for (int i = 0; i < 60; i++) { a[i] = b[i] = 0; }
            bcd(year % 100, WY, 8, a, 17);
            bcd(month, WM, 5, a, 25);
            bcd(day, WD, 6, a, 30);
            bcd(dow, WW, 3, a, 36);
            bcd(hour, WH, 6, a, 39);
            bcd(minute, WN, 7, a, 45);
            for (int i = 53; i <= 58; i++) { a[i] = 1; }
            b[54] = !(ones(a, 17, 24) & 1);
            b[55] = !(ones(a, 25, 35) & 1);
            b[56] = !(ones(a, 36, 38) & 1);
            b[57] = !(ones(a, 39, 51) & 1);
            b[58] = bst;
        }

        bool decode(const int a[60], const int b[60], int& year, int& month, int& day, int& dow, int& hour, int& minute, bool& bst) {
            if (((ones(a, 17, 24) + b[54]) & 1) == 0 || ((ones(a, 25, 35) + b[55]) & 1) == 0 || ((ones(a, 36, 38) + b[56]) & 1) == 0 ||
                ((ones(a, 39, 51) + b[57]) & 1) == 0) {
                return false;
            }
            if (ones(a, 53, 58) != 6 || a[52] != 0) { return false; }
            year = 2000 + unbcd(WY, 8, a, 17);
            month = unbcd(WM, 5, a, 25);
            day = unbcd(WD, 6, a, 30);
            dow = unbcd(WW, 3, a, 36);
            hour = unbcd(WH, 6, a, 39);
            minute = unbcd(WN, 7, a, 45);
            bst = b[58] != 0;
            return month >= 1 && month <= 12 && day >= 1 && day <= 31 && hour < 24 && minute < 60 && dow < 7;
        }
    }

    const double MsfMode::IQ_RATE = 1000.0;

    MsfMode::MsfMode() { reset(); }

    void MsfMode::reset() {
        lp.lowpass(40.0, IQ_RATE);
        lp.reset();
        hi = 0;
        lo = 1e30;
        on = true;
        t = 0;
        onSince = 0;
        secondStart = -1;
        sec = -1;
        sawMarker = false;
        for (int i = 0; i < 60; i++) { A[i] = B[i] = 0; }
    }

    void MsfMode::process(const cf* iq, int n) {
        for (int i = 0; i < n; i++) {
            double e = lp.step(std::abs(iq[i]));
            // Carrier level and gap level, each following slowly
            hi = std::max(e, hi * 0.9995 + e * 0.0005);
            lo = std::min(e, lo * 0.9995 + e * 0.0005);
            double mid = (hi + lo) / 2, hyst = (hi - lo) * 0.1;
            bool nowOn = on ? e > mid - hyst : e > mid + hyst;
            if (hi > 0 && hi - lo > 0.2 * hi) { sample(nowOn); }
            else { sample(true); }
            t++;
        }
    }

    void MsfMode::sample(bool nowOn) {
        if (on && !nowOn) {
            // A gap after at least 400 ms of carrier starts a second
            if (t - onSince >= 400) { secondStart = t; }
        }
        if (!on && nowOn) { onSince = t; }
        on = nowOn;
        if (secondStart < 0) { return; }
        long long dt = t - secondStart;
        if (dt == 150) { aBit = !on; }
        if (dt == 250) { bBit = !on; }
        if (dt == 450) {
            bool marker = !on;
            if (marker) {
                if (sawMarker && sec == 59) {
                    int y, mo, d, w, h, mi;
                    bool bst;
                    if (msf::decode(A, B, y, mo, d, w, h, mi, bst)) {
                        static const char* days[7] = { "Sunday", "Monday", "Tuesday", "Wednesday", "Thursday", "Friday", "Saturday" };
                        last = fmt("%04d-%02d-%02d %02d:%02d %s", y, mo, d, h, mi, bst ? "BST" : "GMT");
                        emit("MSF time", last, days[w]);
                    }
                    else { emit("MSF time", "parity check failed", "the minute was not received cleanly"); }
                }
                sawMarker = true;
                sec = 0;
            }
            else if (sawMarker && sec >= 0 && sec < 59) {
                sec++;
                A[sec] = aBit;
                B[sec] = bBit;
            }
            secondStart = -1;
        }
    }

    std::string MsfMode::status() {
        if (!sawMarker) { return "Waiting for a minute marker (needs 60 kHz: direct sampling or an upconverter)"; }
        return last.empty() ? fmt("Second %d of the first minute", sec) : "Last: " + last;
    }
}
