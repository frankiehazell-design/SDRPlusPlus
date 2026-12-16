#include "nav.h"
#include <algorithm>
#include <map>

namespace util {
    std::string morseLetter(const std::string& c) {
        static const std::map<std::string, std::string> m = {
            { ".-", "A" }, { "-...", "B" }, { "-.-.", "C" }, { "-..", "D" }, { ".", "E" }, { "..-.", "F" }, { "--.", "G" },
            { "....", "H" }, { "..", "I" }, { ".---", "J" }, { "-.-", "K" }, { ".-..", "L" }, { "--", "M" }, { "-.", "N" },
            { "---", "O" }, { ".--.", "P" }, { "--.-", "Q" }, { ".-.", "R" }, { "...", "S" }, { "-", "T" }, { "..-", "U" },
            { "...-", "V" }, { ".--", "W" }, { "-..-", "X" }, { "-.--", "Y" }, { "--..", "Z" }, { "-----", "0" },
            { ".----", "1" }, { "..---", "2" }, { "...--", "3" }, { "....-", "4" }, { ".....", "5" }, { "-....", "6" },
            { "--...", "7" }, { "---..", "8" }, { "----.", "9" },
        };
        auto it = m.find(c);
        return it == m.end() ? "" : it->second;
    }

    void MorseKeyer::reset() {
        run = 0;
        state = false;
        code.clear();
        word.clear();
        unit = 0;
        ons.clear();
    }

    std::string MorseKeyer::push(bool on) {
        if (on == state) {
            run++;
            // A long gap ends the word
            if (!on && unit > 0 && run > 7 * unit && (!code.empty() || !word.empty())) {
                if (!code.empty()) { word += morseLetter(code); }
                code.clear();
                std::string w = word;
                word.clear();
                return w;
            }
            return "";
        }
        int len = run;
        if (state) {
            // A mark ended: learn the dot length from the shortest recent marks
            ons.push_back(len);
            if (ons.size() > 12) { ons.erase(ons.begin()); }
            std::vector<int> s = ons;
            std::sort(s.begin(), s.end());
            double dot = s[0];
            if (s.size() >= 3 && s.back() > 2 * s[0]) { unit = dot; }
            else if (unit == 0) { unit = dot; }
            code += len >= 2 * std::max(1.0, unit) ? "-" : ".";
        }
        else if (len >= 2.5 * std::max(1.0, unit) && !code.empty()) {
            word += morseLetter(code);
            code.clear();
        }
        state = on;
        run = 1;
        return "";
    }

    const double IlsMode::IQ_RATE = 24000.0;

    IlsMode::IlsMode(bool glideslope) : gs(glideslope) { reset(); }

    void IlsMode::reset() {
        env.clear();
        blk.clear();
        keyer.reset();
        ident.clear();
        m90 = m150 = 0;
        carrier = false;
        identLevel = 0;
    }

    void IlsMode::process(const cf* iq, int n) {
        for (int i = 0; i < n; i++) {
            float a = std::abs(iq[i]);
            env.push_back(a);
            if (!gs) {
                blk.push_back(a);
                if ((int)blk.size() == 240) { identBlock(); }
            }
            if ((int)env.size() == (int)IQ_RATE) { second(); }
        }
    }

    void IlsMode::identBlock() {
        // 1020 Hz level over 10 ms against a slowly following reference
        double mean = 0;
        for (float v : blk) { mean += v; }
        mean /= blk.size();
        std::vector<float> x(blk.size());
        for (size_t i = 0; i < blk.size(); i++) { x[i] = (float)(blk[i] - mean); }
        double lv = std::abs(goertzel(x.data(), (int)x.size(), 1020.0, IQ_RATE)) * 2 / x.size() / std::max(1e-9, mean);
        identLevel = std::max(lv, identLevel * 0.999);
        bool on = lv > 0.03 && lv > identLevel * 0.4;
        std::string w = keyer.push(on);
        if (!w.empty()) { ident = w; }
        blk.clear();
    }

    void IlsMode::second() {
        double mean = 0;
        for (float v : env) { mean += v; }
        mean /= env.size();
        std::vector<float> x(env.size());
        for (size_t i = 0; i < env.size(); i++) { x[i] = (float)(env[i] - mean); }
        int n = (int)x.size();
        double k = 2.0 / n / std::max(1e-12, mean);
        m90 = std::abs(goertzel(x.data(), n, 90.0, IQ_RATE)) * k;
        m150 = std::abs(goertzel(x.data(), n, 150.0, IQ_RATE)) * k;
        // An ILS carries 20% (localiser) or 40% (glideslope) of each tone: both must be there
        carrier = m90 > 0.05 && m150 > 0.05 && m90 + m150 < 1.2;
        env.clear();
        secondsSinceEvent++;
        if (!carrier) { return; }
        bool newIdent = !ident.empty() && ident != lastIdent;
        if (newIdent || secondsSinceEvent >= 30) {
            secondsSinceEvent = 0;
            lastIdent = ident;
            emit(gs ? "ILS glideslope" : "ILS localiser", ident.empty() ? "carrier" : "ident " + ident, status());
        }
    }

    std::string IlsMode::status() {
        if (!carrier) { return "No ILS signal (needs both 90 Hz and 150 Hz)"; }
        double ddm = m90 - m150;
        std::string where;
        if (std::abs(ddm) < 0.005) { where = gs ? "on the glide path" : "on the centreline"; }
        else if (gs) { where = ddm > 0 ? "above the glide path (fly down)" : "below the glide path (fly up)"; }
        else { where = ddm > 0 ? "left of the centreline (fly right)" : "right of the centreline (fly left)"; }
        return fmt("90 Hz %.1f%%, 150 Hz %.1f%%, DDM %.3f: %s", m90 * 100, m150 * 100, ddm, where.c_str()) +
               (ident.empty() ? "" : ", ident " + ident);
    }
}
