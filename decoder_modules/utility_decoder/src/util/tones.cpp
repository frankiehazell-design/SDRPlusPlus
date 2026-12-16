#include "tones.h"
#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <map>

namespace util {
    std::string fmt(const char* f, ...) {
        char b[512];
        va_list a;
        va_start(a, f);
        vsnprintf(b, sizeof(b), f, a);
        va_end(a);
        return b;
    }

    std::string hex(uint64_t v, int digits) {
        static const char* h = "0123456789ABCDEF";
        std::string s(digits, '0');
        for (int i = digits - 1; i >= 0; i--) {
            s[i] = h[v & 15];
            v >>= 4;
        }
        return s;
    }

    // ---- ToneTracker -----------------------------------------------------------------------------------

    ToneTracker::ToneTracker(double rate) : rate(rate) {
        hop = (int)(rate * HOP_MS / 1000);
        win = 2 * hop;
        buf.assign(win, 0.0f);
    }

    void ToneTracker::reset() {
        std::fill(buf.begin(), buf.end(), 0.0f);
        fill = 0;
        freq = purity = level = 0;
    }

    bool ToneTracker::push(float x) {
        buf[win - hop + fill] = x;
        if (++fill < hop) { return false; }
        analyse();
        std::copy(buf.begin() + hop, buf.end(), buf.begin());
        fill = 0;
        return true;
    }

    void ToneTracker::analyse() {
        // Mix the window down at f0 and sum each half: power picks the coarse bin, the phase step between the halves
        // gives the offset from it
        double e = energy(buf.data(), win);
        level = std::sqrt(e / win);
        if (e < 1e-12) {
            freq = purity = 0;
            return;
        }
        int half = hop;
        double bestP = 0, bestF = 0;
        std::complex<double> b1, b2;
        for (double f0 = 250; f0 <= 3100; f0 += 25) {
            std::complex<double> z1, z2, rot(1, 0), step = std::polar(1.0, -2 * PI * f0 / rate);
            for (int i = 0; i < half; i++) {
                z1 += rot * (double)buf[i];
                rot *= step;
            }
            for (int i = half; i < win; i++) {
                z2 += rot * (double)buf[i];
                rot *= step;
            }
            double p = std::norm(z1 + z2);
            if (p > bestP) {
                bestP = p;
                bestF = f0;
                b1 = z1;
                b2 = z2;
            }
        }
        double dphi = std::arg(b2 * std::conj(b1));
        freq = bestF + dphi * rate / (2 * PI * half);
        // A pure tone of amplitude A: |z1+z2| = A*win/2, energy = A^2*win/2, so p*2/(win*e) = 1
        purity = std::min(1.0, bestP * 2.0 / ((double)win * e));
    }

    // ---- DTMF ------------------------------------------------------------------------------------------

    const double DtmfMode::IQ_RATE = 24000.0;
    static const double DTMF_ROW[4] = { 697, 770, 852, 941 };
    static const double DTMF_COL[4] = { 1209, 1336, 1477, 1633 };
    static const char DTMF_KEYS[4][5] = { "123A", "456B", "789C", "*0#D" };
    static const int DTMF_WIN = 720;   // 30 ms at 24 kHz: 33 Hz bins
    static const int DTMF_HOP = 240;   // 10 ms

    DtmfMode::DtmfMode() : fm(IQ_RATE) { reset(); }

    void DtmfMode::reset() {
        fm.reset();
        dc.reset();
        buf.assign(DTMF_WIN, 0.0f);
        fill = hopFill = 0;
        last = cur = 0;
        curRun = 0;
        silentHops = 0;
        seq.clear();
    }

    std::string DtmfMode::shown(const std::string& d) {
        int digits = 0;
        for (char c : d) { digits += (c >= '0' && c <= '9'); }
        if (digits >= 7) { return fmt("%d digits (looks like a phone number: hidden)", (int)d.size()); }
        return d;
    }

    void DtmfMode::process(const cf* iq, int n) {
        for (int i = 0; i < n; i++) {
            float a = dc.step(fm.step(iq[i]));
            if (fill < DTMF_WIN) { buf[fill++] = a; }
            else {
                std::copy(buf.begin() + 1, buf.end(), buf.begin());
                buf[DTMF_WIN - 1] = a;
            }
            if (fill == DTMF_WIN && ++hopFill >= DTMF_HOP) {
                hopFill = 0;
                block();
            }
        }
    }

    void DtmfMode::block() {
        double e = energy(buf.data(), DTMF_WIN);
        char key = 0;
        if (e > 1e-6) {
            double r[4], c[4];
            for (int k = 0; k < 4; k++) {
                r[k] = std::norm(goertzel(buf.data(), DTMF_WIN, DTMF_ROW[k], IQ_RATE));
                c[k] = std::norm(goertzel(buf.data(), DTMF_WIN, DTMF_COL[k], IQ_RATE));
            }
            int ri = (int)(std::max_element(r, r + 4) - r), ci = (int)(std::max_element(c, c + 4) - c);
            bool ok = true;
            for (int k = 0; k < 4; k++) {
                if (k != ri && r[k] * 6 > r[ri]) { ok = false; }
                if (k != ci && c[k] * 6 > c[ci]) { ok = false; }
            }
            double twist = r[ri] / std::max(1e-30, c[ci]);
            // Both tones together must hold most of the energy (a tone pair, not voice)
            double share = (r[ri] + c[ci]) * 2.0 / ((double)DTMF_WIN * e);
            if (ok && twist < 8 && twist > 1.0 / 8 && share > 0.6) { key = DTMF_KEYS[ri][ci]; }
        }
        if (key && key == cur) { curRun++; }
        else {
            cur = key;
            curRun = key ? 1 : 0;
        }
        if (key && curRun == 2 && key != last) {
            // Two hops in a row (40 ms or more): a key press
            seq += key;
            last = key;
            silentHops = 0;
        }
        if (!key) {
            last = 0;
            if (!seq.empty() && ++silentHops >= 150) {   // 1.5 s without a key ends the sequence
                emit("DTMF", shown(seq), fmt("%d keys", (int)seq.size()));
                seq.clear();
            }
        }
    }

    std::string DtmfMode::status() { return seq.empty() ? "Listening" : "Keys so far: " + shown(seq); }

    // ---- 5-tone selcall --------------------------------------------------------------------------------

    const std::vector<SelcallSystem>& selcallSystems() {
        // From multimon-ng's tables. E is the repeat tone in ZVEI1, CCIR and EEA.
        static const std::vector<SelcallSystem> s = {
            { "ZVEI1", { 2400, 1060, 1160, 1270, 1400, 1530, 1670, 1830, 2000, 2200, 2800, 810, 970, 885, 2600, 680 }, 14 },
            { "ZVEI2", { 2400, 1060, 1160, 1270, 1400, 1530, 1670, 1830, 2000, 2200, 885, 825, 740, 680, 970, 2600 }, -1 },
            { "ZVEI3", { 2400, 1060, 1160, 1270, 1400, 1530, 1670, 1830, 2000, 2200, 885, 810, 2800, 680, 970, 2600 }, -1 },
            { "DZVEI", { 2200, 970, 1060, 1160, 1270, 1400, 1530, 1670, 1830, 2000, 825, 740, 2600, 885, 2400, 680 }, -1 },
            { "CCIR", { 1981, 1124, 1197, 1275, 1358, 1446, 1540, 1640, 1747, 1860, 2400, 930, 2247, 991, 2110, 1055 }, 14 },
            { "EEA", { 1981, 1124, 1197, 1275, 1358, 1446, 1540, 1640, 1747, 1860, 1055, 930, 2400, 991, 2110, 2247 }, 14 },
        };
        return s;
    }

    const double SelcallMode::IQ_RATE = 24000.0;

    SelcallMode::SelcallMode() : fm(IQ_RATE), tt(IQ_RATE) { reset(); }

    void SelcallMode::reset() {
        fm.reset();
        dc.reset();
        tt.reset();
        runF = 0;
        runHops = gapHops = quietHops = 0;
        runFs.clear();
        seqF.clear();
        seqMs.clear();
    }

    void SelcallMode::process(const cf* iq, int n) {
        for (int i = 0; i < n; i++) {
            if (tt.push(dc.step(fm.step(iq[i])))) { tone(tt.freq, tt.purity); }
        }
    }

    bool SelcallMode::decode(const std::vector<double>& f, const std::vector<int>& ms, std::string& system, std::string& digits) {
        if (f.size() < 4 || f.size() > 8) { return false; }
        double avgMs = 0;
        for (int m : ms) { avgMs += m; }
        avgMs /= ms.size();
        double bestErr = 1e9;
        for (const auto& s : selcallSystems()) {
            std::string d;
            double err = 0;
            bool ok = true;
            for (double x : f) {
                int bi = -1;
                double be = 1e9;
                for (int k = 0; k < 16; k++) {
                    double e = std::abs(x - s.tones[k]) / s.tones[k];
                    if (e < be) {
                        be = e;
                        bi = k;
                    }
                }
                if (be > 0.015) {
                    ok = false;
                    break;
                }
                err += be;
                if (bi == s.repeat && !d.empty()) { d += d.back(); }
                else { d += "0123456789ABCDEF"[bi]; }
            }
            if (!ok) { continue; }
            // CCIR and EEA share their digit tones: tell them apart by tone length (100 ms vs 40 ms)
            std::string name = s.name;
            if (name == "CCIR" && avgMs < 70) { err += 0.01; }
            if (name == "EEA" && avgMs >= 70) { err += 0.01; }
            // ZVEI1 is by far the most used ZVEI variant: prefer it on a tie
            if (name != "ZVEI1" && name != "CCIR" && name != "EEA") { err += 0.0005; }
            if (err < bestErr) {
                bestErr = err;
                system = name;
                digits = d;
            }
        }
        return bestErr < 1e8;
    }

    void SelcallMode::tone(double f, double purity) {
        bool isTone = purity > 0.55 && f > 600 && f < 3000;
        if (isTone && runHops > 0 && std::abs(f - runF) < std::max(12.0, runF * 0.012)) {
            runHops++;
            runFs.push_back(f);
            gapHops = 0;
            quietHops = 0;
            return;
        }
        if (runHops > 0) { endRun(); }
        if (isTone) {
            runF = f;
            runHops = 1;
            runFs.assign(1, f);
            quietHops = 0;
        }
        else if (!seqF.empty() && ++quietHops >= 8) {
            endSequence();
        }
    }

    void SelcallMode::endRun() {
        if (runHops >= 2) {
            std::vector<double> v = runFs;
            std::sort(v.begin(), v.end());
            double med = v[v.size() / 2];
            int ms = (runHops + 1) * ToneTracker::HOP_MS;   // a 20 ms window catches a tone one hop longer than it is
            if (ms >= 600) {
                // A long single tone: a tone burst, not part of a sequence
                if (seqF.empty()) { emit("Tone burst", fmt("%.0f Hz", med), fmt("%d ms%s", ms, std::abs(med - 1750) < 15 ? ", 1750 Hz repeater access tone" : "")); }
            }
            else {
                seqF.push_back(med);
                seqMs.push_back(ms);
            }
        }
        runHops = 0;
        runFs.clear();
    }

    void SelcallMode::endSequence() {
        std::string sys, digits;
        if (decode(seqF, seqMs, sys, digits)) {
            int avg = 0;
            for (int m : seqMs) { avg += m; }
            emit("Selcall " + sys, digits, fmt("%d tones, about %d ms each", (int)seqF.size(), avg / (int)seqMs.size()));
            lastText = sys + " " + digits;
        }
        seqF.clear();
        seqMs.clear();
        quietHops = 0;
    }

    std::string SelcallMode::status() { return lastText.empty() ? "Listening" : "Last: " + lastText; }

    // ---- ELT swept tone --------------------------------------------------------------------------------

    const double EltMode::IQ_RATE = 24000.0;

    EltMode::EltMode() : tt(IQ_RATE) { reset(); }

    void EltMode::reset() {
        dc.reset();
        tt.reset();
        fs.clear();
        hopsSinceEvent = 1 << 20;
        sweepsNow = 0;
    }

    void EltMode::process(const cf* iq, int n) {
        for (int i = 0; i < n; i++) {
            if (tt.push(dc.step(std::abs(iq[i])))) { tone(tt.freq, tt.purity); }
        }
    }

    void EltMode::tone(double f, double purity) {
        fs.push_back(purity > 0.3 && f > 250 && f < 2000 ? f : 0);
        if (fs.size() > 300) { fs.pop_front(); }
        hopsSinceEvent++;
        if (fs.size() < 300 || hopsSinceEvent % 25) { return; }
        // Sweeps in the last 3 s: runs moving one way by 700 Hz or more over 150-650 ms, each ended by a jump back
        int sweeps = 0, dir = 0, startI = -1;
        double startF = 0, prevF = 0;
        for (int i = 0; i < (int)fs.size(); i++) {
            double f = fs[i];
            if (f == 0) { continue; }
            if (startI < 0) {
                startI = i;
                startF = prevF = f;
                dir = 0;
                continue;
            }
            double d = f - prevF;
            int sd = d > 5 ? 1 : (d < -5 ? -1 : 0);
            bool jump = std::abs(d) > 250 || (dir != 0 && sd == -dir && std::abs(d) > 60);
            if (jump) {
                double span = std::abs(prevF - startF);
                int ms = (i - startI) * ToneTracker::HOP_MS;
                if (span >= 700 && ms >= 150 && ms <= 650) { sweeps++; }
                startI = i;
                startF = prevF = f;
                dir = 0;
                continue;
            }
            if (dir == 0 && sd != 0) { dir = sd; }
            prevF = f;
        }
        sweepsNow = sweeps;
        if (sweeps >= 4 && hopsSinceEvent >= 3000) {
            hopsSinceEvent = 0;
            emit("ELT swept tone", fmt("%d sweeps in 3 s", sweeps),
                 "A distress beacon's tone, or a test: real alerts are reported by 406 MHz. Tell the authorities only if it persists.", true);
        }
    }

    std::string EltMode::status() { return sweepsNow ? fmt("%d tone sweeps in the last 3 s", sweepsNow) : "Listening"; }
}
