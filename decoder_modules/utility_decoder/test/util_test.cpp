// Tests for the Utility Decoder's modes, on synthetic signals made here.
// Build: cl /std:c++17 /O2 /EHsc /Isrc test\util_test.cpp src\util\*.cpp
#include "util/common.h"
#include "util/tones.h"
#include "util/afsk.h"
#include "util/nav.h"
#include <cstdio>
#include <random>
#include <string>
#include <vector>

using namespace util;

static int failures = 0;
static std::mt19937 rng(11);

static void check(bool ok, const std::string& what) {
    printf("  %s %s\n", ok ? "ok  " : "FAIL", what.c_str());
    if (!ok) { failures++; }
}

// ---- Signal makers ------------------------------------------------------------------------------------

struct Audio {
    double rate;
    std::vector<float> s;
    explicit Audio(double r) : rate(r) {}
    void tone(double f, double ms, double amp = 0.5, double f2 = 0) {
        int n = (int)(rate * ms / 1000);
        for (int i = 0; i < n; i++) {
            double t = (double)(s.size()) / rate;
            double v = amp * std::sin(2 * PI * f * t);
            if (f2 > 0) { v += amp * std::sin(2 * PI * f2 * t); }
            s.push_back((float)v);
        }
    }
    void silence(double ms) { s.insert(s.end(), (size_t)(rate * ms / 1000), 0.0f); }
};

// FM with the given deviation (Hz per unit of audio), plus noise
static std::vector<cf> fmMod(const std::vector<float>& a, double rate, double dev, double noise) {
    std::normal_distribution<double> g(0.0, noise);
    std::vector<cf> out;
    double ph = 0;
    for (float v : a) {
        ph += 2 * PI * dev * v / rate;
        out.push_back(cf((float)(std::cos(ph) + g(rng)), (float)(std::sin(ph) + g(rng))));
    }
    return out;
}

static std::vector<cf> amMod(const std::vector<float>& a, double noise) {
    std::normal_distribution<double> g(0.0, noise);
    std::vector<cf> out;
    for (float v : a) { out.push_back(cf((float)(1.0 + v + g(rng)), (float)g(rng))); }
    return out;
}

template <class M>
static std::vector<Event> run(M& m, const std::vector<cf>& iq) {
    std::vector<Event> ev;
    m.onEvent = [&](const Event& e) { ev.push_back(e); };
    for (size_t off = 0; off < iq.size(); off += 1000) { m.process(&iq[off], (int)std::min<size_t>(1000, iq.size() - off)); }
    return ev;
}

// AFSK 1200 bits (1 = 1200 Hz) with continuous phase
static void afskBits(Audio& a, const std::vector<int>& bits) {
    static double ph = 0;
    double spb = a.rate / 1200.0, acc = 0;
    for (int b : bits) {
        acc += spb;
        int n = (int)acc;
        acc -= n;
        for (int i = 0; i < n; i++) {
            ph += 2 * PI * (b ? 1200.0 : 1800.0) / a.rate;
            a.s.push_back((float)(0.5 * std::sin(ph)));
        }
    }
}

int main() {
    printf("DTMF\n");
    {
        Audio a(DtmfMode::IQ_RATE);
        a.silence(300);
        const char* keys = "123A#";
        static const double R[4] = { 697, 770, 852, 941 }, C[4] = { 1209, 1336, 1477, 1633 };
        static const char K[4][5] = { "123A", "456B", "789C", "*0#D" };
        auto press = [&](char k) {
            for (int r = 0; r < 4; r++) {
                for (int c = 0; c < 4; c++) {
                    if (K[r][c] == k) { a.tone(R[r], 60, 0.3, C[c]); }
                }
            }
            a.silence(60);
        };
        for (const char* p = keys; *p; p++) { press(*p); }
        a.silence(2000);
        for (const char* p = "07700900123"; *p; p++) { press(*p); }
        a.silence(2000);
        DtmfMode m;
        auto ev = run(m, fmMod(a.s, DtmfMode::IQ_RATE, 3000, 0.05));
        check(ev.size() == 2 && ev[0].summary == "123A#", "keys 123A#: " + (ev.empty() ? std::string("nothing") : ev[0].summary));
        check(ev.size() == 2 && ev[1].summary.find("hidden") != std::string::npos, "a phone number is hidden: " + (ev.size() > 1 ? ev[1].summary : std::string("nothing")));
    }

    printf("5-tone selcall\n");
    {
        struct Case {
            const char* sys;
            std::vector<int> idx;
            double ms;
            const char* want;
        };
        std::vector<Case> cases = {
            { "ZVEI1", { 1, 2, 3, 4, 5 }, 70, "12345" },
            { "CCIR", { 1, 14, 2, 14, 3 }, 100, "11223" },
            { "EEA", { 5, 4, 3, 2, 1 }, 40, "54321" },
        };
        for (auto& c : cases) {
            const SelcallSystem* s = nullptr;
            for (auto& x : selcallSystems()) {
                if (std::string(x.name) == c.sys) { s = &x; }
            }
            Audio a(SelcallMode::IQ_RATE);
            a.silence(300);
            for (int i : c.idx) { a.tone(s->tones[i], c.ms, 0.5); }
            a.silence(500);
            SelcallMode m;
            auto ev = run(m, fmMod(a.s, SelcallMode::IQ_RATE, 3000, 0.1));
            std::string got = ev.empty() ? "nothing" : ev[0].kind + " " + ev[0].summary;
            check(ev.size() == 1 && got == std::string("Selcall ") + c.sys + " " + c.want, std::string(c.sys) + ": " + got);
        }
        Audio a(SelcallMode::IQ_RATE);
        a.silence(200);
        a.tone(1750, 1000);
        a.silence(500);
        SelcallMode m;
        auto ev = run(m, fmMod(a.s, SelcallMode::IQ_RATE, 3000, 0.1));
        check(ev.size() == 1 && ev[0].detail.find("1750") != std::string::npos, "1750 Hz tone burst: " + (ev.empty() ? std::string("nothing") : ev[0].summary + ", " + ev[0].detail));
        // Speech-like audio (gliding tones and noise) gives nothing
        Audio v(SelcallMode::IQ_RATE);
        std::normal_distribution<double> g(0.0, 0.2);
        double ph = 0;
        for (int i = 0; i < 24000 * 4; i++) {
            double f = 300 + 250 * std::sin(i / 3000.0) + 150 * std::sin(i / 700.0);
            ph += 2 * PI * f / v.rate;
            v.s.push_back((float)(0.3 * std::sin(ph) + 0.2 * std::sin(2.1 * ph) + g(rng)));
        }
        SelcallMode m2;
        auto ev2 = run(m2, fmMod(v.s, SelcallMode::IQ_RATE, 3000, 0.1));
        check(ev2.empty(), "4 s of speech-like audio: " + std::to_string(ev2.size()) + " events");
    }

    printf("MDC1200\n");
    for (int errors : { 0, 2 }) {
        uint8_t d[7] = { 0x01, 0x80, 0x12, 0x34, 0, 0, 0 };
        uint16_t c = mdc::crc(d, 4);
        d[4] = c & 0xFF;
        d[5] = c >> 8;
        std::vector<int> coded;
        for (int i = 0; i < 24; i++) { coded.push_back(i & 1); }   // preamble
        for (int i = 39; i >= 0; i--) { coded.push_back((mdc::SYNC >> i) & 1); }
        auto p = mdc::encodePacket(d);
        for (int e = 0; e < errors; e++) { p[17 + 40 * e] ^= 1; }
        coded.insert(coded.end(), p.begin(), p.end());
        for (int i = 0; i < 16; i++) { coded.push_back(0); }
        // NRZI: send a tone change for a 1
        std::vector<int> tx;
        int s = 0;
        for (int b : coded) {
            s ^= b;
            tx.push_back(s);
        }
        Audio a(MdcMode::IQ_RATE);
        a.silence(200);
        afskBits(a, tx);
        a.silence(200);
        MdcMode m;
        auto ev = run(m, fmMod(a.s, MdcMode::IQ_RATE, 3000, 0.1));
        std::string got = ev.empty() ? "nothing" : ev[0].summary + ", " + ev[0].detail;
        check(ev.size() == 1 && ev[0].summary == "unit 1234" && ev[0].detail.find("end of call") != std::string::npos,
              std::to_string(errors) + " bad bits: " + got);
    }

    printf("FleetSync II\n");
    {
        std::vector<int> bits;
        for (int i = 0; i < 20; i++) { bits.push_back(i & 1); }
        for (int i = 20; i >= 0; i--) { bits.push_back((fleetsync::SYNC21 >> i) & 1); }
        int blk[128] = { 0 };
        auto put = [&](int abs, int len, int v) {
            for (int i = 0; i < len; i++) { blk[abs - 21 + i] = (v >> (len - 1 - i)) & 1; }
        };
        // Flags: not emergency (22, 24 set), not paging (26 set), not end (27 set), ANI (29)
        for (int f : { 22, 24, 26, 27, 29 }) { blk[f - 21] = 1; }
        put(37, 8, 101 - 99);
        put(45, 12, 1001 - 999);
        put(57, 12, 1002 - 999);
        fleetsync::seal(blk);
        fleetsync::seal(blk + 64);
        blk[50] ^= 1;   // one bad bit
        bits.insert(bits.end(), blk, blk + 128);
        for (int i = 0; i < 10; i++) { bits.push_back(0); }
        Audio a(FleetSyncMode::IQ_RATE);
        a.silence(200);
        afskBits(a, bits);
        a.silence(200);
        FleetSyncMode m;
        auto ev = run(m, fmMod(a.s, FleetSyncMode::IQ_RATE, 3000, 0.1));
        std::string got = ev.empty() ? "nothing" : ev[0].summary + ", " + ev[0].detail;
        check(ev.size() == 1 && ev[0].summary == "101-1001 to 101-1002" && ev[0].detail.find("ANI") != std::string::npos, got);
    }

    printf("AFSK noise\n");
    {
        std::normal_distribution<double> g(0.0, 1.0);
        std::vector<cf> iq;
        for (int i = 0; i < 24000 * 60; i++) { iq.push_back(cf((float)g(rng), (float)g(rng))); }
        MdcMode m;
        FleetSyncMode f;
        auto e1 = run(m, iq);
        auto e2 = run(f, iq);
        check(e1.empty() && e2.empty(), "60 s of noise: " + std::to_string(e1.size()) + " MDC, " + std::to_string(e2.size()) + " FleetSync");
    }

    printf("ELT swept tone\n");
    {
        Audio a(EltMode::IQ_RATE);
        double ph = 0;
        for (int i = 0; i < 24000 * 5; i++) {
            double t = i / 24000.0, frac = std::fmod(t * 3.0, 1.0);
            double f = 1600 - 1200 * frac;   // down from 1600 to 400 Hz, 3 times a second
            ph += 2 * PI * f / a.rate;
            a.s.push_back((float)(0.7 * std::sin(ph)));
        }
        EltMode m;
        auto ev = run(m, amMod(a.s, 0.2));
        check(ev.size() == 1 && ev[0].alert, "5 s of sweeps: " + (ev.empty() ? std::string("nothing") : ev[0].summary));
        Audio b(EltMode::IQ_RATE);
        b.tone(1000, 5000, 0.5);
        EltMode m2;
        auto ev2 = run(m2, amMod(b.s, 0.2));
        check(ev2.empty(), "a steady tone: " + std::to_string(ev2.size()) + " events");
    }

    printf("ILS\n");
    for (bool gs : { false, true }) {
        Audio a(IlsMode::IQ_RATE);
        double d90 = gs ? 0.35 : 0.225, d150 = gs ? 0.45 : 0.175;   // localiser: 90 Hz ahead; glideslope: 150 Hz ahead
        // Ident "ILL" at 7 words a minute (dot 170 ms), 1020 Hz at 10%
        std::string morse = gs ? "" : ".. .-.. .-..";
        std::vector<int> key;   // 10 ms steps
        for (char c : morse) {
            if (c == '.') { key.insert(key.end(), 17, 1); }
            if (c == '-') { key.insert(key.end(), 51, 1); }
            key.insert(key.end(), c == ' ' ? 34 : 17, 0);
        }
        key.insert(key.end(), 200, 0);
        int secs = 8;
        for (int i = 0; i < 24000 * secs; i++) {
            double t = i / 24000.0;
            size_t k = (size_t)(t * 100) % std::max<size_t>(1, key.size());
            double id = (!key.empty() && key[k]) ? 0.1 * std::sin(2 * PI * 1020 * t) : 0;
            a.s.push_back((float)(d90 * std::sin(2 * PI * 90 * t) + d150 * std::sin(2 * PI * 150 * t) + id));
        }
        IlsMode m(gs);
        auto ev = run(m, amMod(a.s, 0.05));
        std::string st = m.status();
        bool where = gs ? st.find("below the glide path") != std::string::npos : st.find("left of the centreline") != std::string::npos;
        bool identOk = gs || st.find("ident ILL") != std::string::npos;
        check(m.carrier && where && identOk && !ev.empty(), std::string(gs ? "glideslope: " : "localiser: ") + st);
    }

    printf("\n%s\n", failures ? (std::to_string(failures) + " FAILED").c_str() : "All checks passed");
    return failures ? 1 : 0;
}
