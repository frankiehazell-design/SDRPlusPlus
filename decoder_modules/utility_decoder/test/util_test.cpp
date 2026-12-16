// Tests for the Utility Decoder's modes, on synthetic signals made here.
// Build: cl /std:c++17 /O2 /EHsc /Isrc test\util_test.cpp src\util\*.cpp
#include "util/common.h"
#include "util/tones.h"
#include "util/afsk.h"
#include "util/nav.h"
#include "util/ft8.h"
#include "util/wspr.h"
#include "util/navtex.h"
#include "util/olivia.h"
#include "util/mfsk.h"
#include "util/hell.h"
#include "util/wmbus.h"
#include "util/zwave.h"
#include "util/sondes.h"
#include "util/dstar.h"
#include "util/lora.h"
#include "util/gps.h"
#include "util/dab.h"
#include "util/pskburst.h"
#include "util/hrpt.h"
extern "C" {
#include "ft8lib/message.h"
#include "ft8lib/encode.h"
}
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

    printf("FT8 / FT4\n");
    for (bool ft4 : { false, true }) {
        const char* texts[] = { "CQ G4ABC IO91", "M0XYZ G4ABC -12", "G4ABC M0XYZ RR73" };
        double hz[] = { 800, 1500, 2200 };
        double rate = FtxMode::iqRate(ft4), sym = ft4 ? 0.048 : 0.160, slot = ft4 ? 7.5 : 15.0;
        size_t n = (size_t)(rate * slot * 2.2);
        std::vector<cf> iq(n);
        std::normal_distribution<double> g(0.0, 1.0);
        for (auto& v : iq) { v = cf((float)(0.3 * g(rng)), (float)(0.3 * g(rng))); }
        for (int k = 0; k < 3; k++) {
            ftx_message_t msg;
            ftx_message_init(&msg);
            ftx_message_encode(&msg, NULL, texts[k]);
            uint8_t tones[105];
            if (ft4) { ft4_encode(msg.payload, tones); }
            else { ft8_encode(msg.payload, tones); }
            int nn = ft4 ? 105 : 79;
            // Starting 0.5 s into the first slot; continuous phase FSK, 1/sym Hz per tone step
            double ph = 0, start = 0.5 * rate;
            int sps = (int)std::lround(sym * rate);
            for (int s = 0; s < nn; s++) {
                double f = hz[k] - 1500.0 + tones[s] / sym;
                for (int i = 0; i < sps; i++) {
                    size_t at = (size_t)start + (size_t)s * sps + i;
                    ph += 2 * PI * f / rate;
                    iq[at] += cf((float)(0.05 * std::cos(ph)), (float)(0.05 * std::sin(ph)));
                }
            }
        }
        FtxMode m(ft4);
        m.setTime(0.0);
        auto ev = run(m, iq);
        int found = 0;
        for (const char* t : texts) {
            for (auto& e : ev) { found += e.summary == t; }
        }
        std::string got;
        for (auto& e : ev) { got += "[" + e.summary + "] "; }
        check(found == 3 && ev.size() == 3, std::string(ft4 ? "FT4" : "FT8") + ", 3 signals at -12 dB in 2.5 kHz: " + got);
    }

    printf("WSPR\n");
    {
        struct Tx {
            const char* call;
            const char* grid;
            int dbm;
            double hz;   // baseband offset of tone 0
        };
        Tx tx[] = { { "G4ABC", "IO91", 37, -40.0 }, { "M0XYZ", "JO01", 23, 55.0 } };
        double rate = WsprMode::IQ_RATE;
        std::vector<cf> iq((size_t)(rate * 125));
        std::normal_distribution<double> g(0.0, 1.0);
        for (auto& v : iq) { v = cf((float)(0.217 * g(rng)), (float)(0.217 * g(rng))); }   // -24 dB in 2.5 kHz
        for (auto& t : tx) {
            uint8_t sym[wspr::NSYM];
            bool ok = wspr::encode(t.call, t.grid, t.dbm, sym);
            if (!ok) { check(false, std::string("encode ") + t.call); }
            double ph = 0;
            size_t at = (size_t)rate;   // 1 s after the even minute
            for (int j = 0; j < wspr::NSYM; j++) {
                double f = t.hz + sym[j] * 12000.0 / 8192.0;
                for (int i = 0; i < wspr::SPS; i++) {
                    ph += 2 * PI * f / rate;
                    iq[at++] += cf((float)(0.05 * std::cos(ph)), (float)(0.05 * std::sin(ph)));
                }
            }
        }
        WsprMode m;
        m.setTime(0.0);
        auto ev = run(m, iq);
        std::string got;
        for (auto& e : ev) { got += "[" + e.summary + ", " + e.detail + "] "; }
        bool a = false, b = false;
        for (auto& e : ev) {
            a |= e.summary == "G4ABC IO91 37";
            b |= e.summary == "M0XYZ JO01 23";
        }
        check(a && b && ev.size() == 2, "2 beacons at -24 dB in 2.5 kHz: " + got);
        // Noise only
        std::vector<cf> nz((size_t)(rate * 125));
        for (auto& v : nz) { v = cf((float)(0.217 * g(rng)), (float)(0.217 * g(rng))); }
        WsprMode m2;
        m2.setTime(0.0);
        auto ev2 = run(m2, nz);
        check(ev2.empty(), "2 minutes of noise: " + std::to_string(ev2.size()) + " spots");
    }

    printf("NAVTEX / MSF\n");
    {
        // SITOR-B: phasing (alpha/rep), then the text; DX in even slots, RX copy 5 slots... earlier (odd slots).
        bool f = false;
        std::string body = "ZCZC EA12\r\nWZ 1234\r\nDOVER STRAIT. BUOY 51-03N 001-09E UNLIT.\r\nNNNN\r\n";
        std::vector<int> dxc;
        for (int k = 0; k < 12; k++) { dxc.push_back(ccir476::ALPHA); }
        auto t = ccir476::encode(body, f);
        dxc.insert(dxc.end(), t.begin(), t.end());
        for (int k = 0; k < 6; k++) { dxc.push_back(ccir476::ALPHA); }
        // Slots: even = DX[j], odd = RX copy of DX[j-2]... the RX copy of a character comes 5 slots (2.5 chars) before its DX
        std::vector<int> slots;
        int nC = (int)dxc.size();
        for (int j = 0; j < nC + 3; j++) {
            slots.push_back(j < nC ? dxc[j] : ccir476::ALPHA);
            int r = j + 3;   // RX sent in slot 2j+1 carries the character whose DX is in slot 2(j+3) = 2j+6, 5 slots later
            slots.push_back(r < nC ? dxc[r] : (r - nC < 0 ? ccir476::REP : ccir476::REP));
        }
        // Damage some DX copies: the RX copy must fill in
        for (int j = 30; j < (int)slots.size(); j += 22) { slots[j] = 0x7F; }
        std::vector<int> bitsv;
        for (int k = 0; k < 40; k++) { bitsv.push_back(k & 1); }   // idle before
        for (int c : slots) {
            for (int i = 0; i < 7; i++) { bitsv.push_back((c >> i) & 1); }
        }
        for (int k = 0; k < 40; k++) { bitsv.push_back(k & 1); }
        double rate = NavtexMode::IQ_RATE, ph = 0;
        std::vector<cf> iq;
        std::normal_distribution<double> g(0.0, 1.0);
        for (int b : bitsv) {
            for (int i = 0; i < 10; i++) {
                ph += 2 * PI * (b ? 85.0 : -85.0) / rate;
                iq.push_back(cf((float)(std::cos(ph) + 0.25 * g(rng)), (float)(std::sin(ph) + 0.25 * g(rng))));
            }
        }
        NavtexMode m;
        auto ev = run(m, iq);
        std::string got;
        for (auto& e : ev) { got += "[" + e.summary + " | " + e.detail + "] "; }
        check(ev.size() == 1 && ev[0].summary == "station E, Navigational warning, no. 12" &&
                  ev[0].detail.find("DOVER STRAIT. BUOY 51-03N 001-09E UNLIT.") != std::string::npos,
              "NAVTEX message with damaged characters: " + got);

        // MSF: 3 minutes of 60 kHz-style carrier keying at a 1 kHz sample rate
        std::vector<cf> ms;
        int a[60], b[60];
        for (int mi = 0; mi < 3; mi++) {
            msf::encode(2026, 12, 16, 3, 20, 30 + mi, false, a, b);
            for (int sec = 0; sec < 60; sec++) {
                int off = sec == 0 ? 500 : 100 + 100 * a[sec] + (b[sec] && !a[sec] ? 100 : 0);
                for (int i = 0; i < 1000; i++) {
                    bool keyed = i < 100 || (sec != 0 && ((i >= 100 && i < 200 && a[sec]) || (i >= 200 && i < 300 && b[sec])));
                    if (sec == 0) { keyed = i < 500; }
                    (void)off;
                    float amp = keyed ? 0.0f : 1.0f;
                    ms.push_back(cf((float)(amp + 0.05 * g(rng)), (float)(0.05 * g(rng))));
                }
            }
        }
        MsfMode mm;
        auto ev2 = run(mm, ms);
        std::string got2;
        for (auto& e : ev2) { got2 += "[" + e.summary + " " + e.detail + "] "; }
        bool okm = false;
        for (auto& e : ev2) { okm |= e.summary == "2026-12-16 20:31 GMT" || e.summary == "2026-12-16 20:32 GMT"; }
        check(okm && got2.find("parity") == std::string::npos, "MSF minutes: " + got2);
    }

    printf("Olivia / Contestia\n");
    {
        struct Case {
            bool contestia;
            int tones, bw;
            double offHz, snrNoise;
        };
        Case cases[] = { { false, 32, 1000, 0.0, 0.5 }, { false, 8, 250, 20.0, 0.5 }, { true, 8, 250, -15.0, 0.5 }, { true, 16, 500, 0.0, 0.5 } };
        for (auto& c : cases) {
            olivia::Params p = { c.contestia, c.tones, c.bw };
            OliviaMode m(c.contestia, c.tones, c.bw);
            double rate = m.iqRate();
            int N = 2 * c.tones, bps = p.bitsPerSymbol(), spb = p.symbolsPerBlock();
            std::string text = "\rCQ CQ DE G4ABC G4ABC IO91 PSE K\r";
            while (text.size() % bps) { text += ' '; }
            std::vector<int> syms;
            for (int k = 0; k < 3 * spb; k++) { syms.push_back((int)(rng() % c.tones)); }   // tuning-in noise
            syms.clear();
            for (size_t k = 0; k < text.size(); k += bps) {
                uint8_t blk[64];
                olivia::encodeBlock(p, (const uint8_t*)text.data() + k, blk);
                for (int t = 0; t < spb; t++) { syms.push_back(blk[t]); }
            }
            std::vector<cf> iq((size_t)(N * (syms.size() + 40)));
            std::normal_distribution<double> g(0.0, 1.0);
            for (auto& v : iq) { v = cf((float)(c.snrNoise * g(rng)), (float)(c.snrNoise * g(rng))); }
            size_t at = (size_t)(N * 10 + 7);
            for (int s : syms) {
                int k = olivia::toneOf(s);
                double f = (k - (c.tones - 1) / 2.0) * p.baud() + c.offHz;
                double ph0 = (rng() % 4) * PI / 2;
                for (int i = 0; i < 2 * N; i++) {
                    double w = std::pow(std::sin(PI * (i + 0.5) / (2 * N)), 2);
                    double ph = ph0 + 2 * PI * f * i / rate;
                    iq[at + i] += cf((float)(w * std::cos(ph)), (float)(w * std::sin(ph)));
                }
                at += N;
            }
            auto ev = run(m, iq);
            std::string got;
            for (auto& e : ev) { got += "[" + e.summary + "] "; }
            bool ok = got.find("CQ CQ DE G4ABC G4ABC IO91 PSE K") != std::string::npos;
            check(ok, fmt("%s %d/%d, %+.0f Hz off, noise %.1f: ", c.contestia ? "Contestia" : "Olivia", c.tones, c.bw, c.offHz, c.snrNoise) + got);
        }
        OliviaMode m(false, 32, 1000);
        std::vector<cf> nz((size_t)(m.iqRate() * 30));
        std::normal_distribution<double> g(0.0, 1.0);
        for (auto& v : nz) { v = cf((float)(0.5 * g(rng)), (float)(0.5 * g(rng))); }
        auto ev = run(m, nz);
        std::string got;
        for (auto& e : ev) { got += "[" + e.summary + "] "; }
        check(ev.empty(), "30 s of noise prints nothing: " + got);
    }

    printf("MFSK16 / MFSK32\n");
    for (double baud : { 15.625, 31.25 }) {
        MfskMode m(baud);
        double rate = m.iqRate();
        int N = 32;
        std::string text = "\r\nCQ CQ DE G4ABC G4ABC PSE K\r\n                    ";
        auto syms = mfsk::encodeSymbols(text);
        std::vector<cf> iq((size_t)(N * (syms.size() + 60)));
        std::normal_distribution<double> g(0.0, 1.0);
        for (auto& v : iq) { v = cf((float)(0.6 * g(rng)), (float)(0.6 * g(rng))); }
        size_t at = (size_t)(N * 20 + 5);
        double ph = 0, off = baud > 20 ? -20.0 : 10.0;
        for (int s : syms) {
            double f = (mfsk::gray(s) - 7.5) * baud + off;
            for (int i = 0; i < N; i++) {
                ph += 2 * PI * f / rate;
                iq[at++] += cf((float)std::cos(ph), (float)std::sin(ph));
            }
        }
        auto ev = run(m, iq);
        std::string got;
        for (auto& e : ev) { got += "[" + e.summary + "] "; }
        check(got == "[CQ CQ DE G4ABC G4ABC PSE K] ", fmt("MFSK at %.2f baud, %+.0f Hz off: ", baud, off) + got);
    }
    {
        MfskMode m(15.625);
        std::vector<cf> nz((size_t)(m.iqRate() * 30));
        std::normal_distribution<double> g(0.0, 1.0);
        for (auto& v : nz) { v = cf((float)(0.6 * g(rng)), (float)(0.6 * g(rng))); }
        auto ev = run(m, nz);
        check(ev.empty(), "MFSK16: 30 s of noise prints nothing (" + std::to_string(ev.size()) + ")");
    }

    printf("Feld Hell\n");
    {
        // A made-up pattern of columns (not a real font): 60 columns of letters, then blank
        std::vector<int> colsSent;
        for (int c = 0; c < 60; c++) {
            int v = (c % 6 == 5) ? 0 : (int)((rng() & rng() & 0x3FFF) | 0x0300);   // about a third lit
            colsSent.push_back(v);
        }
        double rate = HellMode::IQ_RATE;
        std::vector<cf> iq;
        std::normal_distribution<double> g(0.0, 1.0);
        auto pad = [&](double secs) {
            for (int i = 0; i < (int)(secs * rate); i++) { iq.push_back(cf((float)(0.05 * g(rng)), (float)(0.05 * g(rng)))); }
        };
        pad(1.0);
        double ph = 0;
        for (int c : colsSent) {
            for (int r = 0; r < 14; r++) {
                bool on = (c >> r) & 1;   // bit r = r-th pixel sent (bottom first)
                for (int i = 0; i < 10; i++) {
                    ph += 2 * PI * 30.0 / rate;
                    float a = on ? 1.0f : 0.0f;
                    iq.push_back(cf((float)(a * std::cos(ph) + 0.05 * g(rng)), (float)(a * std::sin(ph) + 0.05 * g(rng))));
                }
            }
        }
        pad(5.0);
        HellMode m;
        auto ev = run(m, iq);
        int right = 0, total = 0;
        const auto& st = m.lastStrip();
        // Hell has no column sync: compare the pixel streams at the best pixel offset
        std::vector<int> sentPx, gotPx;
        for (int c : colsSent) {
            for (int r = 0; r < 14; r++) { sentPx.push_back((c >> r) & 1); }
        }
        for (int c = 0; c < m.lastColumns(); c++) {
            for (int r = 0; r < 14; r++) { gotPx.push_back(st[(size_t)c * 14 + (13 - r)] > 128); }
        }
        int bestRight = 0, bestOff = 0;
        total = (int)sentPx.size();
        for (int off = -40 * 14; off < 40 * 14; off++) {
            right = 0;
            for (int i = 0; i < total; i++) {
                int j = i + off;
                if (j >= 0 && j < (int)gotPx.size()) { right += sentPx[i] == gotPx[j]; }
            }
            if (right > bestRight) {
                bestRight = right;
                bestOff = off;
            }
        }
        printf("    (offset %d pixels)\n", bestOff);
        check(ev.size() == 1 && total > 700 && bestRight > 0.95 * total,
              fmt("Feld Hell strip: %d events, %d columns, %d of %d pixels right", (int)ev.size(), m.lastColumns(), bestRight, total));
        HellMode m2;
        std::vector<cf> nz((size_t)(rate * 30));
        for (auto& v : nz) { v = cf((float)(0.05 * g(rng)), (float)(0.05 * g(rng))); }
        auto ev2 = run(m2, nz);
        check(ev2.empty(), "Feld Hell: 30 s of noise saves nothing (" + std::to_string(ev2.size()) + ")");
    }

    printf("Wireless M-Bus\n");
    {
        // Kamstrup water meter, ID 12345678 (BCD, never shown), version 0x1B, type 7
        std::vector<uint8_t> blk1 = { 0, 0x44, 0x2D, 0x2C, 0x78, 0x56, 0x34, 0x12, 0x1B, 0x07 };
        std::vector<uint8_t> data(30);
        for (size_t i = 0; i < data.size(); i++) { data[i] = (uint8_t)(0x70 + i * 3); }
        auto fa = wmbus::frameA(blk1, data);
        // Format B: L counts everything after itself, one CRC at the end
        std::vector<uint8_t> fb = blk1;
        fb.insert(fb.end(), data.begin(), data.end());
        fb[0] = (uint8_t)(fb.size() + 1);
        uint16_t c = wmbus::crc(fb.data(), (int)fb.size());
        fb.push_back((uint8_t)(c >> 8));
        fb.push_back((uint8_t)c);
        struct Case {
            const char* name;
            std::vector<uint8_t> chips;
            bool modeS;
            const char* mode;
        };
        std::vector<Case> cases = { { "mode C, format A", wmbus::chipsC(fa, false), false, "mode C, format A" },
                                    { "mode C, format B", wmbus::chipsC(fb, true), false, "mode C, format B" },
                                    { "mode T", wmbus::chipsT(fa), false, "mode T" },
                                    { "mode S", wmbus::chipsS(fa), true, "mode S" } };
        auto bad = fa;
        bad[15] ^= 1;
        cases.push_back({ "corrupted (mode T)", wmbus::chipsT(bad), false, "" });
        for (auto& cs : cases) {
            WmbusMode m(cs.modeS);
            double rate = m.iqRate(), chipRate = cs.modeS ? 32768.0 : 100000.0, dev = 50000.0;
            std::vector<cf> iq((size_t)(rate * 0.01));
            std::normal_distribution<double> g(0.0, 1.0);
            double ph = 0;
            size_t at = iq.size();
            iq.resize(iq.size() + (size_t)(cs.chips.size() * rate / chipRate) + (size_t)(rate * 0.01));
            for (size_t i = 0; i < (size_t)(cs.chips.size() * rate / chipRate); i++) {
                int chip = cs.chips[(size_t)(i * chipRate / rate)];
                ph += 2 * PI * (20000.0 + (chip ? dev : -dev)) / rate;
                iq[at + i] = cf((float)std::cos(ph), (float)std::sin(ph));
            }
            for (auto& v : iq) { v += cf((float)(0.15 * g(rng)), (float)(0.15 * g(rng))); }
            auto ev = run(m, iq);
            std::string got;
            for (auto& e : ev) { got += "[" + e.summary + " | " + e.detail + "] "; }
            bool ok = *cs.mode ? (ev.size() == 1 && ev[0].summary == "Kamstrup (KAM) water meter" && ev[0].detail.find(cs.mode) == 0 &&
                                  got.find("12345678") == std::string::npos)
                               : ev.empty();
            check(ok, std::string(cs.name) + ": " + got);
        }
    }

    printf("Z-Wave\n");
    for (int rc : { 1, 2, 3 }) {
        bool r3 = rc == 3;
        auto f = zwave::frame(0xC0FFEE42, 5, 1, 1, { 0x25, 0x03, 0xFF }, r3);   // node 5 to node 1: Switch Binary report
        auto chips = zwave::chips(f, rc);
        ZwaveMode m(r3);
        double rate = m.iqRate(), chipRate = rc == 1 ? 19200.0 : rc == 2 ? 40000.0 : 100000.0, dev = rc == 3 ? 29000.0 : 20000.0;
        std::vector<cf> iq((size_t)(rate * 0.01));
        size_t at = iq.size(), len = (size_t)(chips.size() * rate / chipRate);
        iq.resize(at + len + (size_t)(rate * 0.01));
        double ph = 0;
        for (size_t i = 0; i < len; i++) {
            ph += 2 * PI * (-15000.0 + (chips[(size_t)(i * chipRate / rate)] ? dev : -dev)) / rate;
            iq[at + i] = cf((float)std::cos(ph), (float)std::sin(ph));
        }
        std::normal_distribution<double> g(0.0, 1.0);
        for (auto& v : iq) { v += cf((float)(0.15 * g(rng)), (float)(0.15 * g(rng))); }
        auto ev = run(m, iq);
        std::string got;
        for (auto& e : ev) { got += "[" + e.summary + " | " + e.detail + "] "; }
        check(ev.size() == 1 && ev[0].summary == "node 5 to node 1: Switch Binary" && ev[0].detail.find(fmt("R%d", rc)) == 0 &&
                  ev[0].detail.find("...42") != std::string::npos && got.find("C0FFEE") == std::string::npos,
              fmt("R%d: ", rc) + got);
    }

    printf("Radiosondes (M10, M20, DFM, iMet)\n");
    {
        std::normal_distribution<double> g(0.0, 1.0);
        // FM-modulate NRZ symbols
        auto fsk = [&](const std::vector<uint8_t>& sym, double rate, double symRate, double dev, double noise) {
            std::vector<cf> iq((size_t)(rate * 0.05));
            double ph = 0;
            size_t len = (size_t)(sym.size() * rate / symRate);
            for (size_t i = 0; i < len; i++) {
                ph += 2 * PI * (3000.0 + (sym[(size_t)(i * symRate / rate)] ? dev : -dev)) / rate;
                iq.push_back(cf((float)std::cos(ph), (float)std::sin(ph)));
            }
            iq.resize(iq.size() + (size_t)(rate * 0.05));
            for (auto& v : iq) { v += cf((float)(noise * g(rng)), (float)(noise * g(rng))); }
            return iq;
        };
        auto be32 = [](std::vector<uint8_t>& f, int at, int32_t v) {
            for (int i = 0; i < 4; i++) { f[at + i] = (uint8_t)(v >> (24 - 8 * i)); }
        };
        // M10: frame of 0x65 bytes
        {
            std::vector<uint8_t> f(0x65, 0);
            f[0] = 0x64;
            f[1] = 0x9F;
            const double B60B60 = (double)(1 << 30) / 90.0;
            be32(f, 0x0E, (int32_t)std::lround(51.47120 * B60B60));
            be32(f, 0x12, (int32_t)std::lround(-0.45360 * B60B60));
            be32(f, 0x16, 12345678);   // 12345.678 m
            f[0x5D] = 0x03;
            f[0x5F] = 0x92;
            f[0x60] = 0x39;
            f[0x61] = 0x30;
            uint16_t cs = sonde::checkM10(f.data(), 0x63);
            f[0x63] = (uint8_t)(cs >> 8);
            f[0x64] = (uint8_t)cs;
            auto sym = sonde::mxxSymbols(f);
            MxxMode m(false);
            auto ev = run(m, fsk(sym, 96000.0, 19230.0, 4800.0, 0.2));
            std::string got;
            for (auto& e : ev) { got += "[" + e.summary + " | " + e.detail + "] "; }
            check(ev.size() == 1 && ev[0].summary.find("M10 ") == 0 && ev[0].detail == "51.47120, -0.45360, 12346 m", "M10: " + got);
            // A corrupted copy fails the checksum
            f[0x20] ^= 0x10;
            MxxMode m2(false);
            check(run(m2, fsk(sonde::mxxSymbols(f), 96000.0, 19230.0, 4800.0, 0.2)).empty(), "M10 corrupted: nothing");
        }
        // M20: 0x46 bytes
        {
            std::vector<uint8_t> f(0x46, 0);
            f[0] = 0x45;
            f[1] = 0x20;
            be32(f, 0x1C, 51471200);
            be32(f, 0x20, -453600);
            f[0x08] = 0x12;   // 0x12D687 = 1234567 -> 12345.67 m
            f[0x09] = 0xD6;
            f[0x0A] = 0x87;
            f[0x12] = 0x55;
            f[0x13] = 0x24;
            f[0x14] = 0x01;
            uint16_t cs = sonde::checkM10(f.data(), 0x44);
            f[0x44] = (uint8_t)(cs >> 8);
            f[0x45] = (uint8_t)cs;
            MxxMode m(true);
            auto ev = run(m, fsk(sonde::mxxSymbols(f), 96000.0, 19200.0, 4800.0, 0.2));
            std::string got;
            for (auto& e : ev) { got += "[" + e.summary + " | " + e.detail + "] "; }
            check(ev.size() == 1 && ev[0].summary.find("M20 ") == 0 && ev[0].detail == "51.47120, -0.45360, 12346 m", "M20: " + got);
        }
        // DFM: frames carrying blocks 0..8 two at a time (position mode 2: lat 2, lon 3, alt 4)
        {
            std::vector<std::vector<uint8_t>> blocks;
            blocks.push_back(sonde::dfmBlock(0, 0x00000200u, 0));   // mode 2
            blocks.push_back(sonde::dfmBlock(1, 0, 0));
            blocks.push_back(sonde::dfmBlock(2, (uint32_t)514712000, 0));
            blocks.push_back(sonde::dfmBlock(3, (uint32_t)(int32_t)-4536000, 0));
            blocks.push_back(sonde::dfmBlock(4, 1234567u, 0));   // 12345.67 m
            blocks.push_back(sonde::dfmBlock(5, 0, 0));
            blocks.push_back(sonde::dfmBlock(6, 0, 0));
            blocks.push_back(sonde::dfmBlock(7, 0, 0));
            uint32_t date = (2026u << 20) | (12u << 16) | (16u << 11) | (13u << 6) | 45u;
            blocks.push_back(sonde::dfmBlock(8, date, 0x0900));
            blocks.push_back(sonde::dfmBlock(0, 0x00000200u, 0));
            std::vector<uint8_t> sym;
            std::vector<uint8_t> conf(7, 0);
            for (size_t i = 0; i + 1 < blocks.size(); i += 2) {
                auto s = sonde::dfmSymbols(conf, blocks[i], blocks[i + 1]);
                // one symbol error per frame, which the Hamming code corrects
                s[100 + 2 * i] ^= 1;
                s[101 + 2 * i] ^= 1;
                sym.insert(sym.end(), s.begin(), s.end());
            }
            DfmMode m;
            auto ev = run(m, fsk(sym, 50000.0, 5000.0, 2000.0, 0.2));
            std::string got;
            for (auto& e : ev) { got += "[" + e.summary + " | " + e.detail + "] "; }
            check(ev.size() == 1 && ev[0].detail == "51.47120, -0.45360, 12346 m at 2026-12-16 13:45 UTC", "DFM: " + got);
        }
        // iMet: Bell 202 AFSK over FM
        {
            auto pkt = sonde::imetGps(51.4712f, -0.4536f, 12345, 9, 13, 45, 30);
            std::vector<uint8_t> bytes(10, 0xFF);   // idle
            bytes.insert(bytes.end(), pkt.begin(), pkt.end());
            auto bits = sonde::uartBits(bytes);
            for (int i = 0; i < 20; i++) { bits.insert(bits.begin(), 1); }
            double rate = 48000.0, ph = 0, aph = 0;
            std::vector<cf> iq;
            for (size_t i = 0; i < (size_t)(bits.size() * rate / 1200.0); i++) {
                double tone = bits[(size_t)(i * 1200.0 / rate)] ? 1200.0 : 2200.0;
                aph += 2 * PI * tone / rate;
                ph += 2 * PI * 3000.0 * std::sin(aph) / rate;
                iq.push_back(cf((float)std::cos(ph), (float)std::sin(ph)) + cf((float)(0.2 * g(rng)), (float)(0.2 * g(rng))));
            }
            ImetMode m;
            auto ev = run(m, iq);
            std::string got;
            for (auto& e : ev) { got += "[" + e.summary + " | " + e.detail + "] "; }
            check(ev.size() == 1 && ev[0].detail == "51.47120, -0.45360, 12345 m, 9 satellites, 13:45:30", "iMet: " + got);
        }
    }

    printf("D-STAR\n");
    {
        dstar::Header h;
        h.flags[0] = 0x40;
        h.rpt2 = "GB7XX  G";
        h.rpt1 = "GB7XX  B";
        h.ur = "CQCQCQ";
        h.my = "M0ABC";
        h.suffix = "5100";
        auto bits = dstar::encodeHeader(h);
        // the interleaver must be a permutation: a round trip without noise
        dstar::Header back;
        check(dstar::decodeHeader(bits.data(), back) && back.my == "M0ABC" && back.ur == "CQCQCQ" && back.rpt1 == "GB7XX  B", "header round trip");
        std::normal_distribution<double> g(0.0, 1.0);
        for (int inv = 0; inv < 2; inv++) {
            std::vector<uint8_t> all;
            for (int i = 0; i < 64; i++) { all.push_back((uint8_t)((i & 1) ^ 1)); }   // 1010...
            for (const char* p = "111011001010000"; *p; p++) { all.push_back((uint8_t)(*p - '0')); }
            all.insert(all.end(), bits.begin(), bits.end());
            // a few bit errors in the header, which the code corrects
            for (int k : { 120, 300, 555 }) { all[79 + k] ^= 1; }
            for (int i = 0; i < 400; i++) { all.push_back((uint8_t)(rng() & 1)); }   // voice frames
            double rate = 48000.0, ph = 0;
            std::vector<cf> iq((size_t)(rate * 0.05));
            Biquad shape;
            shape.lowpass(2400.0, rate);
            for (size_t i = 0; i < (size_t)(all.size() * rate / 4800.0); i++) {
                int b = all[(size_t)(i * 4800.0 / rate)] ^ inv;
                ph += 2 * PI * (1200.0 * shape.step(b ? 1.0f : -1.0f)) / rate;
                iq.push_back(cf((float)std::cos(ph), (float)std::sin(ph)));
            }
            iq.resize(iq.size() + 4800);
            for (auto& v : iq) { v += cf((float)(0.25 * g(rng)), (float)(0.25 * g(rng))); }
            DstarMode m;
            auto ev = run(m, iq);
            std::string got;
            for (auto& e : ev) { got += "[" + e.summary + " | " + e.detail + "] "; }
            got += m.status();
            check(ev.size() == 1 && ev[0].summary == "M0ABC/5100 to CQCQCQ" && ev[0].detail == "via GB7XX  B > GB7XX  G",
                  std::string(inv ? "inverted: " : "") + got);
        }
        // Noise alone: no headers
        DstarMode m;
        std::vector<cf> iq(48000 * 5);
        for (auto& v : iq) { v = cf((float)g(rng), (float)g(rng)); }
        check(run(m, iq).empty(), "noise: nothing");
    }

    printf("LoRa\n");
    {
        std::normal_distribution<double> g(0.0, 1.0);
        struct C {
            int sf;
            double bw;
            int sw;
            double snrDb, cfoHz;
            int tau;
            const char* want;
        };
        for (C c : { C{ 11, 250000.0, 0x2B, 0.0, 3100.0, 777, "Meshtastic (LongFast)" }, C{ 7, 125000.0, 0x34, 5.0, -2000.0, 37, "LoRaWAN" },
                     C{ 9, 125000.0, 0x12, -5.0, 500.0, 300, "private LoRa network" }, C{ 12, 125000.0, 0x34, -15.0, 1200.0, 1000, "LoRaWAN" } }) {
            std::vector<int> data;
            for (int i = 0; i < 30; i++) { data.push_back((int)(rng() % (1u << c.sf))); }
            auto pk = lora::packet(c.sf, c.sw, data);
            std::vector<cf> iq((size_t)(c.tau + (5 << c.sf)), cf(0, 0));
            iq.insert(iq.end(), pk.begin(), pk.end());
            iq.resize(iq.size() + (size_t)(6 << c.sf), cf(0, 0));
            double amp = std::pow(10.0, c.snrDb / 20.0), ph = 0;
            for (size_t i = 0; i < iq.size(); i++) {
                ph += 2 * PI * c.cfoHz / c.bw;
                iq[i] = iq[i] * cf((float)(amp * std::cos(ph)), (float)(amp * std::sin(ph))) +
                        cf((float)(g(rng) / std::sqrt(2.0)), (float)(g(rng) / std::sqrt(2.0)));
            }
            LoraMode m(c.bw);
            auto ev = run(m, iq);
            std::string got;
            for (auto& e : ev) { got += "[" + e.summary + " | " + e.detail + "] "; }
            check(ev.size() == 1 && ev[0].summary == c.want && ev[0].detail.find(fmt("SF%d,", c.sf)) == 0 &&
                      ev[0].detail.find("30 data symbols") != std::string::npos,
                  fmt("SF%d %.0f dB: ", c.sf, c.snrDb) + got);
        }
        LoraMode m(125000.0);
        std::vector<cf> iq(125000 * 4);
        for (auto& v : iq) { v = cf((float)g(rng), (float)g(rng)); }
        check(run(m, iq).empty(), "noise: nothing");
    }

    printf("GPS L1\n");
    {
        // First 10 chips of PRN 1-4 in octal: 1440, 1620, 1710, 1744 (IS-GPS-200)
        const int first[4] = { 01440, 01620, 01710, 01744 };
        for (int p = 1; p <= 4; p++) {
            auto c = gps::caCode(p);
            int v = 0;
            for (int i = 0; i < 10; i++) { v = v << 1 | c[(size_t)i]; }
            check(v == first[p - 1], fmt("PRN %d first chips %o", p, v));
        }
        std::normal_distribution<double> g(0.0, 1.0);
        struct S {
            int prn;
            double cn0, dop, phaseChips;
        };
        std::vector<S> sats = { { 5, 46, 2300, 123.4 }, { 17, 41, -1700, 800.0 }, { 29, 43, 4100, 10.0 } };
        std::vector<std::vector<int>> codes;
        for (auto& s : sats) { codes.push_back(gps::caCode(s.prn)); }
        size_t n = (size_t)(gps::RATE * 0.004);
        std::vector<cf> iq(n);
        for (size_t i = 0; i < n; i++) {
            double t = i / gps::RATE;
            cf v((float)(g(rng) / std::sqrt(2.0)), (float)(g(rng) / std::sqrt(2.0)));   // noise power 1 over 2.048 MHz
            for (size_t k = 0; k < sats.size(); k++) {
                double amp = std::sqrt(std::pow(10.0, sats[k].cn0 / 10.0) / gps::RATE);
                int chip = (int)std::floor(std::fmod(t * 1.023e6 + 1023.0 - sats[k].phaseChips, 1023.0));
                double sgn = codes[k][(size_t)chip] ? -1.0 : 1.0;
                v += std::polar((float)(amp * sgn), (float)(2 * PI * sats[k].dop * t));
            }
            iq[i] = v;
        }
        GpsMode m;
        m.process(iq.data(), (int)iq.size());
        m.finishNow();
        std::string got;
        for (auto& s : m.lastResult) { got += fmt("G%02d %.0f dB-Hz %.0f Hz %.1f; ", s.prn, s.cn0, s.dopplerHz, s.codePhaseChips); }
        bool ok = m.lastResult.size() == 3;
        for (auto& s : sats) {
            bool hit = false;
            for (auto& r : m.lastResult) {
                hit = hit || (r.prn == s.prn && std::abs(r.dopplerHz - s.dop) <= 500 && std::abs(r.cn0 - s.cn0) < 4 &&
                              std::abs(std::remainder(r.codePhaseChips - s.phaseChips, 1023.0)) < 1.5);
            }
            ok = ok && hit;
        }
        check(ok, "three satellites: " + got);
        // Noise alone
        for (auto& v : iq) { v = cf((float)(g(rng) / std::sqrt(2.0)), (float)(g(rng) / std::sqrt(2.0))); }
        GpsMode m2;
        m2.process(iq.data(), (int)iq.size());
        m2.finishNow();
        check(m2.lastResult.empty(), fmt("noise: %d found", (int)m2.lastResult.size()));
    }

    printf("DAB\n");
    {
        // FIC coding round trip
        std::vector<std::vector<uint8_t>> fibs = { dab::fig1Label(0, 0xCE15, "Test Mux"), dab::fig1Label(1, 0xC221, "Station One"), {} };
        auto bits = dab::encodeFicBlock(fibs);
        std::vector<float> soft(bits.size());
        for (size_t i = 0; i < bits.size(); i++) { soft[i] = bits[i] ? -1.0f : 1.0f; }
        for (int k = 0; k < 60; k++) { soft[(size_t)(rng() % soft.size())] *= -1.0f; }   // some errors
        std::vector<std::vector<uint8_t>> back;
        dab::decodeFicBlock(soft.data(), back);
        check(bits.size() == 2304 && back.size() == 3 && !back[0].empty() && !back[1].empty() && !back[2].empty(), "FIC block round trip, 60 bit errors");

        const char* names[] = { "BBC Radio 1", "BBC Radio 2", "BBC Radio 3", "BBC Radio 4", "BBC 5 Live" };
        std::vector<cf> iq(20000, cf(0, 0));
        for (int f = 0; f < 3; f++) {
            std::vector<std::vector<uint8_t>> blocks;
            for (int b = 0; b < 4; b++) {
                int k = (f * 4 + b) % 5;
                blocks.push_back(dab::encodeFicBlock({ dab::fig1Label(0, 0xCE15, "BBC National DAB"), dab::fig1Label(1, 0xC221 + (uint32_t)k, names[k]), {} }));
            }
            auto fr = dab::frame(blocks, 77u + f);
            iq.insert(iq.end(), fr.begin(), fr.end());
        }
        iq.resize(iq.size() + 20000, cf(0, 0));
        std::normal_distribution<double> g(0.0, 1.0);
        double ph = 0, sigma = std::sqrt(0.1 / 2.0);   // 10 dB SNR
        for (auto& v : iq) {
            ph += 2 * PI * 1700.0 / dab::RATE;
            v = v * std::polar(1.0f, (float)ph) + cf((float)(sigma * g(rng)), (float)(sigma * g(rng)));
        }
        DabMode m;
        auto ev = run(m, iq);
        std::string got;
        for (auto& e : ev) { got += "[" + e.kind + ": " + e.summary + "] "; }
        check(m.ensemble == "BBC National DAB" && m.services.size() == 5 && m.services[0xC224] == "BBC Radio 4", got + m.status());
        DabMode m2;
        std::vector<cf> noise(dab::FRAME * 3);
        for (auto& v : noise) { v = cf((float)g(rng), (float)g(rng)); }
        check(run(m2, noise).empty(), "noise: nothing");
    }

    printf("PSK bursts (Iridium, Inmarsat-C, HFDL)\n");
    {
        std::normal_distribution<double> g(0.0, 1.0);
        // Root-raised-cosine-ish shaping: a Hann-windowed sinc over 6 symbols
        auto psk = [&](double rate, double baud, int M, double seconds, double offHz, double snrDb) {
            int sps = (int)std::lround(rate / baud);
            size_t nsym = (size_t)(seconds * baud);
            std::vector<cf> up(nsym * (size_t)sps + (size_t)(6 * sps), cf(0, 0));
            for (size_t k = 0; k < nsym; k++) { up[k * (size_t)sps] = std::polar(1.0f, (float)(2 * PI * (rng() % M) / M + PI / 4)); }
            std::vector<float> h((size_t)(6 * sps + 1));
            for (int i = 0; i <= 6 * sps; i++) {
                double tt = (i - 3.0 * sps) / sps;
                double sinc = std::abs(tt) < 1e-9 ? 1.0 : std::sin(PI * tt) / (PI * tt);
                h[(size_t)i] = (float)(sinc * (0.5 + 0.5 * std::cos(PI * (i - 3.0 * sps) / (3.0 * sps))));
            }
            std::vector<cf> y(up.size());
            for (size_t i = 0; i < up.size(); i++) {
                cf a(0, 0);
                for (size_t j = 0; j < h.size() && j <= i; j++) { a += up[i - j] * h[j]; }
                y[i] = a;
            }
            double sig = 0;
            for (auto& v : y) { sig += std::norm(v); }
            sig /= y.size();
            double sigma = std::sqrt(sig / std::pow(10.0, snrDb / 10.0) / 2.0);
            double ph = 0;
            for (auto& v : y) {
                ph += 2 * PI * offHz / rate;
                v = v * std::polar(1.0f, (float)ph) + cf((float)(sigma * g(rng)), (float)(sigma * g(rng)));
            }
            return y;
        };
        auto r = PskBurstMode::analyse(psk(250000, 25000, 4, 0.0083, 3000, 15), 250000, 25000);
        check(std::abs(r.baud - 25000) < 600 && r.order == 4 && std::abs(r.offsetHz - 3000) < 300, fmt("Iridium-like: %.0f Bd order %d %+.0f Hz", r.baud, r.order, r.offsetHz));
        r = PskBurstMode::analyse(psk(9600, 1200, 2, 1.0, -150, 10), 9600, 1200);
        check(std::abs(r.baud - 1200) < 20 && r.order == 2 && std::abs(r.offsetHz + 150) < 10, fmt("Inmarsat-C-like: %.0f Bd order %d %+.0f Hz", r.baud, r.order, r.offsetHz));
        r = PskBurstMode::analyse(psk(12600, 1800, 8, 1.8, 40, 15), 12600, 1800);   // 7 samples a symbol in the generator
        check(std::abs(r.baud - 1800) < 40 && r.order == 8, fmt("HFDL-like 8-PSK: %.0f Bd order %d", r.baud, r.order));
        // Bursts through the mode
        std::vector<cf> iq;
        for (int b = 0; b < 3; b++) {
            iq.resize(iq.size() + 20000);
            auto x = psk(250000, 25000, 4, 0.0083, -5000, 15);
            iq.insert(iq.end(), x.begin(), x.end());
        }
        iq.resize(iq.size() + 300000);
        for (size_t i = 0; i < iq.size(); i++) { iq[i] += cf((float)(0.05 * g(rng)), (float)(0.05 * g(rng))); }
        PskBurstMode m("Iridium", 250000, 25000, false, 4);
        auto ev = run(m, iq);
        check(ev.size() >= 1 && ev[0].summary.find("QPSK") != std::string::npos, "Iridium bursts: " + (ev.empty() ? m.status() : ev[0].summary + " | " + ev[0].detail));
        std::vector<cf> noise(250000);
        for (auto& v : noise) { v = cf((float)g(rng), (float)g(rng)); }
        PskBurstMode m2("Iridium", 250000, 25000, false, 4);
        check(run(m2, noise).empty(), "noise: nothing");
    }

    printf("HRPT\n");
    {
        auto pat = [](int line, int p, int c) -> uint16_t { return (uint16_t)((p / 2 + 100 * line + 37 * c) & 0x3FF); };
        std::vector<int> bits;
        for (int i = 0; i < 2000; i++) { bits.push_back((int)(rng() & 1)); }
        for (int l = 0; l < 2; l++) {
            auto w = hrpt::frameWords(l, pat);
            for (uint16_t v : w) {
                for (int k = 9; k >= 0; k--) { bits.push_back((v >> k) & 1); }
            }
        }
        for (int i = 0; i < 5000; i++) { bits.push_back((int)(rng() & 1)); }
#ifdef HRPT_DEBUG
        double rate = 2400000.0, chipRate = 2 * hrpt::BITRATE, ph = 0, y = 0, offHz = 0, nz = 0;
#else
        double rate = 2400000.0, chipRate = 2 * hrpt::BITRATE * (1 + 20e-6), ph = 0, y = 0, offHz = 15000.0, nz = 0.15;
#endif
        std::normal_distribution<double> g(0.0, 1.0);
        std::vector<cf> iq;
        size_t nChips = bits.size() * 2;
        auto chipAt = [&](size_t c) {
            int b = bits[std::min(c / 2, bits.size() - 1)];
            return (c % 2 == 0) == (b == 1) ? 1.0 : -1.0;   // split-phase: 1 = high then low
        };
        for (size_t i = 0; i + 2 < (size_t)(nChips * rate / chipRate); i++) {
            // The chip waveform averaged over this sample's interval, then a gentle band limit
            double a = i * chipRate / rate, bnd = (i + 1) * chipRate / rate, v = 0;
            for (size_t c = (size_t)a; (double)c < bnd; c++) { v += chipAt(c) * (std::min(bnd, (double)c + 1) - std::max(a, (double)c)); }
            v /= (bnd - a);
            y += 0.8 * (v - y);
            ph += 2 * PI * offHz / rate;
            iq.push_back(std::polar(1.0f, (float)(ph + 1.17 * y)) + cf((float)(nz * g(rng)), (float)(nz * g(rng))));
        }
        HrptMode m;
        run(m, iq);
#ifdef HRPT_DEBUG
        {
            // Best alignment of the decoded bits against what was sent, in windows along the stream
            auto& d = m.dbgBits;
            printf("    decoded %zu bits, sent %zu\n", d.size(), bits.size());
            for (size_t w = 0; w + 2000 < d.size(); w += 20000) {
                int bestErr = 1 << 30, bestLag = 0;
                for (int lag = -60; lag <= 60; lag++) {
                    int err = 0;
                    for (size_t i = w; i < w + 2000; i++) {
                        long j = (long)i + lag;
                        if (j < 0 || j >= (long)bits.size()) { err++; continue; }
                        err += d[i] != bits[(size_t)j];
                    }
                    if (err < bestErr) { bestErr = err; bestLag = lag; }
                }
                printf("    at %zu: lag %d, %d/2000 errors\n", w, bestLag, bestErr);
            }
        }
#endif
        int good = 0, total = 0;
        for (size_t l = 0; l < m.lines.size(); l++) {
            for (int p = 0; p < hrpt::PIXELS; p++) {
                total++;
                good += m.lines[l][(size_t)p] == pat((int)l, p, 1);
            }
        }
        check(m.lines.size() == 2 && good > total * 0.99, fmt("%d lines, %d of %d pixels right; ", (int)m.lines.size(), good, total) + m.status());
    }

    printf("\n%s\n", failures ? (std::to_string(failures) + " FAILED").c_str() : "All checks passed");
    return failures ? 1 : 0;
}
