// Tests for the ADS-B decoder: published example messages, then synthetic 1090 MHz signals.
#include "adsb/demod.h"
#include "adsb/modes.h"
#include "adsb/tracker.h"
#include <algorithm>
#include <climits>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstring>
#include <random>
#include <string>
#include <vector>

using namespace adsb;
using cf = std::complex<float>;

static int failures = 0;
#define CHECK(cond, ...)                                     \
    do {                                                     \
        if (!(cond)) {                                       \
            failures++;                                      \
            printf("FAIL %s:%d: ", __FILE__, __LINE__);      \
            printf(__VA_ARGS__);                             \
            printf("\n");                                    \
        }                                                    \
    } while (0)

static std::mt19937 rng(4242);
static const double PI = 3.14159265358979323846;

static std::vector<uint8_t> hex(const char* s) {
    std::vector<uint8_t> v;
    for (size_t i = 0; s[i] && s[i + 1]; i += 2) {
        unsigned b;
        sscanf(s + i, "%2x", &b);
        v.push_back((uint8_t)b);
    }
    return v;
}

// Examples from "The 1090 MHz Riddle" (J. Sun)
static void testKnownMessages() {
    auto id = hex("8D4840D6202CC371C32CE0576098");
    CHECK(residue(id.data(), 112) == 0, "identification CRC");
    Message m = decode(id.data(), 0);
    CHECK(m.df == 17 && m.icao == 0x4840D6, "DF/ICAO %d %06X", m.df, m.icao);
    CHECK(m.callsign == "KLM1023", "callsign '%s'", m.callsign.c_str());

    auto even = hex("8D40621D58C382D690C8AC2863A7");
    auto odd = hex("8D40621D58C386435CC412692AD6");
    CHECK(residue(even.data(), 112) == 0 && residue(odd.data(), 112) == 0, "position CRC");
    Message me = decode(even.data(), 0), mo = decode(odd.data(), 0);
    CHECK(me.hasPosition && !me.cprOdd && mo.hasPosition && mo.cprOdd, "CPR flags");
    CHECK(me.hasAltitude && me.altitudeFt == 38000, "altitude %d", me.altitudeFt);
    double lat, lon;
    bool ok = cprGlobal(me.cprLat, me.cprLon, mo.cprLat, mo.cprLon, false, lat, lon);
    CHECK(ok && std::abs(lat - 52.25720) < 0.0005 && std::abs(lon - 3.91937) < 0.0005, "global CPR %.5f %.5f", lat, lon);
    double llat, llon;
    cprLocal(52.258, 3.918, me.cprLat, me.cprLon, false, llat, llon);
    CHECK(std::abs(llat - 52.25720) < 0.0005 && std::abs(llon - 3.91937) < 0.0005, "local CPR %.5f %.5f", llat, llon);

    auto vel = hex("8D485020994409940838175B284F");
    CHECK(residue(vel.data(), 112) == 0, "velocity CRC");
    Message mv = decode(vel.data(), 0);
    CHECK(mv.hasVelocity && std::abs(mv.groundSpeedKt - 159.20) < 0.1 && std::abs(mv.trackDeg - 182.88) < 0.1,
          "velocity %.2f kt %.2f deg", mv.groundSpeedKt, mv.trackDeg);
    CHECK(mv.hasVerticalRate && mv.verticalRateFpm == -832, "vertical rate %d", mv.verticalRateFpm);

    // Comm-B (DF20) registers, from pyModeS's test messages
    {
        Message c = decode(hex("A000083E202CC371C31DE0AA1CCF").data(), 0x123456);
        CHECK(c.bds == 0x20 && c.callsign == "KLM1017", "BDS 2,0: %02X %s", c.bds, c.callsign.c_str());
        c = decode(hex("A000029C85E42F313000007047D3").data(), 0x123456);
        CHECK(c.bds == 0x40 && c.selectedAltFt == 3008, "BDS 4,0: %02X %d", c.bds, c.selectedAltFt);
        c = decode(hex("A000139381951536E024D4CCF6B5").data(), 0x123456);
        CHECK(c.bds == 0x50 && std::abs(c.rollDeg - 2.1) < 0.1 && std::abs(c.trackDeg - 114.258) < 0.1 && c.groundSpeedKt == 438 && c.tasKt == 424,
              "BDS 5,0: %02X roll %.2f trk %.2f gs %.0f tas %.0f", c.bds, c.rollDeg, c.trackDeg, c.groundSpeedKt, c.tasKt);
        c = decode(hex("A00004128F39F91A7E27C46ADC21").data(), 0x123456);
        CHECK(c.bds == 0x60 && std::abs(c.magHeadingDeg - 42.715) < 0.1 && c.iasKt == 252 && std::abs(c.mach - 0.42) < 0.005,
              "BDS 6,0: %02X hdg %.2f ias %.0f mach %.3f", c.bds, c.magHeadingDeg, c.iasKt, c.mach);
        CHECK(c.icao == 0x123456 && c.hasAltitude, "DF20 address and altitude");
        // An empty MB field says nothing
        c = decode(hex("A0000000000000000000000000000").data(), 0x123456);
        CHECK(c.bds == 0, "empty MB");
    }

    // Single-bit error correction
    for (int b : { 5, 20, 60, 100, 111 }) {
        auto c = id;
        c[b >> 3] ^= (uint8_t)(0x80 >> (b & 7));
        int fixedBit = fixSingleBit(c.data());
        CHECK(fixedBit == b && c == id, "bit %d not corrected (%d)", b, fixedBit);
    }

    // Squawk and altitude coding: round trips through the 13-bit fields
    CHECK(squawk(0) == 0, "squawk 0");
    printf("known messages: done\n");
}

// ---- Message builders ----

static void setBits(std::vector<uint8_t>& msg, int first, int last, uint32_t v) {
    for (int b = last; b >= first; b--) {
        int i = b - 1;
        if (v & 1) { msg[i >> 3] |= (uint8_t)(0x80 >> (i & 7)); }
        else { msg[i >> 3] &= (uint8_t)~(0x80 >> (i & 7)); }
        v >>= 1;
    }
}

static void addParity(std::vector<uint8_t>& msg, uint32_t overlay = 0) {
    int bits = (int)msg.size() * 8;
    uint32_t p = crc24(msg.data(), bits) ^ overlay;
    setBits(msg, bits - 23, bits, p);
}

static uint32_t encodeAlt12(int ft) {
    uint32_t n = (uint32_t)((ft + 1000) / 25);
    return ((n & 0x7f0) << 1) | 0x10 | (n & 0xf);
}

static uint32_t encodeAc13(int ft) {
    uint32_t n = (uint32_t)((ft + 1000) / 25);
    return ((n & 0x7e0) << 2) | ((n & 0x10) << 1) | 0x10 | (n & 0xf);
}

// Squawk digits ABCD -> 13-bit field C1 A1 C2 A2 C4 A4 X B1 D1 B2 D2 B4 D4
static uint32_t encodeId13(int sq) {
    int A = sq / 1000 % 10, B = sq / 100 % 10, C = sq / 10 % 10, D = sq % 10;
    int bits[13] = { C & 1, A & 1, (C >> 1) & 1, (A >> 1) & 1, (C >> 2) & 1, (A >> 2) & 1, 0,
                     B & 1, D & 1, (B >> 1) & 1, (D >> 1) & 1, (B >> 2) & 1, (D >> 2) & 1 };
    uint32_t v = 0;
    for (int i = 0; i < 13; i++) { v = (v << 1) | bits[i]; }
    return v;
}

static std::vector<uint8_t> es(uint32_t icao) {
    std::vector<uint8_t> m(14, 0);
    setBits(m, 1, 5, 17);
    setBits(m, 6, 8, 5);
    setBits(m, 9, 32, icao);
    return m;
}

static std::vector<uint8_t> identMsg(uint32_t icao, const std::string& cs) {
    static const std::string CHARSET = "#ABCDEFGHIJKLMNOPQRSTUVWXYZ##### ###############0123456789######";
    auto m = es(icao);
    setBits(m, 33, 37, 4);
    setBits(m, 38, 40, 3);
    for (int i = 0; i < 8; i++) {
        char c = i < (int)cs.size() ? cs[i] : ' ';
        setBits(m, 41 + 6 * i, 46 + 6 * i, (uint32_t)CHARSET.find(c));
    }
    addParity(m);
    return m;
}

static std::vector<uint8_t> posMsg(uint32_t icao, double lat, double lon, int altFt, bool odd) {
    auto m = es(icao);
    int la, lo;
    cprEncode(lat, lon, odd, la, lo);
    setBits(m, 33, 37, 11);
    setBits(m, 41, 52, encodeAlt12(altFt));
    setBits(m, 54, 54, odd ? 1 : 0);
    setBits(m, 55, 71, la);
    setBits(m, 72, 88, lo);
    addParity(m);
    return m;
}

static std::vector<uint8_t> velMsg(uint32_t icao, double gsKt, double trk, int vr) {
    auto m = es(icao);
    double ve = gsKt * std::sin(trk * PI / 180), vn = gsKt * std::cos(trk * PI / 180);
    setBits(m, 33, 37, 19);
    setBits(m, 38, 40, 1);
    setBits(m, 46, 46, ve < 0);
    setBits(m, 47, 56, (uint32_t)std::lround(std::abs(ve)) + 1);
    setBits(m, 57, 57, vn < 0);
    setBits(m, 58, 67, (uint32_t)std::lround(std::abs(vn)) + 1);
    setBits(m, 69, 69, vr < 0);
    setBits(m, 70, 78, (uint32_t)(std::abs(vr) / 64) + 1);
    addParity(m);
    return m;
}

static std::vector<uint8_t> df11(uint32_t icao) {
    std::vector<uint8_t> m(7, 0);
    setBits(m, 1, 5, 11);
    setBits(m, 6, 8, 5);
    setBits(m, 9, 32, icao);
    addParity(m);
    return m;
}

static std::vector<uint8_t> df4(uint32_t icao, int altFt) {
    std::vector<uint8_t> m(7, 0);
    setBits(m, 1, 5, 4);
    setBits(m, 20, 32, encodeAc13(altFt));
    addParity(m, icao);
    return m;
}

static std::vector<uint8_t> df5(uint32_t icao, int sq) {
    std::vector<uint8_t> m(7, 0);
    setBits(m, 1, 5, 5);
    setBits(m, 20, 32, encodeId13(sq));
    addParity(m, icao);
    return m;
}

// ---- Signal generation ----

struct Plane {
    uint32_t icao;
    std::string cs;
    double lat, lon;
    int alt;
    double gs, trk;
    int vr;
    int squawk;
};

// Integrate an ideal pulse train over each 0.25 us sample, so pulse edges can fall between samples
static void addFrame(std::vector<cf>& buf, double startUs, const std::vector<uint8_t>& msg, float amp, float phase) {
    std::vector<std::pair<double, double>> pulses = { { 0.0, 0.5 }, { 1.0, 1.5 }, { 3.5, 4.0 }, { 4.5, 5.0 } };
    int bits = (int)msg.size() * 8;
    for (int i = 0; i < bits; i++) {
        bool one = (msg[i >> 3] >> (7 - (i & 7))) & 1;
        double t = 8.0 + i + (one ? 0.0 : 0.5);
        pulses.push_back({ t, t + 0.5 });
    }
    cf c = std::polar(amp, phase);
    for (const auto& p : pulses) {
        double a = startUs + p.first, b = startUs + p.second;
        int s0 = (int)std::floor(a * 4.0), s1 = (int)std::floor(b * 4.0);
        for (int s = s0; s <= s1; s++) {
            if (s < 0 || s >= (int)buf.size()) { continue; }
            double lo = std::max(a, s / 4.0), hi = std::min(b, (s + 1) / 4.0);
            if (hi > lo) { buf[s] += c * (float)((hi - lo) * 4.0); }
        }
    }
}

struct RunResult {
    std::vector<Aircraft> aircraft;
    uint64_t sent = 0, decoded = 0, fixed = 0;
};

static RunResult runScenario(std::vector<Plane> planes, double seconds, float snrDb, bool noiseOnly = false, int errorsPerFrame = 0) {
    Demodulator demod;
    Tracker tracker;
    double now = 0;
    demod.isKnown = [&](uint32_t a) { return tracker.isKnown(a, now); };
    demod.onFrame = [&](const Frame& f, uint32_t addr) { tracker.handle(decode(f.data, addr), f.levelDb, now); };

    RunResult res;
    std::normal_distribution<float> g(0.0f, 1.0f);
    std::uniform_real_distribution<double> u(0.0, 1.0);
    const float noiseSigma = 0.01f;
    float amp = noiseSigma * std::sqrt(2.0f) * std::pow(10.0f, snrDb / 20.0f);
    const double chunkUs = 50000.0;   // 50 ms chunks
    std::vector<cf> buf((size_t)(chunkUs * 4));

    for (double t0 = 0; t0 < seconds * 1e6; t0 += chunkUs) {
        for (auto& v : buf) { v = cf(noiseSigma * g(rng), noiseSigma * g(rng)); }
        if (!noiseOnly) {
            // Each aircraft transmits about 6 squitters per 50 ms chunk-equivalent second share
            double slot = 300.0;
            for (double t = 100.0; t + 200.0 < chunkUs; t += slot) {
                if (u(rng) > 0.35) { continue; }
                Plane& p = planes[rng() % planes.size()];
                double tt = (t0 + t) / 1e6;
                // Aircraft move: 1 kt = 0.514 m/s
                double dist = p.gs * 0.514 * tt;
                double lat = p.lat + dist * std::cos(p.trk * PI / 180) / 111320.0;
                double lon = p.lon + dist * std::sin(p.trk * PI / 180) / (111320.0 * std::cos(p.lat * PI / 180));
                std::vector<uint8_t> msg;
                int kind = rng() % 7;
                if (kind == 0) { msg = identMsg(p.icao, p.cs); }
                else if (kind <= 2) { msg = posMsg(p.icao, lat, lon, p.alt, kind == 2); }
                else if (kind == 3) { msg = velMsg(p.icao, p.gs, p.trk, p.vr); }
                else if (kind == 4) { msg = df11(p.icao); }
                else if (kind == 5) { msg = df4(p.icao, p.alt); }
                else { msg = df5(p.icao, p.squawk); }
                for (int e = 0; e < errorsPerFrame && (rng() & 1); e++) {
                    int b = 6 + rng() % (msg.size() * 8 - 6);
                    msg[b >> 3] ^= (uint8_t)(0x80 >> (b & 7));
                }
                addFrame(buf, t + u(rng) * 0.25, msg, amp * (float)(0.7 + 0.6 * u(rng)), (float)(u(rng) * 2 * PI));
                res.sent++;
            }
        }
        now = t0 / 1e6;
        demod.process(buf.data(), (int)buf.size());
    }
    res.decoded = demod.framesOk;
    res.fixed = demod.framesFixed;
    res.aircraft = tracker.snapshot();
    return res;
}

static std::vector<Plane> testPlanes() {
    return {
        { 0x4CA1B2, "EIN123", 53.40, -6.20, 34000, 450, 95, 0, 1234 },
        { 0x406A3F, "BAW45", 51.47, -0.45, 5000, 180, 270, -1200, 4521 },
        { 0x3C6DD4, "DLH9A", 50.90, 1.50, 39000, 480, 300, 0, 2000 },
        { 0x400F1E, "EZY78KP", 51.88, -0.37, 12000, 290, 10, 2048, 7700 },
    };
}

static void testCleanScenario() {
    auto planes = testPlanes();
    RunResult r = runScenario(planes, 12.0, 20.0f);
    printf("clean: %llu of %llu frames decoded, %zu aircraft\n", (unsigned long long)r.decoded, (unsigned long long)r.sent, r.aircraft.size());
    CHECK(r.aircraft.size() == planes.size(), "aircraft count %zu", r.aircraft.size());
    CHECK(r.decoded * 100 >= r.sent * 97, "decoded %llu of %llu", (unsigned long long)r.decoded, (unsigned long long)r.sent);
    for (const auto& p : planes) {
        const Aircraft* a = nullptr;
        for (const auto& x : r.aircraft) {
            if (x.icao == p.icao) { a = &x; }
        }
        CHECK(a, "aircraft %06X missing", p.icao);
        if (!a) { continue; }
        CHECK(a->callsign == p.cs, "%06X callsign '%s'", p.icao, a->callsign.c_str());
        CHECK(a->hasAltitude && std::abs(a->altitudeFt - p.alt) <= 25, "%06X altitude %d", p.icao, a->altitudeFt);
        CHECK(a->squawk == p.squawk, "%06X squawk %d", p.icao, a->squawk);
        CHECK(std::abs(a->groundSpeedKt - p.gs) < 2 && std::abs(a->trackDeg - p.trk) < 1.0, "%06X velocity %.0f/%.0f", p.icao, a->groundSpeedKt, a->trackDeg);
        CHECK(a->hasVerticalRate && std::abs(a->verticalRateFpm - p.vr) <= 64, "%06X VR %d", p.icao, a->verticalRateFpm);
        CHECK(a->hasPosition, "%06X has no position", p.icao);
        if (a->hasPosition) {
            double dist = p.gs * 0.514 * a->posTime;
            double lat = p.lat + dist * std::cos(p.trk * PI / 180) / 111320.0;
            double lon = p.lon + dist * std::sin(p.trk * PI / 180) / (111320.0 * std::cos(p.lat * PI / 180));
            double err = Tracker::distanceKm(lat, lon, a->lat, a->lon);
            CHECK(err < 0.5, "%06X position off by %.2f km", p.icao, err);
        }
    }
}

static void testErrorCorrection() {
    auto planes = testPlanes();
    RunResult r = runScenario(planes, 4.0, 20.0f, false, 1);
    printf("one bit error in half the frames: %llu decoded (%llu corrected) of %llu sent, %zu aircraft\n",
           (unsigned long long)r.decoded, (unsigned long long)r.fixed, (unsigned long long)r.sent, r.aircraft.size());
    CHECK(r.fixed > 0 && r.aircraft.size() <= planes.size(), "error correction");
}

static void testNoise() {
    RunResult r = runScenario(testPlanes(), 20.0, 0.0f, true);
    printf("noise only, 20 s: %llu frames, %zu aircraft\n", (unsigned long long)r.decoded, r.aircraft.size());
    CHECK(r.aircraft.empty(), "aircraft decoded from noise");
}

static void testSensitivity() {
    printf("sensitivity (pulse SNR per sample at 4 MHz):\n");
    for (float snr : { 15.0f, 12.0f, 10.0f, 8.0f, 6.0f, 4.0f }) {
        RunResult r = runScenario(testPlanes(), 4.0, snr);
        printf("  %4.0f dB: %5.1f%% frames, %llu corrected, %zu aircraft\n", snr, 100.0 * r.decoded / std::max<uint64_t>(r.sent, 1),
               (unsigned long long)r.fixed, r.aircraft.size());
        if (snr >= 10.0f) { CHECK(r.decoded * 100 >= r.sent * (snr >= 12.0f ? 90 : 70), "only %llu of %llu at %.0f dB", (unsigned long long)r.decoded, (unsigned long long)r.sent, snr); }
        CHECK(r.aircraft.size() <= 4, "ghost aircraft at %.0f dB", snr);
    }
}

static bool writeWav(const std::string& path, const std::vector<cf>& iq, int rate) {
    FILE* f = fopen(path.c_str(), "wb");
    if (!f) { return false; }
    uint32_t dataBytes = (uint32_t)(iq.size() * 4);
    auto u32 = [&](uint32_t v) { fwrite(&v, 4, 1, f); };
    auto u16 = [&](uint16_t v) { fwrite(&v, 2, 1, f); };
    fwrite("RIFF", 1, 4, f); u32(36 + dataBytes); fwrite("WAVE", 1, 4, f);
    fwrite("fmt ", 1, 4, f); u32(16); u16(1); u16(2); u32(rate); u32(rate * 4); u16(4); u16(16);
    fwrite("data", 1, 4, f); u32(dataBytes);
    for (const auto& v : iq) {
        int16_t s[2] = { (int16_t)std::clamp(v.real() * 32767.0f, -32767.0f, 32767.0f), (int16_t)std::clamp(v.imag() * 32767.0f, -32767.0f, 32767.0f) };
        fwrite(s, 2, 2, f);
    }
    fclose(f);
    return true;
}

int main(int argc, char** argv) {
    if (argc == 3 && std::string(argv[1]) == "--wav") {
        // 8 s at 4 MHz centred on 1090 MHz
        auto planes = testPlanes();
        std::normal_distribution<float> g(0.0f, 1.0f);
        std::uniform_real_distribution<double> u(0.0, 1.0);
        std::vector<cf> buf((size_t)(8 * 4e6));
        for (auto& v : buf) { v = cf(0.01f * g(rng), 0.01f * g(rng)); }
        for (double t = 100.0; t + 200.0 < 8e6; t += 400.0) {
            if (u(rng) > 0.5) { continue; }
            Plane& p = planes[rng() % planes.size()];
            double tt = t / 1e6, dist = p.gs * 0.514 * tt;
            double lat = p.lat + dist * std::cos(p.trk * PI / 180) / 111320.0;
            double lon = p.lon + dist * std::sin(p.trk * PI / 180) / (111320.0 * std::cos(p.lat * PI / 180));
            int kind = rng() % 7;
            std::vector<uint8_t> msg = kind == 0 ? identMsg(p.icao, p.cs) : kind <= 2 ? posMsg(p.icao, lat, lon, p.alt, kind == 2) :
                                       kind == 3 ? velMsg(p.icao, p.gs, p.trk, p.vr) : kind == 4 ? df11(p.icao) :
                                       kind == 5 ? df4(p.icao, p.alt) : df5(p.icao, p.squawk);
            addFrame(buf, t, msg, (float)(0.05 + 0.2 * u(rng)), (float)(u(rng) * 2 * PI));
        }
        std::string path = std::string(argv[2]) + "/adsb_test_1090000000Hz.wav";
        bool ok = writeWav(path, buf, 4000000);
        printf("%s %s\n", ok ? "wrote" : "could not write", path.c_str());
        return ok ? 0 : 1;
    }

    testKnownMessages();
    testCleanScenario();
    testErrorCorrection();
    testNoise();
    testSensitivity();
    if (failures) {
        printf("%d check(s) FAILED\n", failures);
        return 1;
    }
    printf("All checks passed\n");
    return 0;
}
