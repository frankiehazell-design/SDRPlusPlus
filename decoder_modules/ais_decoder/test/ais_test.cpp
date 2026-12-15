// Tests for the AIS decoder: published sentences, then synthetic GMSK bursts on both channels.
#include "ais/ais.h"
#include "ais/demod.h"
#include "ais/vessels.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstring>
#include <random>
#include <string>
#include <vector>

using namespace ais;
using cf = std::complex<float>;

static int failures = 0;
#define CHECK(cond, ...)                                \
    do {                                                \
        if (!(cond)) {                                  \
            failures++;                                 \
            printf("FAIL %s:%d: ", __FILE__, __LINE__); \
            printf(__VA_ARGS__);                        \
            printf("\n");                               \
        }                                               \
    } while (0)

static std::mt19937 rng(9600);
static const double PI = 3.14159265358979323846;

static void testKnownSentences() {
    int bits;
    auto p = dearmour("15RTgt0PAso;90TKcjM8h6g208CQ", 0, bits);
    Message m = decode(p, bits);
    CHECK(m.type == 1 && m.mmsi == 371798000, "type %d mmsi %u", m.type, m.mmsi);
    CHECK(std::abs(m.sogKt - 12.3) < 0.01 && std::abs(m.cogDeg - 224.0) < 0.01 && m.headingDeg == 215,
          "sog %.1f cog %.1f hdg %d", m.sogKt, m.cogDeg, m.headingDeg);
    CHECK(m.hasPosition && std::abs(m.lat - 48.38163) < 1e-4 && std::abs(m.lon + 123.39538) < 1e-4, "pos %.5f %.5f", m.lat, m.lon);

    auto p5 = dearmour("55?MbV02;H;s<HtKR20EHE:0@T4@Dn2222222216L961O5Gf0NSQEp6ClRp888888888880", 2, bits);
    Message m5 = decode(p5, bits);
    CHECK(m5.type == 5 && m5.mmsi == 351759000, "type %d mmsi %u", m5.type, m5.mmsi);
    CHECK(m5.callsign == "3FOF8" && m5.name == "EVER DIADEM" && m5.destination == "NEW YORK",
          "'%s' '%s' '%s'", m5.callsign.c_str(), m5.name.c_str(), m5.destination.c_str());
    CHECK(m5.shipType == 70 && std::abs(m5.draughtM - 12.2) < 0.01, "type %d draught %.1f", m5.shipType, m5.draughtM);
    CHECK(std::string(countryForMmsi(m5.mmsi)) == "Panama" && std::string(countryForMmsi(232001000)) == "United Kingdom", "MID");

    // NMEA round trip, including a two-sentence message
    auto lines = toNmea(p5, 424, 'A', 3);
    CHECK(lines.size() == 2, "type 5 should need two sentences, got %zu", lines.size());
    std::string joined;
    int fill = 0;
    for (const auto& l : lines) {
        size_t c[6];
        size_t pos = 0;
        for (int i = 0; i < 6; i++) { pos = c[i] = l.find(',', pos) + 1; }
        joined += l.substr(c[4], c[5] - c[4] - 1);
        fill = l[c[5]] - '0';
        uint8_t cs = 0;
        for (size_t i = 1; i < l.find('*'); i++) { cs ^= (uint8_t)l[i]; }
        char hexs[3];
        snprintf(hexs, sizeof(hexs), "%02X", cs);
        CHECK(l.substr(l.find('*') + 1) == hexs, "checksum %s", l.c_str());
    }
    int b2;
    auto back = dearmour(joined, fill, b2);
    Message m6 = decode(back, b2);
    CHECK(b2 == 424 && m6.name == "EVER DIADEM", "round trip %d '%s'", b2, m6.name.c_str());
    printf("known sentences: done\n");
}

// ---- Synthetic transmitter ----

static void setBits(std::vector<uint8_t>& p, int start, int len, uint32_t v) {
    for (int i = start + len - 1; i >= start; i--, v >>= 1) {
        if (v & 1) { p[i >> 3] |= (uint8_t)(0x80 >> (i & 7)); }
        else { p[i >> 3] &= (uint8_t)~(0x80 >> (i & 7)); }
    }
}

static void setText(std::vector<uint8_t>& p, int start, int len, const std::string& s) {
    for (int i = 0; i * 6 < len; i++) {
        char c = i < (int)s.size() ? s[i] : '@';
        setBits(p, start + i * 6, 6, (uint32_t)(c >= 64 ? c - 64 : c));
    }
}

struct Ship {
    uint32_t mmsi;
    std::string name, callsign, dest;
    int shipType;
    double lat, lon, sog, cog;
    int heading;
    bool classB;
    float freqOffset;
};

static std::vector<uint8_t> type1(const Ship& s) {
    std::vector<uint8_t> p(21, 0);
    setBits(p, 0, 6, 1);
    setBits(p, 8, 30, s.mmsi);
    setBits(p, 38, 4, 0);
    setBits(p, 42, 8, (uint32_t)-128 & 0xFF);
    setBits(p, 50, 10, (uint32_t)std::lround(s.sog * 10));
    setBits(p, 60, 1, 1);
    setBits(p, 61, 28, (uint32_t)std::lround(s.lon * 600000) & 0xFFFFFFF);
    setBits(p, 89, 27, (uint32_t)std::lround(s.lat * 600000) & 0x7FFFFFF);
    setBits(p, 116, 12, (uint32_t)std::lround(s.cog * 10));
    setBits(p, 128, 9, (uint32_t)s.heading);
    setBits(p, 137, 6, 30);
    return p;
}

static std::vector<uint8_t> type18(const Ship& s) {
    std::vector<uint8_t> p(21, 0);
    setBits(p, 0, 6, 18);
    setBits(p, 8, 30, s.mmsi);
    setBits(p, 46, 10, (uint32_t)std::lround(s.sog * 10));
    setBits(p, 57, 28, (uint32_t)std::lround(s.lon * 600000) & 0xFFFFFFF);
    setBits(p, 85, 27, (uint32_t)std::lround(s.lat * 600000) & 0x7FFFFFF);
    setBits(p, 112, 12, (uint32_t)std::lround(s.cog * 10));
    setBits(p, 124, 9, (uint32_t)s.heading);
    return p;
}

static std::vector<uint8_t> type5(const Ship& s) {
    std::vector<uint8_t> p(53, 0);
    setBits(p, 0, 6, 5);
    setBits(p, 8, 30, s.mmsi);
    setText(p, 70, 42, s.callsign);
    setText(p, 112, 120, s.name);
    setBits(p, 232, 8, (uint32_t)s.shipType);
    setBits(p, 240, 9, 150);
    setBits(p, 249, 9, 50);
    setBits(p, 258, 6, 15);
    setBits(p, 264, 6, 15);
    setBits(p, 294, 8, 95);
    setText(p, 302, 120, s.dest);
    return p;
}

static std::vector<uint8_t> type24(const Ship& s, int part) {
    std::vector<uint8_t> p(21, 0);
    setBits(p, 0, 6, 24);
    setBits(p, 8, 30, s.mmsi);
    setBits(p, 38, 2, (uint32_t)part);
    if (part == 0) { setText(p, 40, 120, s.name); }
    else {
        setBits(p, 40, 8, (uint32_t)s.shipType);
        setText(p, 90, 42, s.callsign);
        setBits(p, 132, 9, 8);
        setBits(p, 141, 9, 4);
    }
    return p;
}

// HDLC frame -> NRZI levels -> GMSK at 96 kHz (10 samples per bit)
static std::vector<cf> modulate(const std::vector<uint8_t>& payload, double freqHz, float amp) {
    std::vector<uint8_t> bytes = payload;
    uint16_t fcs = (uint16_t)~crc16(bytes.data(), (int)bytes.size());
    bytes.push_back((uint8_t)(fcs & 0xFF));
    bytes.push_back((uint8_t)(fcs >> 8));

    std::vector<int> bits;
    for (int i = 0; i < 24; i++) { bits.push_back(i & 1); }   // training sequence
    auto flag = [&] { for (int b : { 0, 1, 1, 1, 1, 1, 1, 0 }) { bits.push_back(b); } };
    flag();
    int ones = 0;
    for (uint8_t by : bytes) {
        for (int j = 0; j < 8; j++) {
            int b = (by >> j) & 1;
            bits.push_back(b);
            ones = b ? ones + 1 : 0;
            if (ones == 5) {
                bits.push_back(0);
                ones = 0;
            }
        }
    }
    flag();
    for (int i = 0; i < 4; i++) { bits.push_back(1); }   // ramp down

    // NRZI to +-1
    std::vector<float> lv;
    int level = 1;
    for (int b : bits) {
        if (!b) { level = -level; }
        lv.push_back((float)level);
    }

    const int OS = 10;
    double sigma = std::sqrt(std::log(2.0)) / (2 * PI * 0.4) * OS;
    std::vector<double> g;
    double gs = 0;
    for (int i = -3 * OS; i <= 3 * OS; i++) {
        g.push_back(std::exp(-i * i / (2 * sigma * sigma)));
        gs += g.back();
    }
    for (auto& x : g) { x /= gs; }

    int n = (int)lv.size() * OS;
    std::vector<double> nrz(n + g.size(), 0.0);
    for (int i = 0; i < n; i++) { nrz[i + g.size() / 2] = lv[i / OS]; }
    std::vector<cf> out(n);
    double ph = std::uniform_real_distribution<double>(0, 2 * PI)(rng), carrier = 0;
    for (int i = 0; i < n; i++) {
        double f = 0;
        for (size_t k = 0; k < g.size(); k++) { f += g[k] * nrz[i + k]; }
        ph += (PI / 2) * f / OS;
        carrier += 2 * PI * freqHz / SAMPLE_RATE;
        double a = std::fmod(ph + carrier, 2 * PI);
        float ramp = std::min(1.0f, std::min((float)i / 40.0f, (float)(n - i) / 40.0f));
        out[i] = std::polar(amp * ramp, (float)a);
    }
    return out;
}

struct Result {
    int sent = 0, received = 0;
    std::vector<Vessel> vessels;
    std::vector<Frame> frames;
};

static std::vector<Ship> testShips() {
    return {
        { 235012345, "CELTIC EXPLORER", "MCXA5", "SOUTHAMPTON", 70, 50.8800, -1.3500, 12.4, 135.5, 136, false, 300.0f },
        { 244660123, "NORDIC STAR", "PBNS", "ROTTERDAM", 80, 50.8000, -1.1000, 9.1, 250.0, 251, false, -800.0f },
        { 232009876, "SEA SPRITE", "2ABC3", "", 37, 50.7600, -1.3000, 5.6, 45.0, 44, true, 1200.0f },
        { 538007777, "OCEAN HARMONY", "V7OH2", "LE HAVRE", 60, 50.6500, -1.0500, 18.0, 180.0, 181, false, -150.0f },
    };
}

static Result run(float snrDb, int bursts, bool noiseOnly = false, float extraOffset = 0) {
    Demodulator d;
    VesselTracker tracker;
    Result r;
    double now = 0;
    d.onFrame = [&](Frame& f) {
        r.frames.push_back(f);
        tracker.handle(decode(f.payload, f.bits), &f, now);
    };
    auto ships = testShips();
    std::normal_distribution<float> g(0, 1);
    // Noise power is set so the SNR is measured in a 25 kHz channel
    const float noiseSigma = 0.01f;
    float noisePower25k = 2 * noiseSigma * noiseSigma * (25000.0f / 96000.0f);
    float amp = std::sqrt(noisePower25k * std::pow(10.0f, snrDb / 10.0f));

    const int slot = 2560;   // 26.67 ms at 96 kHz
    for (int i = 0; i < bursts; i++) {
        std::vector<cf> buf(slot * 3);
        for (auto& v : buf) { v = cf(noiseSigma * g(rng), noiseSigma * g(rng)); }
        if (!noiseOnly) {
            const Ship& s = ships[i % ships.size()];
            int k = (i / (int)ships.size()) % 4;
            std::vector<uint8_t> p = k == 3 ? (s.classB ? type24(s, (i / 16) % 2) : type5(s)) : (s.classB ? type18(s) : type1(s));
            bool chanB = (i / 2) % 2;
            double f = (chanB ? CHANNEL_OFFSET : -CHANNEL_OFFSET) + s.freqOffset + extraOffset;
            auto tx = modulate(p, f, amp);
            int start = 200 + (int)(rng() % 300);
            for (size_t j = 0; j < tx.size() && start + j < buf.size(); j++) { buf[start + j] += tx[j]; }
            r.sent++;
        }
        now = i * 0.05;
        d.process(buf.data(), (int)buf.size());
    }
    r.received = (int)r.frames.size();
    r.vessels = tracker.snapshot();
    return r;
}

static void testClean() {
    Result r = run(25.0f, 160);
    printf("clean: %d of %d bursts decoded, %zu vessels\n", r.received, r.sent, r.vessels.size());
    CHECK(r.received == r.sent, "decoded %d of %d", r.received, r.sent);
    int a = 0, b = 0;
    for (auto& f : r.frames) { (f.channel == 'A' ? a : b)++; }
    CHECK(a > 0 && b > 0, "channels A %d B %d", a, b);
    auto ships = testShips();
    CHECK(r.vessels.size() == ships.size(), "vessel count %zu", r.vessels.size());
    for (const auto& s : ships) {
        const Vessel* v = nullptr;
        for (const auto& x : r.vessels) {
            if (x.mmsi == s.mmsi) { v = &x; }
        }
        CHECK(v, "%u missing", s.mmsi);
        if (!v) { continue; }
        CHECK(v->name == s.name && v->callsign == s.callsign, "%u '%s' '%s'", s.mmsi, v->name.c_str(), v->callsign.c_str());
        if (!s.classB) { CHECK(v->destination == s.dest, "%u dest '%s'", s.mmsi, v->destination.c_str()); }
        CHECK(v->shipType == s.shipType, "%u type %d", s.mmsi, v->shipType);
        CHECK(v->hasPosition && std::abs(v->lat - s.lat) < 1e-5 && std::abs(v->lon - s.lon) < 1e-5, "%u pos %.5f %.5f", s.mmsi, v->lat, v->lon);
        CHECK(std::abs(v->sogKt - s.sog) < 0.06 && std::abs(v->cogDeg - s.cog) < 0.06 && v->headingDeg == s.heading,
              "%u sog %.1f cog %.1f hdg %d", s.mmsi, v->sogKt, v->cogDeg, v->headingDeg);
        CHECK(std::string(stationKind(v->mmsi, v->lastType)) == (s.classB ? "Class B" : "Class A"), "%u kind %s", s.mmsi, stationKind(v->mmsi, v->lastType));
    }
}

static void testOffset() {
    for (float off : { -3000.0f, 3000.0f }) {
        Result r = run(20.0f, 80, false, off);
        printf("receiver offset %+.0f Hz: %d of %d decoded\n", off, r.received, r.sent);
        CHECK(r.received * 100 >= r.sent * 90, "offset %.0f: %d of %d", off, r.received, r.sent);
    }
}

static void testNoise() {
    Result r = run(0, 2000, true);
    printf("noise only, 100 s: %d frames\n", r.received);
    CHECK(r.received == 0, "frames from noise");
}

static void testSensitivity() {
    printf("sensitivity (SNR in 25 kHz):\n");
    for (float snr : { 15.0f, 12.0f, 10.0f, 8.0f, 6.0f }) {
        Result r = run(snr, 200);
        printf("  %4.0f dB: %5.1f%% of bursts\n", snr, 100.0 * r.received / r.sent);
        if (snr >= 12.0f) { CHECK(r.received * 100 >= r.sent * (snr >= 15.0f ? 95 : 75), "%d of %d at %.0f dB", r.received, r.sent, snr); }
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
        // 20 s at 960 kHz centred on 162.000 MHz: upsample each 96 kHz burst by placing it at the right offset directly
        const int FS = 960000;
        auto ships = testShips();
        std::normal_distribution<float> g(0, 1);
        std::vector<cf> buf((size_t)FS * 20);
        for (auto& v : buf) { v = cf(0.01f * g(rng), 0.01f * g(rng)); }
        int n = 0;
        for (double t = 0.1; t < 19.8; t += 0.12, n++) {
            const Ship& s = ships[n % ships.size()];
            int k = (n / (int)ships.size()) % 4;
            std::vector<uint8_t> p = k == 3 ? (s.classB ? type24(s, (n / 16) % 2) : type5(s)) : (s.classB ? type18(s) : type1(s));
            double f = ((n / 2) % 2 ? CHANNEL_OFFSET : -CHANNEL_OFFSET) + s.freqOffset;
            // Modulate at 96 kHz around 0 Hz, then interpolate by 10 and shift to the channel
            auto bb = modulate(p, 0.0, 0.08f + 0.04f * (n % 3));
            size_t start = (size_t)(t * FS);
            double ph = 0;
            for (size_t i = 0; i + 1 < bb.size() * 10 && start + i < buf.size(); i++) {
                size_t j = i / 10;
                float fr = (i % 10) / 10.0f;
                cf v = bb[j] * (1 - fr) + (j + 1 < bb.size() ? bb[j + 1] : bb[j]) * fr;
                ph = std::fmod(ph + 2 * PI * f / FS, 2 * PI);
                buf[start + i] += v * std::polar(1.0f, (float)ph);
            }
        }
        std::string path = std::string(argv[2]) + "/ais_test_162000000Hz.wav";
        bool ok = writeWav(path, buf, FS);
        printf("%s %s\n", ok ? "wrote" : "could not write", path.c_str());
        return ok ? 0 : 1;
    }

    testKnownSentences();
    testClean();
    testOffset();
    testNoise();
    testSensitivity();
    if (failures) {
        printf("%d check(s) FAILED\n", failures);
        return 1;
    }
    printf("All checks passed\n");
    return 0;
}
