// Tests for the 433/868 MHz OOK sensor decoder: synthetic transmissions of each supported format.
#include "ism/devices.h"
#include "ism/pulse.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <string>

using namespace ism;
typedef std::complex<float> cf;

static int failures = 0;
#define CHECK(c, ...)                                   \
    do {                                                \
        if (!(c)) {                                     \
            printf("FAIL %s:%d: ", __FILE__, __LINE__); \
            printf(__VA_ARGS__);                        \
            printf("\n");                               \
            failures++;                                 \
        }                                               \
    } while (0)

static std::mt19937 rng(77);

// On/off keying: a list of (on us, off us); 8 us rise and fall like a real transmitter
struct Ook {
    double rate, offsetHz, amp, phase = 0;
    Ook(double rate, double offsetHz, double amp) : rate(rate), offsetHz(offsetHz), amp(amp) {}
    void run(const std::vector<Pulse>& seq, std::vector<cf>& out, size_t at) {
        size_t n = at;
        double ramp = 8e-6 * rate;
        for (const auto& p : seq) {
            int on = (int)std::lround(p.pulseUs * 1e-6 * rate), off = (int)std::lround(p.gapUs * 1e-6 * rate);
            for (int i = 0; i < on; i++, n++) {
                double env = std::min({ 1.0, (i + 1) / ramp, (on - i) / ramp });
                phase += 2 * 3.14159265358979 * offsetHz / rate;
                if (n >= out.size()) { out.resize(n + 1, cf(0, 0)); }
                out[n] += cf((float)(amp * env * std::cos(phase)), (float)(amp * env * std::sin(phase)));
            }
            n += off;
            phase += 2 * 3.14159265358979 * offsetHz / rate * off;
        }
        if (n > out.size()) { out.resize(n, cf(0, 0)); }
    }
};

static void addNoise(std::vector<cf>& s, double sigma) {
    std::normal_distribution<float> g(0.0f, 1.0f);
    for (auto& v : s) { v += cf(g(rng) * (float)sigma, g(rng) * (float)sigma); }
}

static std::vector<uint8_t> bitsOf(uint64_t v, int n) {
    std::vector<uint8_t> b;
    for (int i = n - 1; i >= 0; i--) { b.push_back((uint8_t)((v >> i) & 1)); }
    return b;
}

// Nexus: 12 repeats; each bit is a 500 us pulse then a 1000 (0) or 2000 (1) us gap; 4000 us sync after each row
static std::vector<Pulse> nexusTx(int id, int ch, double t, int hum, bool batt) {
    int traw = (int)std::lround(t * 10) & 0xFFF;
    uint64_t v = ((uint64_t)id << 28) | ((uint64_t)batt << 27) | ((uint64_t)(ch - 1) << 24) | ((uint64_t)traw << 12) | (0xFull << 8) | (uint64_t)hum;
    auto bits = bitsOf(v, 36);
    std::vector<Pulse> s;
    for (int r = 0; r < 12; r++) {
        for (auto b : bits) { s.push_back({ 500, b ? 2000 : 1000 }); }
        s.push_back({ 500, 4000 });
    }
    s.back().gapUs = 20000;
    return s;
}

static std::vector<Pulse> prologueTx(int id, int ch, double t, int hum) {
    int traw = (int)std::lround(t * 10) & 0xFFF;
    uint64_t v = (9ull << 32) | ((uint64_t)id << 24) | (1ull << 23) | ((uint64_t)(ch - 1) << 20) | ((uint64_t)traw << 8) | (uint64_t)hum;
    auto bits = bitsOf(v, 36);
    std::vector<Pulse> s;
    for (int r = 0; r < 7; r++) {
        for (auto b : bits) { s.push_back({ 500, b ? 4000 : 2000 }); }
        s.push_back({ 500, 9000 });
    }
    s.back().gapUs = 20000;
    return s;
}

// EV1527: sync = T high, 31T low; 0 = T high 3T low; 1 = 3T high T low
static std::vector<Pulse> ev1527Tx(uint32_t code, int T) {
    std::vector<Pulse> s;
    for (int r = 0; r < 8; r++) {
        s.push_back({ T, 31 * T });
        for (auto b : bitsOf(code, 24)) { s.push_back(b ? Pulse { 3 * T, T } : Pulse { T, 3 * T }); }
    }
    s.push_back({ T, 20000 });
    return s;
}

// Manchester (1 = high then low), T = half-bit; three repeats separated by 3 ms
static std::vector<Pulse> manchesterTx(const std::vector<uint8_t>& bits, int T) {
    std::vector<Pulse> s;
    for (int r = 0; r < 3; r++) {
        std::vector<uint8_t> h;
        for (auto b : bits) {
            h.push_back(b);
            h.push_back(!b);
        }
        // Run-length encode the half-bits into pulses and gaps
        size_t i = 0;
        while (i < h.size() && h[i] == 0) { i++; }   // leading low is silence
        while (i < h.size()) {
            int on = 0, off = 0;
            while (i < h.size() && h[i] == 1) { on++; i++; }
            while (i < h.size() && h[i] == 0) { off++; i++; }
            s.push_back({ on * T, off * T });
        }
        s.back().gapUs = 3000;
    }
    s.back().gapUs = 20000;
    return s;
}

struct Result {
    std::vector<Packet> packets;
    std::vector<Analysis> analyses;
    std::vector<Reading> readings;
};

static Result decode(const std::vector<cf>& iq) {
    Result r;
    OokDetector det;
    det.onPacket = [&](const Packet& p) {
        r.packets.push_back(p);
        auto a = analyse(p);
        r.analyses.push_back(a);
        for (const auto& x : decodeDevices(a)) { r.readings.push_back(x); }
    };
    for (size_t i = 0; i < iq.size(); i += 2500) { det.process(&iq[i], (int)std::min<size_t>(2500, iq.size() - i)); }
    std::vector<cf> tail(25000, cf(0, 0));
    det.process(tail.data(), (int)tail.size());
    return r;
}

static std::vector<cf> signal(const std::vector<Pulse>& tx, double snrDb, double offsetHz = 30000) {
    double sigma = 0.01;
    // SNR: pulse power over the noise power in the 250 kHz bandwidth
    double amp = std::sqrt(2 * sigma * sigma * std::pow(10.0, snrDb / 10.0));
    std::vector<cf> iq(50000, cf(0, 0));
    Ook o(SAMPLE_RATE, offsetHz, amp);
    o.run(tx, iq, iq.size());
    iq.resize(iq.size() + 50000, cf(0, 0));
    addNoise(iq, sigma);
    return iq;
}

static void testDevices() {
    {
        auto r = decode(signal(nexusTx(171, 2, -7.3, 64, true), 20));
        CHECK(r.packets.size() == 1, "nexus packets %zu", r.packets.size());
        CHECK(!r.analyses.empty() && r.analyses[0].coding == Coding::PPM, "nexus coding");
        bool ok = !r.readings.empty() && r.readings[0].model == "Nexus-TH" && r.readings[0].id == "171" && r.readings[0].channel == 2 &&
                  std::abs(r.readings[0].tempC + 7.3) < 0.01 && r.readings[0].humidity == 64 && r.readings[0].batteryOk;
        CHECK(ok, "nexus reading");
        if (!r.readings.empty()) { printf("  %s id %s ch %d %.1f C %d%%\n", r.readings[0].model.c_str(), r.readings[0].id.c_str(), r.readings[0].channel, r.readings[0].tempC, r.readings[0].humidity); }
        if (!r.packets.empty()) { printf("  SNR estimate %.1f dB, offset %.0f Hz\n", r.packets[0].snrDb, r.packets[0].freqOffsetHz); }
        CHECK(!r.packets.empty() && std::abs(r.packets[0].freqOffsetHz - 30000) < 1500, "frequency offset");
    }
    {
        auto r = decode(signal(prologueTx(77, 3, 21.4, 48), 20, -45000));
        bool ok = !r.readings.empty() && r.readings[0].model == "Prologue" && r.readings[0].id == "77" && r.readings[0].channel == 3 &&
                  std::abs(r.readings[0].tempC - 21.4) < 0.01 && r.readings[0].humidity == 48;
        CHECK(ok, "prologue reading");
    }
    {
        auto r = decode(signal(ev1527Tx(0xA5C3B2, 320), 20));
        bool ok = !r.readings.empty() && r.readings[0].model == "EV1527 / PT2262" && r.readings[0].id == "A5C3B";
        CHECK(ok, "ev1527 reading %s", r.readings.empty() ? "-" : r.readings[0].id.c_str());
        if (!r.readings.empty()) { printf("  %s %s %s\n", r.readings[0].model.c_str(), r.readings[0].id.c_str(), r.readings[0].extra.c_str()); }
    }
    {
        auto r = decode(signal(ev1527Tx(0xA5C3B2, 480), 20));
        auto b = r.packets.empty() ? RemoteBurst{} : remoteBurst(r.packets.front());
        CHECK(b.symbols == 24 && b.repeats >= 6 && !r.readings.empty(), "slow remote repeats %d", b.repeats);
        Packet p;
        for (int i = 0; i < 2; ++i) {
            for (int j = 0; j < 12; ++j) { p.pulses.push_back(j%2 ? Pulse{300,600} : Pulse{600,300}); }
            p.pulses.push_back({300,9000});
            CHECK(remoteBurst(p).repeats == (i ? 2 : 0), "12-symbol remote, pass %d", i);
        }
        p.pulses[1] = {600,300};
        CHECK(!remoteBurst(p).repeats, "different frames");
        p.pulses[1] = {300,300};
        CHECK(!remoteBurst(p).repeats, "bad timing");
    }
    {
        auto bits = bitsOf(0xD3A55A0F12345678ull, 64);
        auto r = decode(signal(manchesterTx(bits, 250), 20));
        CHECK(!r.analyses.empty() && r.analyses[0].coding == Coding::Manchester, "manchester coding %s", r.analyses.empty() ? "-" : codingName(r.analyses[0].coding));
        int match = 0;
        for (const auto& a : r.analyses) {
            for (const auto& row : a.rows) {
                if (row.b == bits) { match++; }
            }
        }
        CHECK(match == 3, "manchester rows matching: %d of 3", match);
        if (!r.analyses.empty() && !r.analyses[0].rows.empty()) { printf("  Manchester row: {%zu} %s\n", r.analyses[0].rows[0].b.size(), r.analyses[0].rows[0].hex().c_str()); }
        CHECK(r.readings.empty(), "unknown device must not be named");
        // Starting with 0 and ending with 1 (hidden first half-bit and last half-bit inside the gap)
        auto bits2 = bitsOf(0x2DD4C0FFEE01ull, 48);
        auto r2 = decode(signal(manchesterTx(bits2, 250), 20));
        int m2 = 0;
        for (const auto& a : r2.analyses) {
            for (const auto& row : a.rows) { m2 += row.b == bits2; }
        }
        CHECK(m2 == 3, "manchester 0...1 rows matching: %d of 3", m2);
    }
}

static void testTwoInARow() {
    // Two sensors 30 ms apart are separate packets
    std::vector<cf> iq(50000, cf(0, 0));
    Ook a(SAMPLE_RATE, 20000, 0.2), b(SAMPLE_RATE, -60000, 0.05);
    a.run(nexusTx(5, 1, 12.0, 40, true), iq, iq.size());
    iq.resize(iq.size() + 7500, cf(0, 0));
    b.run(ev1527Tx(0x123456, 300), iq, iq.size());
    iq.resize(iq.size() + 50000, cf(0, 0));
    addNoise(iq, 0.005);
    auto r = decode(iq);
    CHECK(r.readings.size() == 2, "two devices: %zu readings", r.readings.size());
}

static void testNoise() {
    std::vector<cf> iq((size_t)(SAMPLE_RATE * 20), cf(0, 0));
    addNoise(iq, 0.01);
    auto r = decode(iq);
    CHECK(r.packets.empty(), "noise gave %zu packets", r.packets.size());
}

static void testSensitivity() {
    printf("  Sensitivity (Nexus-TH, 20 trials, SNR in 250 kHz):\n");
    int at12 = 0;
    for (double snr : { 15.0, 12.0, 9.0, 6.0 }) {
        int ok = 0, wrong = 0;
        for (int t = 0; t < 20; t++) {
            int id = (int)(rng() % 256), hum = (int)(rng() % 90) + 5;
            double temp = ((int)(rng() % 600) - 200) / 10.0;
            auto r = decode(signal(nexusTx(id, 1, temp, hum, true), snr, (double)((int)(rng() % 160000) - 80000)));
            bool got = false;
            for (const auto& x : r.readings) {
                if (x.id == std::to_string(id) && std::abs(x.tempC - temp) < 0.01 && x.humidity == hum) { got = true; }
                else { wrong++; }
            }
            ok += got;
        }
        printf("    %4.0f dB: %d/20 decoded, %d wrong\n", snr, ok, wrong);
        CHECK(wrong == 0, "wrong readings at %.0f dB", snr);
        if (snr == 12.0) { at12 = ok; }
    }
    CHECK(at12 >= 18, "12 dB: %d/20", at12);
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
    if (argc > 2 && std::string(argv[1]) == "--wav") {
        // 1 MHz recording centred on 433.92 MHz: four devices transmitting in turn, 12 s
        const double R = 1000000;
        std::vector<cf> iq((size_t)(R * 0.3), cf(0, 0));
        for (int k = 0; k < 3; k++) {
            Ook a(R, 25000, 0.25), b(R, -40000, 0.12), c(R, 60000, 0.3), d(R, -10000, 0.08);
            a.run(nexusTx(171, 1, 19.6 + k * 0.1, 52, true), iq, iq.size());
            iq.resize(iq.size() + (size_t)(R * 0.6), cf(0, 0));
            b.run(prologueTx(77, 2, -3.5 - k * 0.2, 71), iq, iq.size());
            iq.resize(iq.size() + (size_t)(R * 0.6), cf(0, 0));
            c.run(ev1527Tx(0x5A1C38, 300), iq, iq.size());
            iq.resize(iq.size() + (size_t)(R * 0.6), cf(0, 0));
            d.run(manchesterTx(bitsOf(0x2DD4C0FFEE01ull, 48), 250), iq, iq.size());
            iq.resize(iq.size() + (size_t)(R * 1.2), cf(0, 0));
        }
        addNoise(iq, 0.004);
        std::string path = std::string(argv[2]) + "/ism_test_433920000Hz.wav";
        bool ok = writeWav(path, iq, (int)R);
        printf("%s %s\n", ok ? "wrote" : "could not write", path.c_str());
        return ok ? 0 : 1;
    }
    printf("devices\n");
    testDevices();
    printf("two devices\n");
    testTwoInARow();
    printf("noise\n");
    testNoise();
    printf("sensitivity\n");
    testSensitivity();
    printf(failures ? "%d FAILED\n" : "all passed\n", failures);
    return failures ? 1 : 0;
}
