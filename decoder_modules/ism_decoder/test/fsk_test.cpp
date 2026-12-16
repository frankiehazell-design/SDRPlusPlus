// Tests for the FSK sensor decoder: synthetic transmissions of each supported format, plus a published
// Fine Offset WH31E message as a reference vector.
#include "ism/tpms.h"
#include "ism/fsk.h"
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

static std::mt19937 rng(91);
static const double PI = 3.14159265358979323846;

static void addNoise(std::vector<cf>& s, double sigma) {
    std::normal_distribution<float> g(0.0f, 1.0f);
    for (auto& v : s) { v += cf(g(rng) * (float)sigma, g(rng) * (float)sigma); }
}

// Preamble 0xAA x n, sync 2DD4, then the bytes
static std::vector<uint8_t> frameBits(const std::vector<uint8_t>& bytes, int preambleBytes) {
    std::vector<uint8_t> b;
    auto put = [&](uint8_t v) { for (int i = 7; i >= 0; i--) { b.push_back((v >> i) & 1); } };
    for (int i = 0; i < preambleBytes; i++) { put(0xAA); }
    put(0x2D);
    put(0xD4);
    for (uint8_t v : bytes) { put(v); }
    put(0x00);   // trailer
    return b;
}

// Continuous-phase 2-FSK with a 20 us power ramp at each end; clockPpm models a transmitter clock error
static void fsk(std::vector<cf>& out, size_t at, const std::vector<uint8_t>& bits, double bitUs, double rate, double offsetHz,
                double devHz, double amp, double clockPpm = 0) {
    double spb = bitUs * 1e-6 * rate * (1 + clockPpm * 1e-6);
    size_t total = (size_t)(bits.size() * spb);
    if (out.size() < at + total) { out.resize(at + total, cf(0, 0)); }
    double ph = 0, ramp = 20e-6 * rate;
    for (size_t i = 0; i < total; i++) {
        int b = bits[std::min(bits.size() - 1, (size_t)(i / spb))];
        ph += 2 * PI * (offsetHz + (b ? devHz : -devHz)) / rate;
        double env = std::min({ 1.0, (i + 1) / ramp, (total - i) / ramp });
        out[at + i] += cf((float)(amp * env * std::cos(ph)), (float)(amp * env * std::sin(ph)));
    }
}

static std::vector<uint8_t> wh31eMsg(uint8_t id, int ch, double tC, int hum, bool lowBatt) {
    int raw = (int)std::lround(tC * 10) + 400;
    std::vector<uint8_t> b(7);
    b[0] = 0x30;
    b[1] = id;
    b[2] = (uint8_t)((((ch - 1) & 7) << 4) | (lowBatt ? 4 : 0) | ((raw >> 8) & 3));
    b[3] = (uint8_t)(raw & 0xFF);
    b[4] = (uint8_t)hum;
    b[5] = crc8(b.data(), 5, 0x31, 0);
    b[6] = 0;
    for (int i = 0; i < 6; i++) { b[6] += b[i]; }
    return b;
}

static std::vector<uint8_t> tx29Msg(int id, double tC, int hum) {
    int t = (int)std::lround((tC + 40) * 10);
    std::vector<uint8_t> b(5);
    b[0] = (uint8_t)(0x90 | ((id >> 2) & 0xF));
    b[1] = (uint8_t)(((id & 3) << 6) | ((t / 100) & 0xF));
    b[2] = (uint8_t)((((t / 10) % 10) << 4) | (t % 10));
    b[3] = (uint8_t)(hum & 0x7F);
    b[4] = crc8(b.data(), 4, 0x31, 0);
    return b;
}

static uint8_t toBcd(int v) { return (uint8_t)(((v / 10) % 10) << 4 | (v % 10)); }

static std::vector<uint8_t> bresser5Msg(uint8_t id, double tC, int hum) {
    std::vector<uint8_t> m(26, 0);
    int t = (int)std::lround(std::fabs(tC) * 10);
    m[14] = id;
    m[15] = 0x0C;
    m[16] = 23;                // gust 2.3 m/s
    m[17] = (uint8_t)(4 << 4); // from 90 deg
    m[18] = 0x15;              // average 1.5 m/s
    m[20] = (uint8_t)(((t / 10) % 10) << 4 | (t % 10));
    m[21] = (uint8_t)((t / 100) & 0xF);
    m[22] = toBcd(hum);
    m[23] = 0x42;              // rain 4.2 mm
    m[25] = tC < 0 ? 1 : 0;
    for (int c = 0; c < 13; c++) { m[c] = (uint8_t)~m[c + 13]; }
    return m;
}

static std::vector<uint8_t> bresser6Msg(uint32_t id, int ch, double tC, int hum) {
    std::vector<uint8_t> m(18, 0);
    m[2] = (uint8_t)(id >> 24);
    m[3] = (uint8_t)(id >> 16);
    m[4] = (uint8_t)(id >> 8);
    m[5] = (uint8_t)id;
    m[6] = (uint8_t)((2 << 4) | (ch & 7));
    int raw = (int)std::lround(tC * 10);
    bool neg = raw < 0;
    if (neg) { raw += 1000; }
    m[12] = (uint8_t)(((raw / 100) % 10) << 4 | ((raw / 10) % 10));
    m[13] = (uint8_t)(((raw % 10) << 4) | (neg ? 0x08 : 0) | 0x02);
    m[14] = toBcd(hum);
    m[15] = 0xFF;
    m[16] = 0xFE;   // bit 0 clear: temperature/humidity message
    unsigned sum = 0;
    for (int i = 2; i < 17; i++) { sum += m[i]; }
    m[17] = (uint8_t)(0xFF - (sum & 0xFF));
    uint16_t d = lfsrDigest16(m.data() + 2, 15, 0x8810, 0x5412);
    m[0] = (uint8_t)(d >> 8);
    m[1] = (uint8_t)d;
    return m;
}

struct Result {
    std::vector<FskBurst> bursts;
    std::vector<Reading> readings;
    int ookReadings = 0;
};

static Result decode(const std::vector<cf>& iq) {
    Result r;
    FskDetector det;
    det.onBurst = [&](const FskBurst& b) {
        r.bursts.push_back(b);
        for (const auto& x : decodeFskDevices(b)) { r.readings.push_back(x); }
    };
    OokDetector ook;
    ook.onPacket = [&](const Packet& p) { r.ookReadings += (int)decodeDevices(analyse(p)).size(); };
    for (size_t i = 0; i < iq.size(); i += 2500) {
        int n = (int)std::min<size_t>(2500, iq.size() - i);
        det.process(&iq[i], n);
        ook.process(&iq[i], n);
    }
    std::vector<cf> tail(25000, cf(0, 0));
    det.process(tail.data(), (int)tail.size());
    ook.process(tail.data(), (int)tail.size());
    return r;
}

// One transmission in 250 kHz baseband; SNR is the signal power over the noise power in the full bandwidth
static std::vector<cf> signal(const std::vector<uint8_t>& bits, double bitUs, double devHz, double snrDb, double offsetHz = 20000,
                              double ppm = 0) {
    double sigma = 0.01, amp = std::sqrt(2 * sigma * sigma * std::pow(10.0, snrDb / 10.0));
    std::vector<cf> iq(50000, cf(0, 0));
    fsk(iq, iq.size(), bits, bitUs, SAMPLE_RATE, offsetHz, devHz, amp, ppm);
    iq.resize(iq.size() + 50000, cf(0, 0));
    addNoise(iq, sigma);
    return iq;
}

static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

static void testReference() {
    // Published example message from a Fine Offset WH31E: ID C3, channel 1, 6.9 C, 92 %
    FskBurst b;
    b.bits = frameBits({ 0x30, 0xC3, 0x81, 0xD5, 0x5C, 0x2A, 0xCF }, 6);
    auto r = decodeFskDevices(b);
    CHECK(r.size() == 1 && r[0].id == "C3" && r[0].channel == 1 && near(r[0].tempC, 6.9, 0.01) && r[0].humidity == 92,
          "WH31E reference message: %s", r.empty() ? "-" : r[0].model.c_str());
    // Same message with one byte changed must fail its CRC
    b.bits = frameBits({ 0x30, 0xC3, 0x81, 0xD6, 0x5C, 0x2A, 0xCF }, 6);
    CHECK(decodeFskDevices(b).empty(), "corrupted WH31E rejected");
}

static void testTpms() {
    auto lead = [](const char* tail) {
        std::vector<uint8_t> p = bitsOf("10101010101010101010101010101010");
        auto t = bitsOf(tail);
        p.insert(p.end(), t.begin(), t.end());
        return p;
    };
    auto withCrc = [](std::vector<uint8_t> b, int n, uint8_t poly, uint8_t init) {
        b.push_back(crc8(b.data(), n, poly, init));
        return b;
    };
    struct Case {
        const char* name;
        std::vector<uint8_t> bits;
        double bitUs;
        const char* model;
        const char* id;
        int kPa;
        double tC;
    };
    std::vector<Case> cases;
    {
        // Citroen: XOR of bytes 1-9 is zero; pressure 1.364 kPa a step, temperature +50
        std::vector<uint8_t> b = { 0x20, 0x8A, 0x3B, 0x4C, 0x5D, 0x01, 0xA8, 0x44, 0x63, 0 };
        for (int i = 1; i < 9; i++) { b[9] ^= b[i]; }
        cases.push_back({ "Citroen", tpmsManchester(lead("1010101010101001"), b), 52, "TPMS Citroen/Peugeot (VDO)", "...C5D", 229, 18 });
    }
    {
        std::vector<uint8_t> b = withCrc({ 0x21, 0x11, 0x22, 0x33, 0x44, 0x02, 0xA0, 0x46, 0x10 }, 9, 0x07, 0xAA);
        cases.push_back({ "Hyundai VDO", tpmsManchester(lead("1010101010101001"), b), 52, "TPMS Hyundai/Kia (VDO)", "...344", 220, 20 });
    }
    {
        // Renault: 10-bit pressure in 0.75 kPa, temperature +30, ID little-endian in bytes 3-5
        int raw = 300;   // 225 kPa
        std::vector<uint8_t> b = withCrc({ (uint8_t)(0xC0 | (raw >> 8)), (uint8_t)raw, 45, 0x56, 0x34, 0x12, 0xFF, 0xFF }, 8, 0x07, 0x00);
        cases.push_back({ "Renault", tpmsManchester(lead("1010101010101001"), b), 52, "TPMS Renault", "...456", 225, 15 });
    }
    {
        // Ford: PSI x 4, temperature +56, sum checksum
        std::vector<uint8_t> b = { 0xAB, 0xCD, 0xEF, 0x12, 132, 76, 0x02 };
        uint8_t sum = 0;
        for (uint8_t v : b) { sum = (uint8_t)(sum + v); }
        b.push_back(sum);
        cases.push_back({ "Ford", tpmsManchester(lead("1010101010101001"), b), 52, "TPMS Ford", "...F12", 228, 20 });
    }
    {
        // Toyota: 32-bit ID, status bit, pressure (1/4 psi, -7), temperature +40, 7-bit status, inverted pressure
        unsigned p1 = 160, t = 62;   // 33 psi, 22 C
        std::vector<uint8_t> b = { 0x0F, 0xED, 0xCB, 0xA9, (uint8_t)(0x00 | (p1 >> 1)), (uint8_t)((p1 & 1) << 7 | (t >> 1)),
                                   (uint8_t)((t & 1) << 7), (uint8_t)(p1 ^ 0xFF) };
        b = withCrc(b, 8, 0x07, 0x80);
        cases.push_back({ "Toyota", tpmsDiffManchester(lead("101010011110"), b, 72), 52, "TPMS Toyota (PMV-C210)", "...BA9", 228, 22 });
    }
    {
        // BMW (HUF): Manchester with inverted bits; CRC-8 0x2F init 0xAA over all 11 bytes is zero
        std::vector<uint8_t> b = withCrc({ 0x03, 0x23, 0xE1, 0x36, 0xA1, 94, 72, 0x01, 0x6B, 104 }, 10, 0x2F, 0xAA);
        cases.push_back({ "BMW", tpmsManchester(lead("1010101001011001"), b, true), 25, "TPMS BMW (HUF)", "...6A1", 230, 20 });
    }
    {
        // Kia: preamble ED 71, then 69 Manchester bits: F, pressure (psi x 5), temperature +50, 32-bit ID, 12 unknown,
        // 5 bits of CRC-8 0x07 init 0x76 (a frame whose CRC ends in 000)
        std::vector<uint8_t> b;
        for (int d = 0; d < 4096; d++) {
            uint8_t pr = 165, t = 70;   // 33 psi = 228 kPa, 20 C
            uint32_t id = 0x1357ACE0;
            b = { (uint8_t)(0xF0 | pr >> 4), (uint8_t)(pr << 4 | t >> 4), (uint8_t)(t << 4 | id >> 28), (uint8_t)(id >> 20), (uint8_t)(id >> 12),
                  (uint8_t)(id >> 4), (uint8_t)((id & 0xF) << 4 | d >> 8), (uint8_t)d };
            uint8_t c = crc8(b.data(), 8, 0x07, 0x76);
            if ((c & 7) == 0) {
                b.push_back(c);
                break;
            }
        }
        auto bits = tpmsManchester(lead("1110110101110001"), b);
        bits.resize(bits.size() - 6);   // 69 bits sent, not 72
        cases.push_back({ "Kia", bits, 50, "TPMS Kia/Hyundai", "...CE0", 228, 20 });
    }
    for (const auto& c : cases) {
        auto r = decode(signal(c.bits, c.bitUs, 30000, 20));
        bool ok = r.readings.size() == 1 && r.readings[0].model == c.model && r.readings[0].id == c.id && near(r.readings[0].tempC, c.tC, 0.5) &&
                  r.readings[0].extra.find(std::to_string(c.kPa) + " kPa") == 0;
        CHECK(ok, "%s: %zu bursts, %zu readings%s", c.name, r.bursts.size(), r.readings.size(),
              r.readings.empty() ? "" : (": " + r.readings[0].model + " " + r.readings[0].id + " " + r.readings[0].extra + " " +
                                         std::to_string(r.readings[0].tempC)).c_str());
        if (ok) { printf("  ok %s: %s %s, %s, %.0f C\n", c.name, r.readings[0].model.c_str(), r.readings[0].id.c_str(), r.readings[0].extra.c_str(), r.readings[0].tempC); }
    }
    // A corrupted Renault frame must not decode
    {
        std::vector<uint8_t> b = withCrc({ 0xC1, 0x2C, 45, 0x56, 0x34, 0x12, 0xFF, 0xFF }, 8, 0x07, 0x00);
        b[2] ^= 0x10;
        auto r = decode(signal(tpmsManchester(lead("1010101010101001"), b), 52, 30000, 20));
        CHECK(r.readings.empty(), "corrupted TPMS frame rejected");
    }
}

static void testDevices() {
    struct Case {
        const char* name;
        std::vector<uint8_t> msg;
        double bitUs, devHz;
        double tC;
        int hum;
        const char* model;
    };
    std::vector<Case> cases = {
        { "WH31E", wh31eMsg(0x5A, 3, -4.7, 61, false), 58.0, 35000, -4.7, 61, "FineOffset-WH31E" },
        { "TX29", tx29Msg(41, 21.3, 106), 58.0, 30000, 21.3, -1, "LaCrosse-TX29IT" },
        { "TX35 (humidity)", tx29Msg(7, -12.5, 48), 58.0, 30000, -12.5, 48, "LaCrosse-TX29IT" },
        { "Bresser 5-in-1", bresser5Msg(0xB7, 13.6, 77), 122.0, 40000, 13.6, 77, "Bresser-5in1" },
        { "Bresser 6-in-1", bresser6Msg(0x1A2B3C4D, 2, -3.2, 85), 122.0, 40000, -3.2, 85, "Bresser-6in1" },
    };
    for (const auto& c : cases) {
        auto r = decode(signal(frameBits(c.msg, 4), c.bitUs, c.devHz, 20));
        bool ok = r.readings.size() == 1 && r.readings[0].model == c.model && near(r.readings[0].tempC, c.tC, 0.051) &&
                  (c.hum < 0 ? !r.readings[0].hasHumidity : r.readings[0].humidity == c.hum);
        CHECK(ok, "%s: %zu bursts, %zu readings%s%s", c.name, r.bursts.size(), r.readings.size(), r.readings.empty() ? "" : ", ",
              r.readings.empty() ? "" : (r.readings[0].model + " " + std::to_string(r.readings[0].tempC)).c_str());
        if (!r.bursts.empty()) {
            CHECK(near(r.bursts[0].bitUs, c.bitUs, 3), "%s bit period %d us", c.name, r.bursts[0].bitUs);
            CHECK(near(r.bursts[0].freqOffsetHz, 20000, 1500), "%s offset %.0f Hz", c.name, r.bursts[0].freqOffsetHz);
        }
        CHECK(r.ookReadings == 0, "%s: OOK decoder named an FSK signal", c.name);
    }
    // Inverted tone convention and a 100 ppm clock error
    {
        auto bits = frameBits(wh31eMsg(0x11, 2, 30.2, 35, true), 4);
        for (auto& b : bits) { b ^= 1; }
        auto r = decode(signal(bits, 58.0, 35000, 20, -45000, 100));
        CHECK(r.readings.size() == 1 && near(r.readings[0].tempC, 30.2, 0.051) && !r.readings[0].batteryOk, "inverted tones, 100 ppm");
    }
}

static void testSensitivity() {
    printf("  Sensitivity (20 WH31E messages per point):\n");
    for (double snr : { 15.0, 12.0, 9.0, 6.0 }) {
        int good = 0, wrong = 0;
        for (int t = 0; t < 20; t++) {
            double tC = -20 + t * 2.1;
            auto r = decode(signal(frameBits(wh31eMsg((uint8_t)(t + 1), 1, tC, 40 + t, false), 4), 58.0, 35000, snr, 10000 + t * 1000));
            for (const auto& x : r.readings) {
                if (near(x.tempC, tC, 0.051)) { good++; }
                else { wrong++; }
            }
        }
        printf("    %4.0f dB: %d/20, wrong %d\n", snr, good, wrong);
        CHECK(wrong == 0, "wrong readings at %.0f dB", snr);
        if (snr == 12.0) { CHECK(good >= 18, "12 dB: %d/20", good); }
    }
}

static void testNoiseAndOok() {
    std::vector<cf> iq(250000 * 10, cf(0, 0));
    addNoise(iq, 0.01);
    auto r = decode(iq);
    CHECK(r.bursts.empty() && r.readings.empty(), "10 s of noise gave %zu bursts", r.bursts.size());
    // An unmodulated carrier (OOK pulse train) is not FSK
    std::vector<cf> c(250000, cf(0, 0));
    for (int p = 0; p < 40; p++) {
        for (int i = 0; i < 2000; i++) { c[50000 + p * 4000 + i] = std::polar(0.05f, (float)(2 * PI * 15000 * i / SAMPLE_RATE)); }
    }
    addNoise(c, 0.01);
    auto r2 = decode(c);
    CHECK(r2.bursts.empty(), "OOK carrier gave %zu FSK bursts", r2.bursts.size());
}

// A car-key style frame: 1010 preamble, then Manchester-coded data (one chip per sliced bit)
static std::vector<uint8_t> keyFrame(uint64_t data, int dataBits) {
    std::vector<uint8_t> b;
    for (int i = 0; i < 24; i++) { b.push_back((uint8_t)(i & 1 ? 0 : 1)); }
    b.push_back(0); b.push_back(0); b.push_back(1); b.push_back(1);   // sync breaks the preamble
    for (int i = dataBits - 1; i >= 0; i--) {
        int v = (int)((data >> i) & 1);
        b.push_back((uint8_t)v);
        b.push_back((uint8_t)!v);
    }
    return b;
}

// Separate bursts with the given gaps (ms); returns every report the tracker gave
static std::vector<FskRemote> remoteRun(const std::vector<std::vector<uint8_t>>& frames, double gapMs, double snrDb,
                                        double bitUs = 100, double devHz = 30000) {
    double sigma = 0.01, amp = std::sqrt(2 * sigma * sigma * std::pow(10.0, snrDb / 10.0));
    std::vector<cf> iq(50000, cf(0, 0));
    for (const auto& f : frames) {
        fsk(iq, iq.size(), f, bitUs, SAMPLE_RATE, 25000, devHz, amp);
        iq.resize(iq.size() + (size_t)(gapMs * 1e-3 * SAMPLE_RATE), cf(0, 0));
    }
    iq.resize(iq.size() + 50000, cf(0, 0));
    addNoise(iq, sigma);
    auto r = decode(iq);
    FskRemoteTracker t;
    std::vector<FskRemote> out;
    for (const auto& b : r.bursts) {
        auto x = t.add(b);
        if (x.repeats >= 2) { out.push_back(x); }
    }
    return out;
}

static void testRemotes() {
    auto key = keyFrame(0xC3A51E7D96ull, 40), other = keyFrame(0x5B0F2E91C4ull, 40);
    auto presses = [](const std::vector<FskRemote>& v) { int n = 0; for (auto& x : v) { n += x.newPress; } return n; };
    {
        auto v = remoteRun({ key, key, key }, 12, 20);
        CHECK(!v.empty() && presses(v) == 1 && v.back().repeats == 3 && near(v.back().bitUs, 100, 6) &&
              near(v.back().deviationHz, 30000, 4000), "3 frames 12 ms apart: %zu reports, repeats %d, %d us, +-%d Hz",
              v.size(), v.empty() ? 0 : v.back().repeats, v.empty() ? 0 : v.back().bitUs, v.empty() ? 0 : v.back().deviationHz);
        if (!v.empty()) { printf("  separate bursts: %d bits x %d, %d us/bit, +-%d Hz\n", v.back().bits, v.back().repeats, v.back().bitUs, v.back().deviationHz); }
    }
    {
        // Back to back in one burst, no gap between copies
        std::vector<uint8_t> joined;
        for (int k = 0; k < 4; k++) { joined.insert(joined.end(), key.begin(), key.end()); }
        auto v = remoteRun({ joined }, 10, 20);
        CHECK(v.size() == 1 && v[0].repeats >= 3 && v[0].newPress && near(v[0].bits, (double)key.size(), 3),
              "4 frames in one burst: %zu reports, %d bits x %d", v.size(), v.empty() ? 0 : v[0].bits, v.empty() ? 0 : v[0].repeats);
        if (!v.empty()) { printf("  one burst: %d bits x %d\n", v[0].bits, v[0].repeats); }
    }
    {
        auto v = remoteRun({ key, key }, 12, 12);
        CHECK(presses(v) == 1, "two frames at 12 dB SNR: %zu reports", v.size());
    }
    {
        auto v = remoteRun({ key, other }, 12, 20);
        CHECK(v.empty(), "two different frames gave %zu reports", v.size());
    }
    {
        auto v = remoteRun({ key, key }, 900, 20);
        CHECK(v.empty(), "frames 0.9 s apart gave %zu reports", v.size());
    }
    {
        // A pure 1010 tone and a constant carrier swing carry no data
        std::vector<uint8_t> tone(200);
        for (size_t i = 0; i < tone.size(); i++) { tone[i] = (uint8_t)((i / 2) & 1); }
        auto v = remoteRun({ tone, tone, tone }, 12, 20);
        CHECK(v.empty(), "repeated tone pattern gave %zu reports", v.size());
    }
}

static bool writeWav(const std::string& path, const std::vector<cf>& iq, int rate) {
    FILE* f = fopen(path.c_str(), "wb");
    if (!f) { return false; }
    auto u32 = [&](uint32_t v) { fwrite(&v, 4, 1, f); };
    auto u16 = [&](uint16_t v) { fwrite(&v, 2, 1, f); };
    uint32_t dataBytes = (uint32_t)iq.size() * 4;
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
    if (argc > 2 && std::string(argv[1]) == "--keywav") {
        // 1 MHz recording centred on 433.92 MHz: three presses of an FSK car key, three frames each
        const double R = 1000000;
        std::vector<cf> iq((size_t)(R * 0.3), cf(0, 0));
        auto key = keyFrame(0xC3A51E7D96ull, 40);
        for (int press = 0; press < 3; press++) {
            for (int k = 0; k < 3; k++) {
                fsk(iq, iq.size(), key, 100, R, 20000, 30000, 0.15);
                iq.resize(iq.size() + (size_t)(R * 0.012), cf(0, 0));
            }
            key = keyFrame(0xC3A51E7D96ull + 0x9E3779B1ull * (press + 1), 40);   // a rolling code changes each press
            iq.resize(iq.size() + (size_t)(R * 1.5), cf(0, 0));
        }
        addNoise(iq, 0.004);
        std::string path = std::string(argv[2]) + "/ism_fsk_key_433920000Hz.wav";
        bool ok = writeWav(path, iq, (int)R);
        printf("%s %s\n", ok ? "wrote" : "could not write", path.c_str());
        return ok ? 0 : 1;
    }
    if (argc > 2 && std::string(argv[1]) == "--wav") {
        // 1 MHz recording centred on 868.3 MHz: four FSK sensors transmitting in turn
        const double R = 1000000;
        std::vector<cf> iq((size_t)(R * 0.3), cf(0, 0));
        for (int k = 0; k < 3; k++) {
            fsk(iq, iq.size(), frameBits(wh31eMsg(0x5A, 1, 18.4 + k * 0.1, 55, false), 4), 58, R, 30000, 35000, 0.2);
            iq.resize(iq.size() + (size_t)(R * 0.5), cf(0, 0));
            fsk(iq, iq.size(), frameBits(tx29Msg(41, 6.2 - k * 0.1, 81), 4), 58, R, -50000, 30000, 0.12);
            iq.resize(iq.size() + (size_t)(R * 0.5), cf(0, 0));
            fsk(iq, iq.size(), frameBits(bresser5Msg(0xB7, 11.0 + k * 0.2, 70), 4), 122, R, 60000, 40000, 0.25);
            iq.resize(iq.size() + (size_t)(R * 0.5), cf(0, 0));
            fsk(iq, iq.size(), frameBits(bresser6Msg(0x1A2B3C4D, 2, -1.5, 90), 4), 122, R, -15000, 40000, 0.1);
            iq.resize(iq.size() + (size_t)(R * 1.0), cf(0, 0));
        }
        addNoise(iq, 0.004);
        std::string path = std::string(argv[2]) + "/ism_fsk_test_868300000Hz.wav";
        bool ok = writeWav(path, iq, (int)R);
        printf("%s %s\n", ok ? "wrote" : "could not write", path.c_str());
        return ok ? 0 : 1;
    }
    printf("reference\n");
    testReference();
    printf("devices\n");
    testDevices();
    printf("tyre pressure sensors\n");
    testTpms();
    printf("FSK remotes\n");
    testRemotes();
    printf("noise\n");
    testNoiseAndOok();
    printf("sensitivity\n");
    testSensitivity();
    printf(failures ? "%d FAILED\n" : "all passed\n", failures);
    return failures ? 1 : 0;
}
