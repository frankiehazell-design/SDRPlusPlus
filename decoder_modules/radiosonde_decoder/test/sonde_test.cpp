// Tests for the RS41 radiosonde decoder: Reed-Solomon, coordinates, then synthetic GFSK frames.
#include "sonde/demod.h"
#include "sonde/rs41.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstring>
#include <random>
#include <string>
#include <vector>

using namespace sonde;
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

static std::mt19937 rng(41);
static const double PI = 3.14159265358979323846;

static void testReedSolomon() {
    int ok = 0, detected = 0, wrong = 0;
    for (int t = 0; t < 400; t++) {
        uint8_t cw[255] = {};
        for (int i = 24; i < 255; i++) { cw[i] = (uint8_t)rng(); }
        rsEncode(cw);
        uint8_t orig[255];
        memcpy(orig, cw, 255);
        int nerr = t % 16;   // 0..15 errors: up to 12 must be corrected
        std::vector<int> pos(255);
        for (int i = 0; i < 255; i++) { pos[i] = i; }
        std::shuffle(pos.begin(), pos.end(), rng);
        for (int k = 0; k < nerr; k++) { cw[pos[k]] ^= (uint8_t)(1 + rng() % 255); }
        int r = rsDecode(cw);
        bool same = memcmp(cw, orig, 255) == 0;
        if (nerr <= 12) {
            if (r == nerr && same) { ok++; }
            else { CHECK(false, "%d errors: result %d, same %d", nerr, r, same); }
        }
        else if (r < 0) { detected++; }
        else if (!same) { wrong++; }
    }
    printf("Reed-Solomon: %d corrected (<=12 errors); beyond 12: %d detected, %d miscorrected\n", ok, detected, wrong);
}

static void testCoordinates() {
    double x, y, z, lat, lon, alt;
    geodeticToEcef(51.5, -0.5, 25000.0, x, y, z);
    ecefToGeodetic(x, y, z, lat, lon, alt);
    CHECK(std::abs(lat - 51.5) < 1e-7 && std::abs(lon + 0.5) < 1e-7 && std::abs(alt - 25000) < 0.01, "ECEF round trip %.8f %.8f %.3f", lat, lon, alt);
    CHECK(gpsToUtc(2400, 3600.0 * 24 + 18) == "2026-01-05 00:00:00", "GPS time %s", gpsToUtc(2400, 3600.0 * 24 + 18).c_str());
}

// ---- Frame builder ----

struct Flight {
    std::string serial = "W1234567";
    double lat0 = 51.20, lon0 = -1.30, climb = 5.0, east = 8.0, north = 3.0;
};

static void putBlock(std::vector<uint8_t>& f, int& pos, uint8_t id, const std::vector<uint8_t>& payload) {
    f[pos] = id;
    f[pos + 1] = (uint8_t)payload.size();
    memcpy(&f[pos + 2], payload.data(), payload.size());
    uint16_t crc = crc16ccitt(payload.data(), (int)payload.size());
    f[pos + 2 + payload.size()] = (uint8_t)(crc & 0xFF);
    f[pos + 3 + payload.size()] = (uint8_t)(crc >> 8);
    pos += 4 + (int)payload.size();
}

static void le(std::vector<uint8_t>& p, int at, int64_t v, int n) {
    for (int i = 0; i < n; i++) { p[at + i] = (uint8_t)((uint64_t)v >> (8 * i)); }
}

// Synthetic factory calibration: reference resistors, the standard RS41 temperature polynomial, a simple linear
// humidity matrix (RH = 100 * Cp), type string RS41-SG; CRC over fragments 0..49
static std::vector<uint8_t> makeCalibration() {
    std::vector<uint8_t> c(CAL_FRAGMENTS * 16, 0);
    auto f = [&](int at, float v) { memcpy(&c[at], &v, 4); };
    f(61, 750.0f);
    f(65, 1100.0f);
    f(69, 0.0f);
    f(73, 100.0f);
    const float co[3] = { -243.911f, 0.187654f, 8.2e-06f };
    for (int i = 0; i < 3; i++) {
        f(77 + 4 * i, co[i]);
        f(293 + 4 * i, co[i]);
    }
    f(89, 1.0f);
    f(305, 1.0f);
    f(117, 50.0f);
    f(121, 1.0f);
    f(125 + 4 * 6, 100.0f);
    memcpy(&c[0x21 * 16 + 8], "RS41-SG", 7);
    uint16_t crc = crc16ccitt(c.data() + 2, 50 * 16 - 2);
    c[0] = (uint8_t)crc;
    c[1] = (uint8_t)(crc >> 8);
    return c;
}

static double flightTemp(double alt) { return 15.0 - 0.0065 * alt; }
static double flightHum(int t) { return 80.0 - (t % 300) * 0.2; }

// Counts for a resistance: f = g * (R + Rb) with g = 400, Rb = 50 for the sensor and both references
static void tempCounts(double tC, uint32_t* m) {
    const double c0 = -243.911f, c1 = 0.187654f, c2 = 8.2e-06f;
    double r = (-c1 + std::sqrt(c1 * c1 - 4 * c2 * (c0 - tC))) / (2 * c2);
    m[0] = (uint32_t)std::llround(400 * (r + 50));
    m[1] = 400 * 800;
    m[2] = 400 * 1150;
}

// Descrambled frame for second t of the flight
static std::vector<uint8_t> buildFrame(const Flight& fl, int t) {
    static const std::vector<uint8_t> cal = makeCalibration();
    std::vector<uint8_t> f(RS41_FRAME_STD, 0);
    for (int i = 0; i < 8; i++) { f[i] = RS41_HEADER_RAW[i] ^ RS41_MASK[i]; }
    f[0x38] = 0x0F;
    int pos = 0x39;
    std::vector<uint8_t> st(0x28, 0);
    le(st, 0, 1000 + t, 2);
    memcpy(&st[2], fl.serial.data(), 8);
    st[10] = 29;   // 2.9 V
    st[23] = (uint8_t)(t % CAL_FRAGMENTS);
    memcpy(&st[24], &cal[16 * (t % CAL_FRAGMENTS)], 16);
    putBlock(f, pos, 0x79, st);
    std::vector<uint8_t> ptu(0x2A, 0);
    uint32_t m[12] = {};
    tempCounts(flightTemp(100 + fl.climb * t), m);
    tempCounts(flightTemp(100 + fl.climb * t), m + 6);
    double fh = 0.5 * (1 + flightHum(t) / 100.0);
    m[4] = 100000;
    m[5] = 500000;
    m[3] = (uint32_t)std::llround(m[4] + fh * (m[5] - m[4]));
    for (int i = 0; i < 12; i++) { le(ptu, 3 * i, m[i], 3); }
    putBlock(f, pos, 0x7A, ptu);
    std::vector<uint8_t> g1(0x1E, 0);
    le(g1, 0, 2400, 2);
    le(g1, 2, (int64_t)(36000 + t) * 1000, 4);
    putBlock(f, pos, 0x7C, g1);
    std::vector<uint8_t> g2(0x59);
    for (auto& b : g2) { b = (uint8_t)rng(); }
    putBlock(f, pos, 0x7D, g2);
    // Position and ENU velocity -> ECEF
    double lat = fl.lat0 + fl.north * t / 111320.0, lon = fl.lon0 + fl.east * t / (111320.0 * std::cos(fl.lat0 * PI / 180));
    double alt = 100 + fl.climb * t, x, y, z;
    geodeticToEcef(lat, lon, alt, x, y, z);
    double la = lat * PI / 180, lo = lon * PI / 180;
    double vx = -std::sin(lo) * fl.east - std::sin(la) * std::cos(lo) * fl.north + std::cos(la) * std::cos(lo) * fl.climb;
    double vy = std::cos(lo) * fl.east - std::sin(la) * std::sin(lo) * fl.north + std::cos(la) * std::sin(lo) * fl.climb;
    double vz = std::cos(la) * fl.north + std::sin(la) * fl.climb;
    std::vector<uint8_t> g3(0x15, 0);
    le(g3, 0, std::llround(x * 100), 4);
    le(g3, 4, std::llround(y * 100), 4);
    le(g3, 8, std::llround(z * 100), 4);
    le(g3, 12, std::llround(vx * 100), 2);
    le(g3, 14, std::llround(vy * 100), 2);
    le(g3, 16, std::llround(vz * 100), 2);
    g3[18] = 9;
    putBlock(f, pos, 0x7B, g3);
    putBlock(f, pos, 0x76, std::vector<uint8_t>(0x11, 0));
    rs41AddParity(f);
    return f;
}

// Scramble, send LSB first, GFSK (BT 0.5, +-2.4 kHz) at 48 kHz
static std::vector<float> bitsFor(const std::vector<uint8_t>& frame, int flipBits) {
    std::vector<float> bits;
    for (int i = 0; i < 40; i++) { bits.push_back((rng() & 1) ? 1.0f : -1.0f); }   // whatever precedes the frame
    std::vector<uint8_t> tx(frame.size());
    for (size_t i = 0; i < frame.size(); i++) { tx[i] = frame[i] ^ RS41_MASK[i % 64]; }
    for (int k = 0; k < flipBits; k++) {
        int b = 64 + rng() % ((int)tx.size() * 8 - 64);
        tx[b >> 3] ^= (uint8_t)(1 << (b & 7));
    }
    for (uint8_t by : tx) {
        for (int j = 0; j < 8; j++) { bits.push_back(((by >> j) & 1) ? 1.0f : -1.0f); }
    }
    for (int i = 0; i < 40; i++) { bits.push_back((rng() & 1) ? 1.0f : -1.0f); }
    return bits;
}

static std::vector<cf> gfsk(const std::vector<float>& bits, double fs, double devHz, float amp, double offsetHz) {
    const double sps = fs / BAUD;
    double sigma = std::sqrt(std::log(2.0)) / (2 * PI * 0.5) * sps;
    int half = (int)(3 * sps);
    std::vector<double> g;
    double gs = 0;
    for (int i = -half; i <= half; i++) {
        g.push_back(std::exp(-i * i / (2 * sigma * sigma)));
        gs += g.back();
    }
    int n = (int)(bits.size() * sps);
    std::vector<cf> out(n);
    double ph = 0;
    for (int i = 0; i < n; i++) {
        double f = 0;
        for (int k = -half; k <= half; k++) {
            int idx = (int)((i + k) / sps);
            if (idx >= 0 && idx < (int)bits.size()) { f += g[k + half] * bits[idx]; }
        }
        f /= gs;
        ph = std::fmod(ph + 2 * PI * (devHz * f + offsetHz) / fs, 2 * PI);
        out[i] = std::polar(amp, (float)ph);
    }
    return out;
}

struct Result {
    int sent = 0, good = 0, gps = 0, corrected = 0;
    double maxPosErr = 0, maxClimbErr = 0;
};

static Result run(float snrDb, int frames, int flipBits = 0, double offsetHz = 0, bool noiseOnly = false, bool invert = false) {
    Rs41Demod d;
    Flight fl;
    Result r;
    int t = 0;
    d.onFrame = [&](std::vector<uint8_t>& f) {
        Rs41Data s = parseRs41(f);
        if (s.valid && s.serial == fl.serial && s.blocksBad == 0) { r.good++; }
        if (s.rsCorrected > 0) { r.corrected++; }
        if (s.hasGps) {
            r.gps++;
            int tt = s.frameNumber - 1000;
            double lat = fl.lat0 + fl.north * tt / 111320.0, lon = fl.lon0 + fl.east * tt / (111320.0 * std::cos(fl.lat0 * PI / 180));
            double e = std::hypot((s.lat - lat) * 111320.0, (s.lon - lon) * 111320.0 * std::cos(lat * PI / 180));
            e = std::hypot(e, s.altM - (100 + fl.climb * tt));
            r.maxPosErr = std::max(r.maxPosErr, e);
            r.maxClimbErr = std::max(r.maxClimbErr, std::abs(s.velUp - fl.climb) + std::abs(s.velEast - fl.east) + std::abs(s.velNorth - fl.north));
        }
    };
    std::normal_distribution<float> g(0, 1);
    const float sigma = 0.01f;
    float noiseBw = 2 * sigma * sigma * (12000.0f / 48000.0f);   // SNR measured in 12 kHz
    float amp = std::sqrt(noiseBw * std::pow(10.0f, snrDb / 10.0f));
    for (t = 0; t < frames; t++) {
        std::vector<cf> sig;
        if (!noiseOnly) {
            auto bits = bitsFor(buildFrame(fl, t), flipBits);
            if (invert) {
                for (auto& b : bits) { b = -b; }
            }
            sig = gfsk(bits, SAMPLE_RATE, 2400.0, amp, offsetHz);
            r.sent++;
        }
        else { sig.resize(48000); }
        for (auto& v : sig) { v += cf(sigma * g(rng), sigma * g(rng)); }
        d.process(sig.data(), (int)sig.size());
    }
    return r;
}

static void testPtu() {
    Flight fl;
    Rs41Calibration cal;
    int firstPtu = -1, checked = 0, bad = 0;
    for (int t = 0; t < 400; t++) {
        auto f = buildFrame(fl, t);
        Rs41Data d = parseRs41(f);
        if (d.raw.hasCal) { cal.add(d.raw.calIndex, d.raw.calFrag); }
        Ptu p = computePtu(cal, d.raw, d.hasGps ? d.altM : NAN);
        if (!p.valid) { continue; }
        if (firstPtu < 0) { firstPtu = t; }
        double alt = 100 + fl.climb * t;
        checked++;
        if (std::fabs(p.tempC - flightTemp(alt)) > 0.05 || std::fabs(p.humidity - flightHum(t)) > 0.5 ||
            std::fabs(p.pressureHpa - pressureFromAltitude(alt)) > 0.5 || p.pressureMeasured) {
            if (bad++ < 3) { printf("  t=%d: T %.2f (%.2f) RH %.1f (%.1f) P %.1f\n", t, p.tempC, flightTemp(alt), p.humidity, flightHum(t), p.pressureHpa); }
        }
    }
    printf("  calibration complete after %d frames; %d readings checked, %d wrong; type %s\n", firstPtu + 1, checked, bad, cal.sondeType().c_str());
    CHECK(firstPtu == CAL_FRAGMENTS - 1, "PTU available after one calibration cycle (%d)", firstPtu);
    CHECK(bad == 0 && checked > 300, "PTU values");
    CHECK(cal.sondeType() == "RS41-SG" && !cal.hasPressureSensor(), "sonde type");
    CHECK(std::fabs(pressureFromAltitude(0) - 1013.25) < 0.01 && std::fabs(pressureFromAltitude(11000) - 226.3) < 0.5 &&
              std::fabs(pressureFromAltitude(20000) - 54.75) < 0.3,
          "standard atmosphere");
    // A corrupted fragment must not produce readings
    Rs41Calibration c2;
    auto good = makeCalibration();
    for (int i = 0; i < CAL_FRAGMENTS; i++) {
        uint8_t fr[16];
        memcpy(fr, &good[16 * i], 16);
        if (i == 7) { fr[3] ^= 0x40; }
        c2.add(i, fr);
    }
    CHECK(!c2.complete(), "corrupted calibration rejected");
}

static void testDemod() {
    Result r = run(25, 20);
    printf("clean: %d of %d frames good, %d with GPS, max position error %.2f m, max velocity error %.3f m/s\n", r.good, r.sent, r.gps, r.maxPosErr, r.maxClimbErr);
    CHECK(r.good == r.sent && r.gps == r.sent, "clean %d/%d gps %d", r.good, r.sent, r.gps);
    CHECK(r.maxPosErr < 0.1 && r.maxClimbErr < 0.05, "accuracy %.3f m %.3f m/s", r.maxPosErr, r.maxClimbErr);

    r = run(25, 20, 0, 0, false, true);
    printf("inverted FM polarity: %d of %d\n", r.good, r.sent);
    CHECK(r.good == r.sent, "inverted %d/%d", r.good, r.sent);

    r = run(25, 20, 0, 1500);
    printf("+1.5 kHz offset: %d of %d\n", r.good, r.sent);
    CHECK(r.good >= r.sent - 1, "offset %d/%d", r.good, r.sent);   // the first frame may go while the offset settles

    r = run(25, 20, 12);
    printf("12 bit errors per frame: %d of %d good, %d corrected by Reed-Solomon\n", r.good, r.sent, r.corrected);
    CHECK(r.good == r.sent && r.corrected == r.sent, "RS frames %d/%d corrected %d", r.good, r.sent, r.corrected);

    r = run(0, 60, 0, 0, true);
    printf("noise only (60 s): %d frames\n", r.good);
    CHECK(r.good == 0, "frames from noise");

    printf("sensitivity (SNR in 12 kHz):\n");
    for (float snr : { 15.0f, 12.0f, 10.0f, 8.0f, 6.0f }) {
        r = run(snr, 20);
        printf("  %4.0f dB: %d of %d (%d corrected)\n", snr, r.good, r.sent, r.corrected);
        if (snr >= 10.0f) { CHECK(r.good * 100 >= r.sent * 90, "%d of %d at %.0f dB", r.good, r.sent, snr); }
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
        // 60 s at 240 kHz centred on 403.000 MHz; the sonde transmits on 403.000 MHz, flight time 3600..3660 s (one full calibration cycle)
        const int FS = 240000;
        Flight fl;
        std::normal_distribution<float> g(0, 1);
        std::vector<cf> buf;
        for (int t = 3600; t < 3660; t++) {
            auto bits = bitsFor(buildFrame(fl, t), 0);
            while ((int)bits.size() < 4800) { bits.push_back((rng() & 1) ? 1.0f : -1.0f); }
            bits.resize(4800);   // one second per frame
            auto s = gfsk(bits, FS, 2400.0, 0.2f, 0.0);
            buf.insert(buf.end(), s.begin(), s.end());
        }
        for (auto& v : buf) { v += cf(0.01f * g(rng), 0.01f * g(rng)); }
        std::string path = std::string(argv[2]) + "/sonde_test_403000000Hz.wav";
        bool ok = writeWav(path, buf, FS);
        printf("%s %s\n", ok ? "wrote" : "could not write", path.c_str());
        return ok ? 0 : 1;
    }
    testReedSolomon();
    testCoordinates();
    testPtu();
    testDemod();
    if (failures) {
        printf("%d check(s) FAILED\n", failures);
        return 1;
    }
    printf("All checks passed\n");
    return 0;
}
