// Tests for the 406 MHz beacon decoder.
//   beacon_test                     synthetic checks
//   beacon_test file.cf32 [fs]      decode a recording (complex float centred on 406.05 MHz, default 128000 S/s)
//   beacon_test --wav <folder>      write a 12 s IQ WAV at 406.05 MHz (three bursts) for SDR++'s File Source
#include "beacon/beacon.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

using namespace beacon;
static int failures = 0;
static std::mt19937 rng(406);

static void check(bool ok, const std::string& what) {
    printf("  %s %s\n", ok ? "ok  " : "FAIL", what.c_str());
    if (!ok) { failures++; }
}

static Bits fromHex(const char* hex, int firstBit) {
    Bits b(145, 0);
    int k = firstBit;
    for (const char* c = hex; *c; c++) {
        if (*c == ' ') { continue; }
        int v = (*c >= 'A') ? *c - 'A' + 10 : *c - '0';
        for (int j = 3; j >= 0; j--) { b[k++] = (v >> j) & 1; }
    }
    return b;
}

static void setBits(Bits& b, int from, int to, uint32_t v) {
    for (int i = to; i >= from; i--) {
        b[i] = v & 1;
        v >>= 1;
    }
}

// The spec's example: a short serial user message (C/S T.001 Annex B1)
static Bits specShort() { return fromHex("56E68 04002 20200 96552 50", 25); }

// A long standard location EPIRB (MMSI) message with a position
static Bits standardLocation(double lat, double lon, bool test = false) {
    Bits b(145, 0);
    b[25] = 1;   // long
    b[26] = 0;   // location protocols
    setBits(b, 27, 36, 232);
    setBits(b, 37, 40, test ? 0xE : 0x2);
    setBits(b, 41, 60, 123456);
    setBits(b, 61, 64, 0);
    // PDF-1: 15' position, rounded down; PDF-2: the remainder to 4"
    auto coarse = [](double v, int unitsPerDeg) { return (uint32_t)std::floor(std::abs(v) * unitsPerDeg); };
    uint32_t la = coarse(lat, 4), lo = coarse(lon, 4);
    b[65] = lat < 0;
    setBits(b, 66, 74, la);
    b[75] = lon < 0;
    setBits(b, 76, 85, lo);
    setBits(b, 107, 109, 6);
    b[110] = 1;
    b[111] = 1;   // internal GNSS
    b[112] = 1;   // 121.5 MHz homing
    auto offset = [&](int at, double v, uint32_t q) {
        double rest = std::abs(v) - q / 4.0;   // degrees past the coarse value, always positive here
        int secs = (int)std::lround(rest * 3600 / 4) * 4;
        b[at] = 1;
        setBits(b, at + 1, at + 5, (uint32_t)(secs / 60));
        setBits(b, at + 6, at + 9, (uint32_t)((secs % 60) / 4));
    };
    offset(113, lat, la);
    offset(123, lon, lo);
    return b;
}

// Burst: 160 ms carrier, then biphase-L PM +-1.1 rad, with 150 us rise/fall
static void addBurst(std::vector<cf>& x, size_t at, const Bits& msg, double fs, double fHz, double amp, double phase0) {
    const int nbits = msg[25] ? 144 : 112;
    const double bitT = 1.0 / 400.0, rise = 150e-6;
    const size_t len = (size_t)((0.160 + nbits * bitT + 0.005) * fs);
    double lp = 0;   // first-order smoothing of the phase steps (about the specified rise time)
    const double alpha = 1.0 - std::exp(-1.0 / (rise / 2.2 * fs));
    for (size_t n = 0; n < len && at + n < x.size(); n++) {
        double t = n / fs, target = 0;
        if (t >= 0.160) {
            double u = (t - 0.160) / bitT;
            int k = (int)u + 1;
            if (k <= nbits) {
                bool first = (u - std::floor(u)) < 0.5;
                int b = msg[k];
                target = (b ? 1.1 : -1.1) * (first ? 1 : -1);
            }
        }
        lp += alpha * (target - lp);
        double ph = 2 * 3.14159265358979 * fHz * t + phase0 + lp;
        x[at + n] += cf((float)(amp * std::cos(ph)), (float)(amp * std::sin(ph)));
    }
}

static std::vector<cf> noise(size_t n, double sigma) {
    std::normal_distribution<float> g(0, (float)(sigma / std::sqrt(2.0)));
    std::vector<cf> x(n);
    for (auto& v : x) { v = cf(g(rng), g(rng)); }
    return x;
}

static std::vector<Message> run(const std::vector<cf>& x, double fs) {
    Receiver rx(fs);
    std::vector<Message> got;
    rx.onMessage = [&](const Message& m) { got.push_back(m); };
    for (size_t i = 0; i < x.size(); i += 1000) { rx.process(x.data() + i, std::min<size_t>(1000, x.size() - i)); }
    return got;
}

static int runFile(const char* path, double fs) {
    FILE* f = fopen(path, "rb");
    if (!f) {
        printf("cannot open %s\n", path);
        return 1;
    }
    Receiver rx(fs);
    rx.onMessage = [](const Message& m) {
        printf("%s %s, country %d %s, %s%s, BCH %d/%d, %.0f Hz, %.0f dB\n", m.hexId.c_str(), m.protocol.c_str(), m.country,
               countryName(m.country).c_str(), m.beaconType.c_str(), m.selfTest ? ", SELF-TEST" : "", m.bch1Errors, m.bch2Errors, m.freqHz, m.snrDb);
    };
    std::vector<cf> buf(1 << 16);
    size_t n;
    while ((n = fread(buf.data(), sizeof(cf), buf.size(), f)) > 0) { rx.process(buf.data(), n); }
    fclose(f);
    printf("%d carriers, %d decoded, %d failed\n", rx.bursts, rx.decoded, rx.failed);
    return 0;
}

static int writeWav(const std::string& folder) {
    const double fs = 256000.0;
    auto x = noise((size_t)(fs * 12), 0.02);
    addBurst(x, (size_t)(1.0 * fs), frame(specShort(), false), fs, -22000.0, 0.3, 0.0);
    addBurst(x, (size_t)(5.0 * fs), frame(standardLocation(50.7812, -1.2034), true), fs, 28000.0, 0.3, 1.0);
    addBurst(x, (size_t)(9.0 * fs), frame(standardLocation(50.7812, -1.2034, true), false), fs, 3000.0, 0.3, 2.0);
    std::string path = folder + "/beacon406_test_406050000Hz.wav";
    FILE* f = fopen(path.c_str(), "wb");
    if (!f) {
        printf("could not write %s\n", path.c_str());
        return 1;
    }
    uint32_t sr = (uint32_t)fs, bytes = (uint32_t)(x.size() * 4);
    auto u32 = [&](uint32_t v) { fwrite(&v, 4, 1, f); };
    auto u16 = [&](uint16_t v) { fwrite(&v, 2, 1, f); };
    fwrite("RIFF", 1, 4, f);
    u32(36 + bytes);
    fwrite("WAVEfmt ", 1, 8, f);
    u32(16);
    u16(1);
    u16(2);
    u32(sr);
    u32(sr * 4);
    u16(4);
    u16(16);
    fwrite("data", 1, 4, f);
    u32(bytes);
    for (const auto& v : x) {
        int16_t s2[2] = { (int16_t)std::max(-32767.0f, std::min(32767.0f, v.real() * 60000.0f)),
                          (int16_t)std::max(-32767.0f, std::min(32767.0f, v.imag() * 60000.0f)) };
        fwrite(s2, 2, 2, f);
    }
    fclose(f);
    printf("wrote %s\n", path.c_str());
    return 0;
}

int main(int argc, char** argv) {
    if (argc == 3 && std::string(argv[1]) == "--wav") { return writeWav(argv[2]); }
    if (argc > 1) { return runFile(argv[1], argc > 2 ? atof(argv[2]) : IQ_RATE); }

    printf("Coding (C/S T.001 Annex B examples)\n");
    {
        Bits b = specShort();
        uint32_t r = bch1Remainder(b);
        check(r == 0x59549, "BCH-1 of the spec's example is 001011001010101001001");   // 0b001011001010101001001
        uint32_t sent = 0;
        for (int i = 86; i <= 106; i++) { sent = (sent << 1) | b[i]; }
        check(sent == r, "and matches the BCH bits in the example message");
        Bits c(145, 0);
        const char* p2 = "10010101110000000000010111";
        for (int i = 0; i < 26; i++) { c[107 + i] = p2[i] - '0'; }
        check(bch2Remainder(c) == 0x151, "BCH-2 of the spec's example is 0001 0101 0001");
        Message m;
        m.bits = b;
        m.bits.resize(145, 0);
        m.bch1Errors = correctBch1(m.bits);
        parse(m);
        check(m.bch1Errors == 0, "the example message passes its BCH check");
        check(m.hexId == "ADCD00800440401", "15 hex ID ADCD0 08004 40401 (got " + m.hexId + ")");
        check(m.country == 366 && m.beaconType == "EPIRB (float free)" && !m.longMessage,
              "country 366, serial user protocol, float free EPIRB (got " + m.protocol + ", " + m.beaconType + ")");
    }
    {
        std::uniform_int_distribution<int> bit(0, 1), pos1(25, 106), pos2(107, 144);
        int ok1 = 0, ok2 = 0, wrong = 0;
        const int N = 300;
        for (int t = 0; t < N; t++) {
            Bits d(145, 0);
            d[25] = 1;
            for (int i = 26; i <= 132; i++) { d[i] = bit(rng); }
            Bits b = frame(d, false), e = b;
            int ne = 1 + t % 3;
            for (int k = 0; k < ne;) {
                int p = pos1(rng);
                if (e[p] == b[p]) {
                    e[p] ^= 1;
                    k++;
                }
            }
            int ne2 = 1 + t % 2;
            for (int k = 0; k < ne2;) {
                int p = pos2(rng);
                if (e[p] == b[p]) {
                    e[p] ^= 1;
                    k++;
                }
            }
            int c1 = correctBch1(e), c2 = correctBch2(e);
            ok1 += c1 == ne;
            ok2 += c2 == ne2;
            wrong += e != b;
        }
        check(ok1 == N && ok2 == N && wrong == 0, "1-3 errors in PDF-1 and 1-2 in PDF-2 always corrected (" + std::to_string(ok1) + ", " +
                                                      std::to_string(ok2) + "/" + std::to_string(N) + ")");
    }

    printf("Message fields\n");
    {
        Bits b = frame(standardLocation(50.7812, -1.2034), false);
        Message m;
        m.bits = b;
        m.bch1Errors = correctBch1(m.bits);
        m.bch2Errors = correctBch2(m.bits);
        parse(m);
        char pos[80];
        snprintf(pos, sizeof(pos), "%.4f, %.4f", m.lat, m.lon);
        check(m.hasPosition && std::abs(m.lat - 50.7812) < 0.0012 && std::abs(m.lon + 1.2034) < 0.0012,
              std::string("standard location to 4\": ") + pos + " (" + m.positionNote + ")");
        check(m.identity == "MMSI 232123456" && m.beaconType == "EPIRB" && m.homing121, "MMSI 232123456, EPIRB, 121.5 MHz homing (got " + m.identity + ")");
        check(countryName(m.country) == "United Kingdom", "country 232 is the United Kingdom");
        // The 15 hex ID uses default position bits, so it is the same wherever the beacon is
        Message m2;
        m2.bits = frame(standardLocation(10.0, 20.0), false);
        m2.bch1Errors = correctBch1(m2.bits);
        m2.bch2Errors = correctBch2(m2.bits);
        parse(m2);
        check(m2.hexId == m.hexId && m.hexId.size() == 15, "the 15 hex ID ignores the position (" + m.hexId + ")");
    }

    const double fs = IQ_RATE;
    printf("Bursts\n");
    {
        auto x = noise((size_t)(fs * 3), 1.0);
        addBurst(x, (size_t)(0.4 * fs), frame(specShort(), false), fs, 12345.0, 0.5, 0.3);
        addBurst(x, (size_t)(1.6 * fs), frame(standardLocation(50.7812, -1.2034), true), fs, -31000.0, 0.5, 2.0);
        auto got = run(x, fs);
        bool ok = got.size() == 2;
        if (ok) {
            ok = got[0].hexId == "ADCD00800440401" && !got[0].selfTest && std::abs(got[0].freqHz - 12345.0) < 40 && got[1].selfTest &&
                 got[1].hasPosition && std::abs(got[1].lat - 50.7812) < 0.002 && got[1].bch2Errors == 0;
        }
        check(ok, "a short and a long (self-test) burst at different frequencies: " + std::to_string(got.size()) + "/2 decoded");
    }
    {
        auto x = noise((size_t)(fs * 2), 1.0);
        addBurst(x, (size_t)(0.3 * fs), frame(specShort(), false), fs, 20000.0, 0.5, 0.0);
        addBurst(x, (size_t)(0.5 * fs), frame(standardLocation(-33.9, 151.2), false), fs, -5000.0, 0.5, 1.0);
        auto got = run(x, fs);
        check(got.size() == 2, "two beacons overlapping in time: " + std::to_string(got.size()) + "/2");
    }
    {
        // Phase polarity reversed (the receiver's conjugate) and a carrier off by 20 Hz from a bin centre
        auto x = noise((size_t)(fs * 1.5), 1.0);
        addBurst(x, (size_t)(0.3 * fs), frame(specShort(), false), fs, 1020.0, 0.5, 0.0);
        for (auto& v : x) { v = std::conj(v); }
        auto got = run(x, fs);
        check(got.size() == 1 && got[0].hexId == "ADCD00800440401", "spectrum inverted (opposite phase sense)");
    }

    printf("Weak bursts (20 per level; SNR in the whole 128 kHz)\n");
    for (double snr : { -6.0, -12.0, -15.0, -18.0, -21.0 }) {
        int right = 0, wrong = 0;
        for (int t = 0; t < 20; t++) {
            auto x = noise((size_t)(fs * 1.4), 1.0);
            addBurst(x, (size_t)(0.3 * fs), frame(standardLocation(50.0 + t * 0.1, -1.0), false), fs, (t - 10) * 3000.0 + 7.0,
                     std::pow(10.0, snr / 20.0), t);
            for (auto& m : run(x, fs)) { (m.identity == "MMSI 232123456" && std::abs(m.lat - (50.0 + t * 0.1)) < 0.002 ? right : wrong)++; }
        }
        printf("       %5.1f dB (Eb/N0 %.1f dB): %d/20 right, %d wrong\n", snr, snr + 10 * std::log10(fs / 400.0), right, wrong);
        if (snr >= -15.0) { check(right == 20 && wrong == 0, "every burst at " + std::to_string((int)snr) + " dB"); }
        else { check(wrong == 0, "no wrong messages at " + std::to_string((int)snr) + " dB"); }
    }

    printf("Nothing from noise or steady carriers\n");
    {
        auto x = noise((size_t)(fs * 60), 1.0);
        // a steady carrier the whole time, and one keyed on and off without modulation
        for (size_t n = 0; n < x.size(); n++) {
            double t = n / fs;
            x[n] += 0.5f * cf((float)std::cos(2 * 3.14159265 * 15000 * t), (float)std::sin(2 * 3.14159265 * 15000 * t));
            if (std::fmod(t, 5.0) < 0.6) { x[n] += 0.5f * cf((float)std::cos(2 * 3.14159265 * -22000 * t), (float)std::sin(2 * 3.14159265 * -22000 * t)); }
        }
        Receiver rx(fs);
        int n = 0;
        rx.onMessage = [&](const Message&) { n++; };
        rx.process(x.data(), x.size());
        check(n == 0, "60 s of noise with a steady carrier and a keyed carrier: no messages (" + std::to_string(rx.bursts) + " carriers looked at)");
    }

    printf(failures ? "%d FAILED\n" : "All checks passed\n", failures);
    return failures ? 1 : 0;
}
