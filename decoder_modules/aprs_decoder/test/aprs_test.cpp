// Tests for the APRS decoder: packet parsing, then synthetic AFSK over FM.
#include "aprs/aprs.h"
#include "aprs/ax25.h"
#include "aprs/demod.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

using namespace aprs;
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

static std::mt19937 rng(1200);
static const double PI = 3.14159265358979323846;

static void testParsing() {
    // Examples from the APRS 1.0.1 specification
    Packet p = parse("APRS", "!4903.50N/07201.75W-Test 001234");
    CHECK(p.type == PacketType::Position && p.hasPosition, "uncompressed");
    CHECK(std::abs(p.lat - 49.058333) < 1e-5 && std::abs(p.lon + 72.029167) < 1e-5, "pos %.6f %.6f", p.lat, p.lon);
    CHECK(p.symTable == '/' && p.symCode == '-' && p.comment == "Test 001234", "sym %c%c '%s'", p.symTable, p.symCode, p.comment.c_str());

    p = parse("APRS", "=4903.50N/07201.75W>088/036/A=001234 moving");
    CHECK(p.courseDeg == 88 && p.speedKt == 36 && std::abs(p.altitudeFt - 1234) < 0.5, "course %.0f speed %.0f alt %.0f", p.courseDeg, p.speedKt, p.altitudeFt);
    CHECK(p.comment == " moving", "comment '%s'", p.comment.c_str());

    p = parse("APRS", "@092345z4903.50N/07201.75W>");
    CHECK(p.hasPosition && std::abs(p.lat - 49.058333) < 1e-5, "timestamped position");

    p = parse("APRS", "=/5L!!<*e7>7P[");
    CHECK(p.hasPosition && std::abs(p.lat - 49.5) < 0.001 && std::abs(p.lon + 72.75) < 0.001, "compressed %.4f %.4f", p.lat, p.lon);
    CHECK(p.symCode == '>' && std::abs(p.courseDeg - 88) < 0.5 && std::abs(p.speedKt - 36.2) < 0.2, "compressed sym %c course %.0f speed %.1f", p.symCode, p.courseDeg, p.speedKt);

    // Mic-E example from the specification: 33 25.64 N, 20 knots, course 251
    p = parse("S32U6T", "`(_fn\"Oj/");
    CHECK(p.type == PacketType::MicE && std::abs(p.lat - (33 + 25.64 / 60)) < 1e-4, "Mic-E lat %.5f", p.lat);
    CHECK(p.speedKt == 20 && p.courseDeg == 251 && p.symCode == 'j' && p.symTable == '/', "Mic-E speed %.0f course %.0f sym %c%c", p.speedKt, p.courseDeg, p.symTable, p.symCode);
    // Mic-E with the +100 longitude offset (fifth destination character P-Z) and west (sixth P-Z): 112 07.74 W
    p = parse("S32UVT", "`(_fn\"Oj/");
    CHECK(std::abs(p.lon + (112 + 7.74 / 60)) < 1e-4, "Mic-E lon %.5f", p.lon);

    // Hand-encoded Mic-E near the UK: 51 05.12 N, 0 45.20 W, 25 kt, course 90 (0-9 degrees use the +100 offset)
    p = parse("510UQR", "`vI0nNv>/");
    CHECK(std::abs(p.lat - (51 + 5.12 / 60)) < 1e-4 && std::abs(p.lon + 45.20 / 60) < 1e-4 && p.speedKt == 25 && p.courseDeg == 90,
          "UK Mic-E %.5f %.5f %.0f %.0f", p.lat, p.lon, p.speedKt, p.courseDeg);

    p = parse("APRS", ":G4ABC-7  :Hello there{42");
    CHECK(p.type == PacketType::Message && p.addressee == "G4ABC-7" && p.messageText == "Hello there" && p.messageId == "42",
          "message '%s' '%s' '%s'", p.addressee.c_str(), p.messageText.c_str(), p.messageId.c_str());

    p = parse("APRS", ";LEADER   *092345z4903.50N/07201.75W>088/036");
    CHECK(p.type == PacketType::Object && p.objectName == "LEADER" && !p.killed && p.hasPosition && p.speedKt == 36, "object '%s'", p.objectName.c_str());

    p = parse("APRS", ")AID #2!4903.50N/07201.75WA");
    CHECK(p.type == PacketType::Item && p.objectName == "AID #2" && p.hasPosition, "item '%s'", p.objectName.c_str());

    p = parse("APRS", "!4903.50N/07201.75W_220/004g005t077r000p000P000h50b09900wRSW");
    CHECK(p.type == PacketType::Weather && p.wx.valid, "weather");
    CHECK(p.wx.windDirDeg == 220 && p.wx.windSpeedMph == 4 && p.wx.gustMph == 5 && p.wx.tempF == 77 && p.wx.humidityPct == 50 &&
              std::abs(p.wx.pressureHpa - 990.0) < 0.01,
          "wx dir %d spd %.0f gust %.0f t %.0f h %d b %.1f", p.wx.windDirDeg, p.wx.windSpeedMph, p.wx.gustMph, p.wx.tempF, p.wx.humidityPct, p.wx.pressureHpa);

    p = parse("APRS", ">Net Control Center");
    CHECK(p.type == PacketType::Status && p.comment == "Net Control Center", "status");

    // AX.25 round trip
    auto bytes = buildFrame("G4ABC-9", "APRS", { "WIDE1-1*", "WIDE2-1" }, "!5130.00N/00010.00W>");
    Frame f = parseFrame(bytes);
    CHECK(f.valid && f.isUI() && f.tnc2() == "G4ABC-9>APRS,WIDE1-1*,WIDE2-1:!5130.00N/00010.00W>", "tnc2 '%s'", f.tnc2().c_str());
    printf("parsing: done\n");
}

// ---- Synthetic transmitter: HDLC -> NRZI -> AFSK -> FM ----

static std::vector<float> afsk(const std::vector<uint8_t>& frame, float twistDb, double clockPpm = 0) {
    std::vector<uint8_t> bytes = frame;
    uint16_t fcs = (uint16_t)~crc16(bytes.data(), (int)bytes.size());
    bytes.push_back((uint8_t)(fcs & 0xFF));
    bytes.push_back((uint8_t)(fcs >> 8));
    std::vector<int> bits;
    auto flag = [&] { for (int b : { 0, 1, 1, 1, 1, 1, 1, 0 }) { bits.push_back(b); } };
    for (int i = 0; i < 30; i++) { flag(); }   // TX delay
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
    for (int i = 0; i < 3; i++) { flag(); }

    std::vector<float> out;
    double ph = 0, t = 0;
    bool mark = true;
    double spb = SAMPLE_RATE / BAUD * (1.0 + clockPpm * 1e-6);
    float spaceAmp = std::pow(10.0f, twistDb / 20.0f);
    for (int b : bits) {
        if (!b) { mark = !mark; }
        t += spb;
        while ((double)out.size() < t) {
            ph += 2 * PI * (mark ? MARK_HZ : SPACE_HZ) / SAMPLE_RATE;
            out.push_back((float)std::sin(ph) * (mark ? 1.0f : spaceAmp));
        }
    }
    return out;
}

static std::vector<cf> fm(const std::vector<float>& audio, double devHz, float amp) {
    // Normalise so the louder tone gives devHz deviation
    float peak = 0;
    for (float a : audio) { peak = std::max(peak, std::abs(a)); }
    std::vector<cf> out(audio.size());
    double ph = std::uniform_real_distribution<double>(0, 2 * PI)(rng);
    for (size_t i = 0; i < audio.size(); i++) {
        ph = std::fmod(ph + 2 * PI * devHz * audio[i] / peak / SAMPLE_RATE, 2 * PI);
        out[i] = std::polar(amp, (float)ph);
    }
    return out;
}

static std::vector<std::string> testInfos() {
    return { "!5130.00N/00010.00W>088/036 Test car", "`vI0nNv>/]Mic-E mobile=", ":G4XYZ    :Meeting at 8pm{7", ">On air from the shack",
             "@141530z5045.12N/00120.50W_220/004g005t045r000p000P000h80b10132", ";REPEATER *141530z5101.00N/00100.00Wr145.725MHz" };
}

static int run(float snrDb, int packets, float twistDb, double ppm = 0, bool noiseOnly = false) {
    Demodulator d;
    int got = 0;
    d.onFrame = [&](const std::vector<uint8_t>& b) {
        Frame f = parseFrame(b);
        if (f.valid) { got++; }
    };
    auto infos = testInfos();
    std::normal_distribution<float> g(0, 1);
    // SNR measured in the 12.5 kHz channel; the receiver sees the whole 48 kHz
    const float sigma = 0.01f;
    float noise12k5 = 2 * sigma * sigma * (12500.0f / 48000.0f);
    float amp = std::sqrt(noise12k5 * std::pow(10.0f, snrDb / 10.0f));
    for (int i = 0; i < packets; i++) {
        std::vector<cf> sig;
        if (!noiseOnly) {
            auto frame = buildFrame("G4ABC-" + std::to_string(i % 15 + 1), i % 6 == 1 ? "510UQR" : "APRS", { "WIDE1-1", "WIDE2-2" }, infos[i % infos.size()]);
            sig = fm(afsk(frame, twistDb, ppm), 3000.0, amp);
        }
        else { sig.resize(24000); }
        std::vector<cf> buf(sig.size() + 4800);
        for (auto& v : buf) { v = cf(sigma * g(rng), sigma * g(rng)); }
        for (size_t k = 0; k < sig.size(); k++) { buf[2400 + k] += sig[k]; }
        // An FM channel filter, as the SDR++ VFO would apply: simple 12.5 kHz moving-average-ish low-pass
        std::vector<cf> filt(buf.size());
        cf acc = 0;
        const int L = 4;
        for (size_t k = 0; k < buf.size(); k++) {
            acc += buf[k] - (k >= L ? buf[k - L] : cf(0));
            filt[k] = acc / (float)L;
        }
        d.process(filt.data(), (int)filt.size());
    }
    return got;
}

static void testDemod() {
    int n = 60;
    int clean = run(30.0f, n, 0.0f);
    printf("clean, flat audio: %d of %d\n", clean, n);
    CHECK(clean == n, "clean %d of %d", clean, n);
    for (float tw : { 6.0f, -6.0f }) {
        int r = run(30.0f, n, tw);
        printf("twist %+.0f dB: %d of %d\n", tw, r, n);
        CHECK(r == n, "twist %.0f: %d of %d", tw, r, n);
    }
    int ppm = run(30.0f, n, 0.0f, 300.0);
    printf("TX clock +300 ppm: %d of %d\n", ppm, n);
    CHECK(ppm == n, "clock %d of %d", ppm, n);
    int noise = run(0, 200, 0, 0, true);
    printf("noise only (100 s): %d frames\n", noise);
    CHECK(noise == 0, "frames from noise");
    printf("sensitivity (SNR in 12.5 kHz):\n");
    for (float snr : { 15.0f, 12.0f, 10.0f, 8.0f, 6.0f }) {
        int r = run(snr, n, 0.0f);
        printf("  %4.0f dB: %d of %d\n", snr, r, n);
        if (snr >= 12.0f) { CHECK(r * 100 >= n * 90, "%d of %d at %.0f dB", r, n, snr); }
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

// 9600 Bd G3RUH: HDLC + NRZI, scrambled, FM with +-3 kHz deviation, filtered like the transmitter
static int run9600(float noiseSigma, int packets, double baud = G3RUH_BAUD) {
    Demodulator d;
    int got = 0;
    d.onFrame = [&](const std::vector<uint8_t>& b) {
        if (parseFrame(b).valid) { got++; }
    };
    auto infos = testInfos();
    std::normal_distribution<float> g(0, 1);
    for (int i = 0; i < packets; i++) {
        auto frame = buildFrame("G4ABC-" + std::to_string(i % 15 + 1), "CQ", {}, infos[i % infos.size()]);
        uint16_t fcs = (uint16_t)~crc16(frame.data(), (int)frame.size());
        frame.push_back((uint8_t)(fcs & 0xFF));
        frame.push_back((uint8_t)(fcs >> 8));
        std::vector<int> bits;
        auto flag = [&] { for (int b : { 0, 1, 1, 1, 1, 1, 1, 0 }) { bits.push_back(b); } };
        for (int k = 0; k < 40; k++) { flag(); }
        int ones = 0;
        for (uint8_t by : frame) {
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
        for (int k = 0; k < 4; k++) { flag(); }
        // NRZI: a 0 changes the level
        std::vector<int> lv;
        int level = 0;
        for (int b : bits) {
            if (!b) { level ^= 1; }
            lv.push_back(level);
        }
        auto sc = G3ruhSlicer::scramble(lv);
        double spb = SAMPLE_RATE / baud * (1.0 + 50e-6), t = 0, ph = 0, y = 0;
        double k = 0.45 * baud / 9600.0;
        std::vector<cf> sig;
        for (int b : sc) {
            t += spb;
            while ((double)sig.size() < t) {
                y += k * ((b ? 1.0 : -1.0) - y);   // transmit filter
                ph += 2 * PI * 3000.0 * y / SAMPLE_RATE;
                sig.push_back(std::polar(1.0f, (float)ph));
            }
        }
        std::vector<cf> buf(sig.size() + 4800);
        for (auto& v : buf) { v = cf(noiseSigma * g(rng), noiseSigma * g(rng)); }
        for (size_t k = 0; k < sig.size(); k++) { buf[2400 + k] += sig[k]; }
        // Channel filter, as the VFO would apply at 20 kHz bandwidth
        std::vector<cf> filt(buf.size());
        cf acc = 0;
        const int L = 3;
        for (size_t k = 0; k < buf.size(); k++) {
            acc += buf[k] - (k >= L ? buf[k - L] : cf(0));
            filt[k] = acc / (float)L;
        }
        d.process(filt.data(), (int)filt.size());
    }
    return got;
}

static void test9600() {
    int clean = run9600(0.05f, 20);
    printf("9600 Bd G3RUH: %d of 20 clean\n", clean);
    CHECK(clean == 20, "9600 clean: %d of 20", clean);
    // SNR in a 20 kHz channel: signal power 1, noise 2 sigma^2 x 20/48
    int at15 = 0;
    for (float snr : { 20.0f, 15.0f, 12.0f, 9.0f }) {
        float sigma = std::sqrt(1.0f / std::pow(10.0f, snr / 10.0f) / 2.0f * 48.0f / 20.0f);
        int r = run9600(sigma, 20);
        if (snr == 15.0f) { at15 = r; }
        printf("  %4.0f dB: %d of 20\n", snr, r);
    }
    CHECK(at15 >= 18, "9600 at 15 dB: %d of 20", at15);
    int r4800 = run9600(0.05f, 20, 4800.0);
    printf("4800 Bd G3RUH: %d of 20\n", r4800);
    CHECK(r4800 == 20, "4800: %d of 20", r4800);
}

int main(int argc, char** argv) {
    if (argc == 3 && std::string(argv[1]) == "--wav") {
        // 30 s at 480 kHz centred on 144.800 MHz; the APRS channel is at the centre
        const int FS = 480000, R = FS / 48000;
        std::normal_distribution<float> g(0, 1);
        std::vector<cf> buf((size_t)FS * 30);
        for (auto& v : buf) { v = cf(0.01f * g(rng), 0.01f * g(rng)); }
        auto infos = testInfos();
        const char* calls[] = { "G4ABC-9", "M0XYZ-7", "G7DEF", "2E0GHI-5", "GB3XX", "G0RPT" };
        const char* dests[] = { "APRS", "510UQR", "APRS", "APRS", "APRS", "APRS" };
        int i = 0;
        for (double t = 0.5; t < 28.5; t += 1.4, i++) {
            int k = i % 6;
            auto frame = buildFrame(calls[k], dests[k], { "WIDE1-1", "WIDE2-1" }, infos[k]);
            auto audio = afsk(frame, (i % 3 - 1) * 4.0f);
            // FM-modulate at 480 kHz: hold each audio sample for R output samples
            float peak = 0;
            for (float a : audio) { peak = std::max(peak, std::abs(a)); }
            double ph = 0;
            size_t start = (size_t)(t * FS);
            for (size_t j = 0; j < audio.size() * R && start + j < buf.size(); j++) {
                ph = std::fmod(ph + 2 * PI * 3000.0 * audio[j / R] / peak / FS, 2 * PI);
                buf[start + j] += std::polar(0.15f, (float)ph);
            }
        }
        std::string path = std::string(argv[2]) + "/aprs_test_144800000Hz.wav";
        bool ok = writeWav(path, buf, FS);
        printf("%s %s\n", ok ? "wrote" : "could not write", path.c_str());
        return ok ? 0 : 1;
    }

    testParsing();
    testDemod();
    test9600();
    if (failures) {
        printf("%d check(s) FAILED\n", failures);
        return 1;
    }
    printf("All checks passed\n");
    return 0;
}
