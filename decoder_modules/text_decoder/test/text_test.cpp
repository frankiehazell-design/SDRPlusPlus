// Standalone tests for the CW / RTTY / PSK31 decoders (no SDR++ needed).
// Build (VS x64 prompt, in decoder_modules/text_decoder):
//   cl /std:c++17 /O2 /EHsc /Isrc test\text_test.cpp src\text\text.cpp
// text_test --wav <folder> writes a 48 kS/s IQ recording with all three modes for SDR++'s File Source.
#include "text/text.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <string>

using namespace text;
static int failures = 0;
static std::mt19937 rng(1234);

static void check(bool ok, const char* fmt, const std::string& a = "", const std::string& b = "") {
    printf("  %s ", ok ? "ok  " : "FAIL");
    printf(fmt, a.c_str(), b.c_str());
    printf("\n");
    if (!ok) { failures++; }
}

// Noise for a given SNR in the given bandwidth (signal power taken as amp^2)
static void addNoise(std::vector<cf>& x, double amp, double snrDb, double bwHz) {
    double nPow = amp * amp / pow(10.0, snrDb / 10.0) * (FS / bwHz);
    std::normal_distribution<float> g(0.0f, (float)sqrt(nPow / 2));
    for (auto& v : x) { v += cf(g(rng), g(rng)); }
}

static std::string trim(std::string s) {
    while (!s.empty() && s.front() == ' ') { s.erase(s.begin()); }
    while (!s.empty() && (s.back() == ' ' || s.back() == '\n')) { s.pop_back(); }
    return s;
}

// Character error rate (edit distance / reference length)
static double cer(const std::string& ref, const std::string& got) {
    std::vector<std::vector<int>> d(ref.size() + 1, std::vector<int>(got.size() + 1));
    for (size_t i = 0; i <= ref.size(); i++) { d[i][0] = (int)i; }
    for (size_t j = 0; j <= got.size(); j++) { d[0][j] = (int)j; }
    for (size_t i = 1; i <= ref.size(); i++) {
        for (size_t j = 1; j <= got.size(); j++) {
            d[i][j] = std::min({ d[i - 1][j] + 1, d[i][j - 1] + 1, d[i - 1][j - 1] + (ref[i - 1] != got[j - 1]) });
        }
    }
    return ref.empty() ? 0 : (double)d[ref.size()][got.size()] / ref.size();
}

static std::string decode(int mode, const std::vector<cf>& x, Receiver* rxOut = nullptr, double baud = 45.45, double shift = 170,
                          bool reverse = false) {
    Receiver rx;
    rx.setMode(mode);
    rx.rtty.baud = baud;
    rx.rtty.shiftHz = shift;
    rx.rtty.reverse = reverse;
    rx.rtty.reset();
    std::string out;
    rx.onText = [&](const std::string& s) { out += s; };
    for (size_t i = 0; i < x.size(); i += 512) { rx.process(&x[i], (int)std::min<size_t>(512, x.size() - i)); }
    if (rxOut) {
        rxOut->toneHz = rx.toneHz;
        rxOut->snrDb = rx.snrDb;
    }
    return out;
}

static void testTables() {
    printf("Tables\n");
    bool ok = true;
    for (int i = 0; i < 128; i++) {
        std::string v = varicode(i);
        if (v.find("00") != std::string::npos || v.front() != '1' || v.back() != '1' || varicodeChar(v) != i) { ok = false; }
    }
    check(ok, "Varicode: 128 unique codes, none containing 00%s%s");
    ok = true;
    for (char c : std::string("ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789./?=")) { ok = ok && morseChar(morseCode(c)) == c; }
    check(ok, "Morse round trip%s%s");
    ok = true;
    for (char c : std::string("ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-?:().,/")) {
        bool f = false;
        int code = baudotCode(c, f);
        ok = ok && code >= 0 && baudotChar(code, f) == c;
    }
    check(ok, "Baudot round trip%s%s");
}

static void testCw() {
    printf("CW\n");
    const std::string msg = "CQ CQ DE G4ABC G4ABC K";
    for (double wpm : { 12.0, 20.0, 30.0 }) {
        auto x = makeCw(msg, wpm, 350.0, 0.1);
        addNoise(x, 0.1, 10.0, 500.0);
        Receiver r;
        std::string got = trim(decode(MODE_CW, x, &r));
        char lbl[64];
        snprintf(lbl, sizeof(lbl), "%.0f WPM at +350 Hz, 10 dB: ", wpm);
        double e = cer(msg, got);
        check(e <= 0.05 && std::abs(r.toneHz - 350) < 10, (std::string(lbl) + "\"%s\" (tone %s Hz)").c_str(), got,
              std::to_string((int)std::lround(r.toneHz)));
    }
    // Speed tracking within one transmission
    {
        auto a = makeCw("TEST TEST", 15, -400, 0.1), b = makeCw("FAST FAST", 28, -400, 0.1);
        a.insert(a.end(), b.begin(), b.end());
        addNoise(a, 0.1, 12.0, 500.0);
        std::string got = trim(decode(MODE_CW, a));
        check(cer("TEST TEST FAST FAST", got) <= 0.1, "15 then 28 WPM: \"%s\"%s", got);
    }
}

static void testRtty() {
    printf("RTTY\n");
    const std::string msg = "RYRYRY CQ CQ DE G4ABC 599 TU 73 ";
    struct Case { double baud, shift, centre; bool rev; const char* name; } cases[] = {
        { 45.45, 170, -200, false, "45.45 Bd / 170 Hz at -200 Hz" },
        { 50.0, 450, 300, false, "50 Bd / 450 Hz (weather) at +300 Hz" },
        { 45.45, 170, 600, true, "45.45 Bd / 170 Hz reversed" },
        { 75.0, 850, 0, false, "75 Bd / 850 Hz" },
    };
    for (const auto& c : cases) {
        auto x = makeRtty(msg, c.baud, c.shift, c.centre, 0.1, c.rev);
        addNoise(x, 0.1, 12.0, c.shift + 2 * c.baud);
        Receiver r;
        std::string got = trim(decode(MODE_RTTY, x, &r, c.baud, c.shift, c.rev));
        double e = cer(trim(msg), got);
        check(e <= 0.05, (std::string(c.name) + ", 12 dB: \"%s\"").c_str(), got);
    }
}

static void testPsk() {
    printf("PSK31\n");
    const std::string msg = "cq cq de G4ABC G4ABC pse k";
    for (double off : { 500.0, -730.3 }) {
        auto x = makePsk31(msg, off, 0.1);
        addNoise(x, 0.1, 10.0, 100.0);
        Receiver r;
        std::string got = trim(decode(MODE_PSK31, x, &r));
        char lbl[80];
        snprintf(lbl, sizeof(lbl), "carrier %+.1f Hz, 10 dB in 100 Hz: ", off);
        check(cer(msg, got) <= 0.05, (std::string(lbl) + "\"%s\"").c_str(), got);
    }
}

static void testSensitivity() {
    printf("Sensitivity (character error rate)\n");
    const std::string msg = "THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG 0123456789";
    std::string lower = msg;
    std::transform(lower.begin(), lower.end(), lower.begin(), ::tolower);
    for (double snr : { 9.0, 6.0, 3.0 }) {
        auto c = makeCw(msg, 20, 200, 0.1);
        addNoise(c, 0.1, snr, 500.0);
        auto r = makeRtty(msg + " ", 45.45, 170, 200, 0.1);
        addNoise(r, 0.1, snr, 260.0);
        auto p = makePsk31(lower, 200, 0.1);
        addNoise(p, 0.1, snr, 100.0);
        printf("    %4.0f dB: CW %5.1f%%  RTTY %5.1f%%  PSK31 %5.1f%%\n", snr, 100 * cer(msg, trim(decode(MODE_CW, c))),
               100 * cer(msg, trim(decode(MODE_RTTY, r))), 100 * cer(lower, trim(decode(MODE_PSK31, p))));
    }
}

static void testNoise() {
    printf("Noise only\n");
    for (int m = 0; m < MODE_COUNT; m++) {
        std::vector<cf> x(8000 * 20);
        addNoise(x, 0.1, 0.0, FS);
        std::string got = decode(m, x);
        int printable = 0;
        for (char ch : got) { printable += ch != ' ' && ch != '\n'; }
        char lbl[64];
        snprintf(lbl, sizeof(lbl), "%s: %d characters from 20 s of noise", modeName(m), printable);
        check(printable <= 3, (std::string(lbl) + "%s%s").c_str());
    }
}

// 48 kS/s recording: CW at -9 kHz, RTTY at -2 kHz, PSK31 at +6 kHz (around 14.080 MHz)
static int writeWav(const std::string& folder) {
    const int UP = 6;
    std::vector<cf> mix;
    auto put = [&](std::vector<cf> x, double offHz) {
        // Upsample by 6 (zero stuffing + windowed-sinc low-pass), then shift
        const int taps = 121;
        std::vector<double> h(taps);
        for (int i = 0; i < taps; i++) {
            double t = i - (taps - 1) / 2.0;
            double s = t == 0 ? 1.0 : sin(3.14159265 * t / UP) / (3.14159265 * t / UP);
            h[i] = s * (0.54 - 0.46 * cos(2 * 3.14159265 * i / (taps - 1)));
        }
        size_t n = x.size() * UP;
        if (mix.size() < n) { mix.resize(n, cf(0, 0)); }
        double ph = 0, w = 2 * 3.14159265 * offHz / 48000.0;
        for (size_t o = 0; o < n; o++) {
            cf acc(0, 0);
            for (int k = 0; k < taps; k++) {
                long long j = (long long)o - k;
                if (j < 0 || j % UP) { continue; }
                size_t src = (size_t)(j / UP);
                if (src < x.size()) { acc += x[src] * (float)h[k]; }
            }
            mix[o] += acc * cf((float)cos(ph), (float)sin(ph));
            ph += w;
        }
    };
    std::string text = "CQ CQ CQ DE G4ABC G4ABC G4ABC PSE K ";
    std::string cw, rt, ps;
    for (int i = 0; i < 4; i++) {
        cw += text;
        rt += "RYRYRY " + text;
        ps += "cq cq de G4ABC weather here is sunny 18C pse k\n";
    }
    put(makeCw(cw, 18, 0, 0.1), -9000);
    put(makeRtty(rt, 45.45, 170, 0, 0.1), -2000);
    put(makePsk31(ps, 0, 0.1), 6000);
    std::normal_distribution<float> g(0.0f, 0.004f);
    for (auto& v : mix) { v += cf(g(rng), g(rng)); }

    std::string path = folder + "/text_test_14080000Hz.wav";
    FILE* f = fopen(path.c_str(), "wb");
    if (!f) {
        printf("could not write %s\n", path.c_str());
        return 1;
    }
    uint32_t sr = 48000, dataBytes = (uint32_t)(mix.size() * 4);
    auto u32 = [&](uint32_t v) { fwrite(&v, 4, 1, f); };
    auto u16 = [&](uint16_t v) { fwrite(&v, 2, 1, f); };
    fwrite("RIFF", 1, 4, f); u32(36 + dataBytes); fwrite("WAVE", 1, 4, f);
    fwrite("fmt ", 1, 4, f); u32(16); u16(1); u16(2); u32(sr); u32(sr * 4); u16(4); u16(16);
    fwrite("data", 1, 4, f); u32(dataBytes);
    for (const auto& v : mix) {
        int16_t s[2] = { (int16_t)std::clamp(v.real() * 120000.0f, -32767.0f, 32767.0f), (int16_t)std::clamp(v.imag() * 120000.0f, -32767.0f, 32767.0f) };
        fwrite(s, 2, 2, f);
    }
    fclose(f);
    printf("wrote %s (%.0f s)\n", path.c_str(), mix.size() / 48000.0);
    return 0;
}

int main(int argc, char** argv) {
    if (argc == 3 && strcmp(argv[1], "--wav") == 0) { return writeWav(argv[2]); }
    testTables();
    testCw();
    testRtty();
    testPsk();
    testSensitivity();
    testNoise();
    if (failures) {
        printf("\n%d check(s) FAILED\n", failures);
        return 1;
    }
    printf("\nAll checks passed\n");
    return 0;
}
