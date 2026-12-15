// Tests for the NOAA APT decoder: synthetic APT (real line layout) through AM and FM, decoded back to pixels.
#include "apt/apt.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <string>

using namespace apt;
typedef std::complex<float> cf;
static const double PI = 3.14159265358979323846;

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

static std::mt19937 rng(5);

// A cloud-like test scene: smooth bands and blobs, different in the visible (A) and infrared (B) channels
static float scene(int ch, int x, int y) {
    double u = x / 909.0, v = y / 400.0;
    double s = 0.5 + 0.22 * std::sin(6 * u + 2 * v) + 0.15 * std::sin(17 * u * v + 3 * v) + 0.1 * std::cos(23 * u - 11 * v);
    double land = (std::sin(4 * u + 1) + std::cos(5 * v)) > 0.6 ? 0.15 : 0.0;
    s = ch == 0 ? s * 0.8 + land : 1.0 - s * 0.85;
    return (float)std::clamp(s, 0.02, 0.98);
}

// Telemetry wedge value for line y: frames start 37 lines into the recording; channel A is AVHRR 2, channel B is 4
static const int TELEM_PHASE = 37;
static float wedgeValue(int y, int ch) {
    int w = (((y - TELEM_PHASE) % 128 + 128) % 128) / 8;
    if (w < 8) { return (w + 1) / 8.0f; }
    if (w == 8) { return 0.0f; }
    if (w < 15) { return 0.4f + 0.03f * (w - 9); }   // thermistors, back scan
    return ch == 0 ? 2 / 8.0f : 4 / 8.0f;            // channel ID
}

static std::vector<float> makeLine(int y) {
    std::vector<float> l(LINE_PX, 0.0f);
    for (int i = 0; i < 39; i++) { l[i] = (float)syncA()[i] * 0.95f; }
    for (int i = 39; i < 86; i++) { l[i] = (y % 120) < 2 ? 0.95f : 0.05f; }   // minute markers
    for (int x = 0; x < CH_WIDTH; x++) { l[CH_A_START + x] = scene(0, x, y); }
    for (int i = 995; i < 1040; i++) { l[i] = wedgeValue(y, 0); }   // telemetry wedges
    for (int i = 0; i < 39; i++) { l[1040 + i] = (float)syncB()[i] * 0.95f; }
    for (int i = 1079; i < 1126; i++) { l[i] = (y % 120) < 2 ? 0.05f : 0.95f; }
    for (int x = 0; x < CH_WIDTH; x++) { l[CH_B_START + x] = scene(1, x, y); }
    for (int i = 2035; i < 2080; i++) { l[i] = wedgeValue(y, 1); }
    return l;
}

// AM on the 2400 Hz subcarrier at `rate`; pixelScale > 1 simulates a fast transmitter clock / Doppler
static std::vector<float> aptAudio(int lines, double rate, double pixelScale = 1.0, int startPx = 700) {
    std::vector<float> out;
    double t = 0, pxPos = -startPx;
    std::vector<std::vector<float>> L;
    for (int y = 0; y < lines; y++) { L.push_back(makeLine(y)); }
    while (true) {
        int p = (int)std::floor(pxPos);
        if (p >= lines * LINE_PX) { break; }
        float v = p < 0 ? 0.3f : L[p / LINE_PX][p % LINE_PX];
        out.push_back((float)((0.08 + 0.87 * v) * std::sin(2 * PI * SUBCARRIER * t)));
        t += 1.0 / rate;
        pxPos += PIXEL_RATE * pixelScale / rate;
    }
    return out;
}

static std::vector<cf> fmModulate(const std::vector<float>& audio, double snrDb) {
    // Audio is at 48 kHz; +-17 kHz deviation for full scale
    std::vector<cf> iq(audio.size());
    double ph = 0;
    for (size_t i = 0; i < audio.size(); i++) {
        ph += 2 * PI * 17000.0 * audio[i] / IQ_RATE;
        iq[i] = cf((float)std::cos(ph), (float)std::sin(ph));
    }
    std::normal_distribution<float> g(0.0f, 1.0f);
    float sigma = (float)std::sqrt(std::pow(10.0, -snrDb / 10.0) * (IQ_RATE / 40000.0) / 2.0);
    for (auto& v : iq) { v += cf(g(rng) * sigma, g(rng) * sigma); }
    return iq;
}

struct Decoded {
    std::vector<std::vector<float>> lines;
    std::vector<float> quality;
};

static Decoded decodeIq(const std::vector<cf>& iq) {
    Receiver rx;
    Decoded d;
    rx.sync.onLine = [&](const std::vector<float>& l, float q) {
        d.lines.push_back(l);
        d.quality.push_back(q);
    };
    for (size_t i = 0; i < iq.size(); i += 4800) { rx.process(&iq[i], (int)std::min<size_t>(4800, iq.size() - i)); }
    return d;
}

// Correlation between decoded channel A/B and the scene, after matching each decoded line to its source line
static double fidelity(const Decoded& d, int& matchedLines) {
    double best = 0;
    matchedLines = 0;
    double sum = 0;
    int n = 0;
    for (const auto& l : d.lines) {
        // Identify which source line this is from the minute marker period and content: try all and keep the best
        double lineBest = -1;
        for (int y = 0; y < 400; y++) {
            double sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0;
            int m = 0;
            for (int x = 0; x < CH_WIDTH; x += 7) {
                for (int ch = 0; ch < 2; ch++) {
                    double a = l[(ch ? CH_B_START : CH_A_START) + x], b = scene(ch, x, y);
                    sx += a; sy += b; sxx += a * a; syy += b * b; sxy += a * b;
                    m++;
                }
            }
            double c = (sxy - sx * sy / m) / std::sqrt((sxx - sx * sx / m) * (syy - sy * sy / m) + 1e-12);
            lineBest = std::max(lineBest, c);
        }
        if (lineBest > 0.9) { matchedLines++; }
        sum += lineBest;
        n++;
    }
    best = n ? sum / n : 0;
    return best;
}

static void testSyncPatterns() {
    int ones = 0;
    for (int v : syncA()) { ones += v; }
    CHECK(syncA().size() == 39 && ones == 14, "sync A");
    ones = 0;
    for (int v : syncB()) { ones += v; }
    CHECK(syncB().size() == 39 && ones == 21, "sync B");
}

static void testIq(double snrDb, double scale, const char* label, int minMatched) {
    auto audio = aptAudio(60, IQ_RATE, scale);
    auto iq = fmModulate(audio, snrDb);
    auto d = decodeIq(iq);
    int matched = 0;
    double fid = fidelity(d, matched);
    // Sync B must sit 1040 pixels after sync A in every good line
    int syncBOk = 0;
    for (const auto& l : d.lines) {
        float hi = 0, lo = 0;
        for (int i = 0; i < 39; i++) { (syncB()[i] ? hi : lo) += l[1040 + i]; }
        if (hi / 21 > lo / 18 * 1.5f) { syncBOk++; }
    }
    printf("  %-26s %2zu lines, %d match the scene (r > 0.9), mean r %.3f, sync B aligned in %d\n", label, d.lines.size(), matched, fid, syncBOk);
    CHECK(matched >= minMatched, "%s: %d lines matched", label, matched);
    CHECK(syncBOk >= minMatched, "%s: sync B in %d lines", label, syncBOk);
}

static void testAudioWav() {
    const double R = 11025;
    auto audio = aptAudio(40, R);
    std::string path = "apt_test_audio_tmp.wav";
    FILE* f = fopen(path.c_str(), "wb");
    uint32_t bytes = (uint32_t)audio.size() * 2;
    auto u32 = [&](uint32_t v) { fwrite(&v, 4, 1, f); };
    auto u16 = [&](uint16_t v) { fwrite(&v, 2, 1, f); };
    fwrite("RIFF", 1, 4, f); u32(36 + bytes); fwrite("WAVE", 1, 4, f);
    fwrite("fmt ", 1, 4, f); u32(16); u16(1); u16(1); u32((uint32_t)R); u32((uint32_t)R * 2); u16(2); u16(16);
    fwrite("data", 1, 4, f); u32(bytes);
    for (float a : audio) {
        int16_t s = (int16_t)std::clamp(a * 30000.0f, -32767.0f, 32767.0f);
        fwrite(&s, 2, 1, f);
    }
    fclose(f);
    Decoded d;
    std::string err;
    bool ok = decodeAudioWav(path, [&](const std::vector<float>& l, float q) { d.lines.push_back(l); d.quality.push_back(q); }, err);
    remove(path.c_str());
    int matched = 0;
    double fid = fidelity(d, matched);
    printf("  audio WAV at 11025 Hz:     %2zu lines, %d match, mean r %.3f\n", d.lines.size(), matched, fid);
    CHECK(ok, "audio wav: %s", err.c_str());
    CHECK(matched >= 36, "audio wav lines matched %d", matched);
}

static void testTelemetry() {
    // Lines straight from the scene with a non-linear, offset detector response
    std::vector<std::vector<float>> lines;
    for (int y = 0; y < 400; y++) {
        auto l = makeLine(y);
        for (auto& v : l) { v = 0.12f + 0.7f * v + 0.1f * v * v; }
        lines.push_back(l);
    }
    Telemetry t = analyseTelemetry(lines);
    CHECK(t.valid && t.phase == TELEM_PHASE + 0 && t.frames >= 2, "telemetry frame: valid %d phase %d frames %d score %.3f", t.valid, t.phase, t.frames, t.score);
    CHECK(t.channelId[0] == 2 && t.channelId[1] == 4, "channel IDs %d %d", t.channelId[0], t.channelId[1]);
    double err = 0;
    int n = 0;
    for (int y = 0; y < 400; y += 7) {
        for (int x = 0; x < CH_WIDTH; x += 13) {
            err = std::max(err, (double)std::fabs(calibrated(t, 0, lines[y][CH_A_START + x]) - scene(0, x, y)));
            err = std::max(err, (double)std::fabs(calibrated(t, 1, lines[y][CH_B_START + x]) - scene(1, x, y)));
            n++;
        }
    }
    printf("  direct: phase %d, %d frames, score %.4f, channels %s / %s, max calibration error %.4f\n", t.phase, t.frames, t.score,
           channelName(t.channelId[0]), channelName(t.channelId[1]), err);
    CHECK(err < 0.01, "calibration error %.4f", err);

    // Through the radio path: 300 lines at 20 dB
    auto audio = aptAudio(300, IQ_RATE);
    Decoded d = decodeIq(fmModulate(audio, 20));
    Telemetry t2 = analyseTelemetry(d.lines);
    CHECK(t2.valid && t2.channelId[0] == 2 && t2.channelId[1] == 4, "radio path telemetry: valid %d ids %d %d", t2.valid, t2.channelId[0], t2.channelId[1]);
    // Decoded line i is scene line i + k for some small k: find k, then measure the calibrated error
    double bestErr = 1e9;
    for (int k = -2; k <= 6 && t2.valid; k++) {
        double e = 0;
        int m = 0;
        for (size_t i = 10; i + 10 < d.lines.size(); i += 5) {
            int y = (int)i + k;
            if (y < 0 || y >= 300) { continue; }
            for (int x = 20; x < CH_WIDTH - 20; x += 17) {
                e += std::fabs(calibrated(t2, 0, d.lines[i][CH_A_START + x]) - scene(0, x, y));
                m++;
            }
        }
        if (m) { bestErr = std::min(bestErr, e / m); }
    }
    printf("  radio path: %zu lines, phase %d, score %.4f, mean calibrated error %.4f\n", d.lines.size(), t2.phase, t2.score, bestErr);
    CHECK(bestErr < 0.04, "radio path calibrated error %.4f", bestErr);

    // No telemetry in noise-only lines
    std::vector<std::vector<float>> junk;
    std::uniform_real_distribution<float> u(0, 1);
    for (int y = 0; y < 300; y++) {
        std::vector<float> l(LINE_PX);
        for (auto& v : l) { v = u(rng); }
        junk.push_back(l);
    }
    CHECK(!analyseTelemetry(junk).valid, "telemetry found in noise");
    uint8_t rgb[3];
    falseColour(0.05f, 0.2f, rgb);
    CHECK(rgb[2] > rgb[0] && rgb[2] > rgb[1], "sea is blue");
    falseColour(0.8f, 0.85f, rgb);
    CHECK(rgb[0] > 200 && rgb[1] > 200 && rgb[2] > 200, "cold bright cloud is white");
}

static void testNoise() {
    std::vector<float> silence(48000 * 20, 0.0f);
    auto iq = fmModulate(silence, -20);   // noise only
    auto d = decodeIq(iq);
    CHECK(d.lines.empty(), "noise produced %zu lines", d.lines.size());
}

static void testPng() {
    std::vector<uint8_t> px(37 * 11);
    for (size_t i = 0; i < px.size(); i++) { px[i] = (uint8_t)(i * 7); }
    CHECK(writePngGrey("apt_test_tmp.png", px, 37, 11), "png write");
    FILE* f = fopen("apt_test_tmp.png", "rb");
    uint8_t sig[8] = {};
    if (f) {
        fread(sig, 1, 8, f);
        fclose(f);
    }
    remove("apt_test_tmp.png");
    CHECK(sig[0] == 0x89 && sig[1] == 'P', "png signature");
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
        // 3 minutes of APT (360 lines) at 137.100 MHz, 96 kHz complex, signal at the centre
        auto audio = aptAudio(360, IQ_RATE, 1.0002);
        auto iq = fmModulate(audio, 22);
        std::vector<cf> out;
        out.reserve(iq.size() * 2);
        for (size_t i = 0; i + 1 < iq.size(); i++) {
            out.push_back(iq[i] * 0.5f);
            out.push_back((iq[i] + iq[i + 1]) * 0.25f);
        }
        std::string path = std::string(argv[2]) + "/apt_test_137100000Hz.wav";
        bool ok = writeWav(path, out, 96000);
        printf("%s %s\n", ok ? "wrote" : "could not write", path.c_str());
        return ok ? 0 : 1;
    }
    printf("sync patterns\n");
    testSyncPatterns();
    printf("IQ decoding\n");
    testIq(25, 1.0, "clean (25 dB)", 55);
    testIq(25, 1.0005, "+500 ppm clock / Doppler", 55);
    testIq(25, 0.9995, "-500 ppm", 55);
    testIq(14, 1.0, "14 dB", 50);
    testIq(10, 1.0, "10 dB (FM threshold)", 30);
    printf("audio WAV\n");
    testAudioWav();
    printf("noise\n");
    printf("telemetry\n");
    testTelemetry();
    testNoise();
    printf("png\n");
    testPng();
    printf(failures ? "%d FAILED\n" : "all passed\n", failures);
    return failures ? 1 : 0;
}
