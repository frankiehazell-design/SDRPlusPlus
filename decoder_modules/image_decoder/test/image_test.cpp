// Standalone tests for the SSTV and weather fax decoders (no SDR++ needed).
// Build (VS x64 prompt, in decoder_modules/image_decoder):
//   cl /std:c++17 /O2 /EHsc /Isrc test\image_test.cpp src\img\img.cpp
// image_test --wav <folder> writes FM SSTV (Robot 36, 145.800 MHz) and USB weather fax recordings.
#include "img/img.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <string>

using namespace img;
static int failures = 0;
static std::mt19937 rng(42);

static void check(bool ok, const std::string& what) {
    printf("  %s %s\n", ok ? "ok  " : "FAIL", what.c_str());
    if (!ok) { failures++; }
}

// Colour bars on top, a grey ramp and a diagonal stripe below
static std::vector<uint8_t> testPicture(int W, int H) {
    static const uint8_t bars[8][3] = { { 255, 255, 255 }, { 255, 255, 0 }, { 0, 255, 255 }, { 0, 255, 0 },
                                        { 255, 0, 255 }, { 255, 0, 0 }, { 0, 0, 255 }, { 0, 0, 0 } };
    std::vector<uint8_t> p((size_t)W * H * 3);
    for (int y = 0; y < H; y++) {
        for (int x = 0; x < W; x++) {
            uint8_t* o = &p[((size_t)y * W + x) * 3];
            if (y < H / 2) {
                const uint8_t* b = bars[x * 8 / W];
                o[0] = b[0];
                o[1] = b[1];
                o[2] = b[2];
            }
            else {
                uint8_t v = (uint8_t)(x * 255 / (W - 1));
                bool stripe = std::abs((x - (y - H / 2) * W / H)) < W / 40;
                o[0] = o[1] = o[2] = stripe ? (uint8_t)(255 - v) : v;
            }
        }
    }
    return p;
}

static double mae(const std::vector<uint8_t>& a, const std::vector<uint8_t>& b) {
    if (a.size() != b.size() || a.empty()) { return 999; }
    double s = 0;
    for (size_t i = 0; i < a.size(); i++) { s += std::abs((int)a[i] - (int)b[i]); }
    return s / a.size();
}

static void addNoise(std::vector<cf>& x, double snrDb, double bwHz) {
    double nPow = 1.0 / pow(10.0, snrDb / 10.0) * (IQ_RATE / bwHz);
    std::normal_distribution<float> g(0.0f, (float)sqrt(nPow / 2));
    for (auto& v : x) { v += cf(g(rng), g(rng)); }
}

struct Chain {
    Frontend fe;
    FreqTracker tr;
    std::vector<cf> bb;
    std::vector<float> f;
    void run(const std::vector<cf>& iq, bool fm, const std::function<void(const float*, int)>& sink) {
        for (size_t i = 0; i < iq.size(); i += 4800) {
            bb.clear();
            f.clear();
            fe.process(&iq[i], (int)std::min<size_t>(4800, iq.size() - i), fm, bb);
            tr.process(bb.data(), (int)bb.size(), f);
            sink(f.data(), (int)f.size());
        }
    }
};

static void testSstv(const char* name, bool fm, double snrDb, double ppm, bool vis = true) {
    const SstvMode* m = nullptr;
    int idx = 0;
    for (size_t i = 0; i < sstvModes().size(); i++) {
        if (std::string(sstvModes()[i].name) == name) {
            m = &sstvModes()[i];
            idx = (int)i;
        }
    }
    auto pic = testPicture(m->width, m->height);
    auto iq = toIq(makeSstv(*m, pic, vis), fm, ppm);
    addNoise(iq, snrDb, fm ? 15000.0 : 3000.0);
    Sstv s;
    s.reset();
    std::string started;
    bool complete = false;
    s.onStart = [&](const SstvMode& mm) { started = mm.name; };
    s.onEnd = [&](bool c) { complete = c; };
    Chain ch;
    bool forced = false;
    ch.run(iq, fm, [&](const float* f, int n) {
        if (!vis && !forced) {
            s.forceStart(idx);
            forced = true;
        }
        s.process(f, n);
    });
    double e = mae(s.image, pic);
    // Forced start can lose the first line or two: compare from line 4
    if (!vis && s.image.size() == pic.size()) {
        size_t off = (size_t)4 * m->width * 3;
        e = mae(std::vector<uint8_t>(s.image.begin() + off, s.image.end()), std::vector<uint8_t>(pic.begin() + off, pic.end()));
    }
    char buf[200];
    snprintf(buf, sizeof(buf), "%-10s %s %4.0f dB %+5.0f ppm%s: mode \"%s\", %d lines, %s, error %.1f/255, measured slant %+.0f ppm", name,
             fm ? "FM " : "USB", snrDb, ppm, vis ? "" : " (no VIS)", started.c_str(), s.linesDone(), complete ? "complete" : "INCOMPLETE",
             e, s.slantPpm());
    double limit = snrDb >= 20 ? 8.0 : 20.0;   // most of what is left is noise: compare the 60 dB runs (about 2)
    check(started == name && complete && e < limit && (std::abs(s.slantPpm() + ppm) < 30 || !vis), buf);
}

static void testWefax(double snrDb, double ppmTx) {
    const int W = Wefax::WIDTH, H = 120;
    std::vector<uint8_t> pic((size_t)W * H);
    for (int y = 0; y < H; y++) {
        for (int x = 0; x < W; x++) {
            bool grid = (x % 200) < 6 || (y % 30) == 15 || (y % 30) == 16;
            bool coast = std::abs(x - (int)(900 + 400 * sin(y / 20.0))) < 40;
            pic[(size_t)y * W + x] = (x < W / 20) ? 255 : (grid || coast ? 0 : 255);
        }
    }
    auto iq = toIq(makeWefax(pic, H), false, ppmTx);
    addNoise(iq, snrDb, 3000.0);
    Wefax w;
    w.reset();
    w.ppm = -ppmTx;   // the user's slant setting: a transmitter running fast makes lines shorter
    bool started = false, ended = false;
    w.onStart = [&]() { started = true; };
    w.onEnd = [&](bool) { ended = true; };
    Chain ch;
    ch.run(iq, false, [&](const float* f, int n) { w.process(f, n); });
    int got = w.lines();
    double e = 999;
    if (got >= H - 2) {
        // Best match against the picture, allowing the start to be a line out
        for (int sh = -2; sh <= 2; sh++) {
            double s = 0;
            int n = 0;
            for (int y = 3; y < H - 3; y++) {
                int yy = y + sh;
                if (yy < 0 || yy >= got) { continue; }
                for (int x = 0; x < W; x++) {
                    s += std::abs((int)w.image[(size_t)yy * W + x] - (int)pic[(size_t)y * W + x]);
                    n++;
                }
            }
            e = std::min(e, s / std::max(n, 1));
        }
    }
    char buf[200];
    snprintf(buf, sizeof(buf), "WEFAX 120 LPM, %.0f dB, %+.0f ppm: start %s, stop %s, %d lines, phase %d px, error %.1f/255", snrDb, ppmTx,
             started ? "yes" : "NO", ended ? "yes" : "NO", got, w.phaseOffset(), e);
    int off = w.phaseOffset();
    bool phaseOk = off < 12 || off > W - 12;
    check(started && ended && got >= H - 2 && got <= H + 4 && phaseOk && e < 20.0, buf);
}

static void testNoise() {
    std::vector<cf> iq((size_t)(60 * IQ_RATE));
    addNoise(iq, -100, 3000.0);   // noise only (signal power irrelevant: there is none)
    for (auto& v : iq) { v *= 1e-3f; }
    for (bool fm : { false, true }) {
        Sstv s;
        s.reset();
        Wefax w;
        w.reset();
        int starts = 0;
        s.onStart = [&](const SstvMode&) { starts++; };
        w.onStart = [&]() { starts++; };
        Chain ch;
        ch.run(iq, fm, [&](const float* f, int n) {
            s.process(f, n);
            w.process(f, n);
        });
        check(starts == 0, std::string("60 s of noise (") + (fm ? "FM" : "USB") + "): " + std::to_string(starts) + " false starts");
    }
}

static bool writeWav(const std::string& path, const std::vector<cf>& iq) {
    FILE* f = fopen(path.c_str(), "wb");
    if (!f) { return false; }
    uint32_t sr = (uint32_t)IQ_RATE, dataBytes = (uint32_t)(iq.size() * 4);
    auto u32 = [&](uint32_t v) { fwrite(&v, 4, 1, f); };
    auto u16 = [&](uint16_t v) { fwrite(&v, 2, 1, f); };
    fwrite("RIFF", 1, 4, f); u32(36 + dataBytes); fwrite("WAVE", 1, 4, f);
    fwrite("fmt ", 1, 4, f); u32(16); u16(1); u16(2); u32(sr); u32(sr * 4); u16(4); u16(16);
    fwrite("data", 1, 4, f); u32(dataBytes);
    for (const auto& v : iq) {
        int16_t s[2] = { (int16_t)std::clamp(v.real() * 12000.0f, -32767.0f, 32767.0f), (int16_t)std::clamp(v.imag() * 12000.0f, -32767.0f, 32767.0f) };
        fwrite(s, 2, 2, f);
    }
    fclose(f);
    printf("wrote %s (%.0f s)\n", path.c_str(), iq.size() / IQ_RATE);
    return true;
}

int main(int argc, char** argv) {
    if (argc == 3 && strcmp(argv[1], "--wav") == 0) {
        const SstvMode* m = sstvModeByVis(8);   // Robot 36
        auto iq = toIq(makeSstv(*m, testPicture(m->width, m->height)), true, 0);
        addNoise(iq, 25, 15000.0);
        bool ok = writeWav(std::string(argv[2]) + "/sstv_test_145800000Hz.wav", iq);
        const int W = Wefax::WIDTH, H = 100;
        std::vector<uint8_t> pic((size_t)W * H);
        for (int y = 0; y < H; y++) {
            for (int x = 0; x < W; x++) { pic[(size_t)y * W + x] = ((x / 100 + y / 10) % 2) ? 230 : 30; }
        }
        auto wf = toIq(makeWefax(pic, H), false, 0);
        addNoise(wf, 20, 3000.0);
        ok = writeWav(std::string(argv[2]) + "/wefax_test_3289500Hz.wav", wf) && ok;
        return ok ? 0 : 1;
    }

    printf("SSTV\n");
    testSstv("Martin 1", false, 20, 0);
    testSstv("Martin 2", false, 15, 120);
    testSstv("Scottie 1", false, 20, -80);
    testSstv("Scottie 2", false, 15, 0);
    testSstv("Robot 36", false, 15, 60);
    testSstv("Robot 36", true, 15, 0);
    testSstv("PD 90", false, 15, 0);
    testSstv("PD 120", true, 12, 100);
    testSstv("Martin 1", false, 20, 0, false);
    printf("Weather fax\n");
    testWefax(20, 0);
    testWefax(10, 50);
    printf("Noise\n");
    testNoise();
    if (failures) {
        printf("\n%d check(s) FAILED\n", failures);
        return 1;
    }
    printf("\nAll checks passed\n");
    return 0;
}
