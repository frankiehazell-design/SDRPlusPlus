// Standalone tests for the signal identifier core (no SDR++ needed).
// Build (from a VS x64 developer prompt, in misc_modules/signal_identifier):
//   cl /std:c++17 /O2 /EHsc /Isrc test\sigid_test.cpp src\sigid\*.cpp
#include "sigid/sigid.h"
#include <cstdio>
#include <functional>
#include <random>
#include <string>

using namespace sigid;

static int failures = 0;
static std::mt19937 rng(12345);

static double gauss() {
    static std::normal_distribution<double> g(0.0, 1.0);
    return g(rng);
}
static int randInt(int n) { return std::uniform_int_distribution<int>(0, n - 1)(rng); }

// Linear interpolation of a low-rate real sequence at time t (seconds)
static double sampleAt(const std::vector<double>& v, double rate, double t) {
    double p = t * rate;
    size_t i = (size_t)p;
    if (i + 1 >= v.size()) { return v.back(); }
    double fr = p - i;
    return v[i] * (1 - fr) + v[i + 1] * fr;
}

// Band-limited noise "speech" with a syllable-like envelope, RMS ~0.35.
// Made at 96 kHz so linear interpolation up to the scene rate leaves no
// artefacts inside the channel (interpolation kinks repeat at the audio rate).
static const double AUDIO_RATE = 96000.0;
static std::vector<double> speechAudio(double dur) {
    double fa = AUDIO_RATE;
    size_t n = (size_t)(dur * fa) + 2;
    std::vector<double> a(n);
    double lp = 0.0, lp2 = 0.0, hp = 0.0, prev = 0.0;
    double aLp = 1.0 - std::exp(-2 * PI * 3000.0 / fa);
    double aHp = std::exp(-2 * PI * 300.0 / fa);
    for (size_t i = 0; i < n; i++) {
        double w = gauss();
        lp += aLp * (w - lp);          // ~3 kHz low-pass (2 poles)
        lp2 += aLp * (lp - lp2);
        hp = aHp * (hp + lp2 - prev);  // ~300 Hz high-pass
        prev = lp2;
        double env = 0.6 + 0.4 * std::sin(2 * PI * 4.0 * i / fa);
        a[i] = hp * env;
    }
    double s2 = 0;
    for (double v : a) { s2 += v * v; }
    double k = 0.35 / std::sqrt(s2 / n);
    for (double& v : a) { v *= k; }
    return a;
}

// Root-raised-cosine taps
static std::vector<double> rrc(int sps, double beta, int spanSym) {
    int n = sps * spanSym + 1;
    std::vector<double> h(n);
    double sum = 0;
    for (int i = 0; i < n; i++) {
        double t = (i - (n - 1) / 2.0) / sps;
        double v;
        if (std::abs(t) < 1e-9) { v = 1 - beta + 4 * beta / PI; }
        else if (std::abs(std::abs(4 * beta * t) - 1) < 1e-9) {
            v = beta / std::sqrt(2) * ((1 + 2 / PI) * std::sin(PI / (4 * beta)) + (1 - 2 / PI) * std::cos(PI / (4 * beta)));
        }
        else {
            v = (std::sin(PI * t * (1 - beta)) + 4 * beta * t * std::cos(PI * t * (1 + beta))) / (PI * t * (1 - 16 * beta * beta * t * t));
        }
        h[i] = v;
        sum += v * v;
    }
    for (double& v : h) { v /= std::sqrt(sum); }
    return h;
}

struct Scene {
    double fs = 2e6;
    double center;
    double dur = 0.15;
    std::vector<cf> x;
    Scene(double center, double duration = 0.15) : center(center), dur(duration) { x.assign((size_t)(fs * dur), cf(0, 0)); }

    // Add a complex baseband generator g(t) -> cf at absolute frequency f
    void add(double f, const std::function<cf(double)>& g) {
        double off = f - center;
        for (size_t i = 0; i < x.size(); i++) {
            double t = i / fs;
            double ph = 2 * PI * off * t;
            x[i] += g(t) * cf((float)std::cos(ph), (float)std::sin(ph));
        }
    }

    void noise(double sigma) {
        for (auto& s : x) { s += cf((float)(sigma * gauss()), (float)(sigma * gauss())); }
    }
};

// FM from an instantaneous-frequency function (Hz), integrated at the scene rate
static void addFm(Scene& s, double f, double amp, const std::function<double(double)>& freqHz) {
    double phase = 0.0;
    double off = f - s.center;
    double p0 = 2 * PI * (rng() % 1000) / 1000.0;
    for (size_t i = 0; i < s.x.size(); i++) {
        double t = i / s.fs;
        phase += 2 * PI * (off + freqHz(t)) / s.fs;
        s.x[i] += cf((float)(amp * std::cos(phase + p0)), (float)(amp * std::sin(phase + p0)));
    }
}

static void addAmVoice(Scene& s, double f, double amp) {
    auto a = speechAudio(s.dur);
    s.add(f, [&](double t) { return cf((float)(amp * (1.0 + 0.8 * sampleAt(a, AUDIO_RATE, t))), 0.0f); });
}

static void addNfmVoice(Scene& s, double f, double amp) {
    auto a = speechAudio(s.dur);
    addFm(s, f, amp, [&](double t) { return 2500.0 / 0.35 * 0.5 * sampleAt(a, AUDIO_RATE, t); });
}

static void addCarrier(Scene& s, double f, double amp) {
    s.add(f, [&](double) { return cf((float)amp, 0.0f); });
}

static void addAcars(Scene& s, double f, double amp) {
    // MSK audio: 1800 Hz subcarrier, phase steps +-90 deg per 2400 bps bit
    size_t nbits = (size_t)(s.dur * 2400) + 2;
    std::vector<double> theta(nbits + 1, 0.0);
    for (size_t k = 0; k < nbits; k++) { theta[k + 1] = theta[k] + (randInt(2) ? PI / 2 : -PI / 2); }
    s.add(f, [&](double t) {
        double bt = t * 2400.0;
        size_t k = (size_t)bt;
        double th = theta[k] + (bt - k) * (theta[k + 1] - theta[k]);
        double audio = std::cos(2 * PI * 1800.0 * t + th);
        return cf((float)(amp * (1.0 + 0.6 * audio)), 0.0f);
    });
}

static void addTetra(Scene& s, double f, double amp) {
    // pi/4-DQPSK, 18 ksym/s, RRC 0.35, built at 8 samples/symbol then interpolated
    int sps = 8;
    double rate = 18000.0 * sps;
    size_t nsym = (size_t)(s.dur * 18000) + 20;
    auto h = rrc(sps, 0.35, 8);
    std::vector<cf> up(nsym * sps, cf(0, 0));
    double ph = 0.0;
    const double steps[4] = { PI / 4, 3 * PI / 4, -PI / 4, -3 * PI / 4 };
    for (size_t k = 0; k < nsym; k++) {
        ph += steps[randInt(4)];
        up[k * sps] = cf((float)std::cos(ph), (float)std::sin(ph));
    }
    std::vector<double> re(up.size()), im(up.size());
    for (size_t i = 0; i < up.size(); i++) {
        cf acc(0, 0);
        for (size_t j = 0; j < h.size() && j <= i; j++) { acc += (float)h[j] * up[i - j]; }
        re[i] = acc.real() * sps;
        im[i] = acc.imag() * sps;
    }
    s.add(f, [&](double t) { return cf((float)(amp * sampleAt(re, rate, t)), (float)(amp * sampleAt(im, rate, t))); });
}

// Smoothed NRZ frequency for FSK: each symbol's deviation, low-pass filtered
static std::vector<double> fskFreqs(double baud, int sps, size_t nsym, const std::function<double()>& pick, double smoothSym) {
    std::vector<double> v(nsym * sps);
    for (size_t k = 0; k < nsym; k++) {
        double d = pick();
        for (int i = 0; i < sps; i++) { v[k * sps + i] = d; }
    }
    // Gaussian-ish smoothing with repeated one-pole passes
    double a = 1.0 / (smoothSym * sps);
    for (int pass = 0; pass < 3; pass++) {
        double y = v[0];
        for (auto& s : v) { y += a * (s - y); s = y; }
    }
    return v;
}

static void addDmr(Scene& s, double f, double amp) {
    const double dev[4] = { -1944, -648, 648, 1944 };
    int sps = 10;
    auto v = fskFreqs(4800, sps, (size_t)(s.dur * 4800) + 4, [&]() { return dev[randInt(4)]; }, 0.15);
    addFm(s, f, amp, [&](double t) { return sampleAt(v, 4800.0 * sps, t); });
}

static void addPocsag(Scene& s, double f, double amp) {
    int sps = 20;
    auto v = fskFreqs(1200, sps, (size_t)(s.dur * 1200) + 4, [&]() { return randInt(2) ? 4500.0 : -4500.0; }, 0.1);
    addFm(s, f, amp, [&](double t) { return sampleAt(v, 1200.0 * sps, t); });
}

static void addAis(Scene& s, double f, double amp) {
    // GMSK, BT = 0.4, h = 0.5 (+-2400 Hz): NRZ through a Gaussian filter
    int sps = 16;
    size_t nsym = (size_t)(s.dur * 9600) + 8;
    std::vector<double> nrz(nsym * sps);
    for (size_t k = 0; k < nsym; k++) {
        double d = randInt(2) ? 2400.0 : -2400.0;
        for (int i = 0; i < sps; i++) { nrz[k * sps + i] = d; }
    }
    double sigma = std::sqrt(std::log(2.0)) / (2 * PI * 0.4) * sps; // in samples
    int half = (int)std::ceil(3 * sigma);
    std::vector<double> g(2 * half + 1);
    double gs = 0;
    for (int i = -half; i <= half; i++) { g[i + half] = std::exp(-0.5 * i * i / (sigma * sigma)); gs += g[i + half]; }
    std::vector<double> v(nrz.size(), 0.0);
    for (size_t i = 0; i < nrz.size(); i++) {
        double acc = 0;
        for (int j = -half; j <= half; j++) {
            long k = (long)i + j;
            if (k >= 0 && k < (long)nrz.size()) { acc += g[j + half] * nrz[k]; }
        }
        v[i] = acc / gs;
    }
    addFm(s, f, amp, [&](double t) { return sampleAt(v, 9600.0 * sps, t); });
}

static void addWfmStereo(Scene& s, double f, double amp) {
    auto l = speechAudio(s.dur), r = speechAudio(s.dur);
    addFm(s, f, amp, [&](double t) {
        double L = sampleAt(l, AUDIO_RATE, t), R = sampleAt(r, AUDIO_RATE, t);
        double comp = 0.45 * (L + R) + 0.1 * std::cos(2 * PI * 19000 * t) + 0.45 * (L - R) * std::cos(2 * PI * 38000 * t);
        return 75000.0 * comp;
    });
}

struct Expect {
    double freq;
    std::string label;
};

static void printSignals(Analyzer& a) {
    for (const auto& s : a.signals()) {
        printf("    %10.4f MHz  bw %7.1f kHz  snr %5.1f  %-24s %-34s conf %.2f | cv %.2f/%.2f car %.2f rs %7.1f (%4.1f dB %s) lv %d pi4 %+.2f acars %d pilot %d\n",
               s.freqHz / 1e6, s.bandwidthHz / 1e3, s.snrDb, s.cls.label.c_str(), s.cls.details.c_str(), s.cls.confidence,
               s.feat.envelopeCv, s.feat.envelopeCvNoise, s.feat.carrierRatio, s.feat.symbolRate, s.feat.symbolLineDb,
               s.feat.symbolLineFromEnvelope ? "env" : "fm", s.feat.fskLevels, s.feat.pi4Metric, s.feat.acarsTones, s.feat.stereoPilot);
    }
}

static void runScene(const char* name, double center, const std::function<void(Scene&)>& build,
                     const std::vector<Expect>& expect, int passes = 3) {
    printf("%s\n", name);
    Analyzer an;
    for (int p = 0; p < passes; p++) {
        Scene s(center);
        build(s);
        s.noise(0.01);
        an.analyze(s.x.data(), s.x.size(), s.fs, s.center);
    }
    printSignals(an);
    auto sigs = an.signals();
    for (const auto& e : expect) {
        const TrackedSignal* best = nullptr;
        for (const auto& s : sigs) {
            if (!best || std::abs(s.freqHz - e.freq) < std::abs(best->freqHz - e.freq)) { best = &s; }
        }
        bool ok = best && std::abs(best->freqHz - e.freq) < 5000.0 && best->cls.label == e.label;
        printf("  %s %.4f MHz: expected %-22s got %s\n", ok ? "ok  " : "FAIL", e.freq / 1e6, e.label.c_str(),
               best ? best->cls.label.c_str() : "(nothing)");
        if (!ok) { failures++; }
    }
}

// Write a 16-bit stereo IQ WAV that SDR++'s File Source can play
static bool writeWav(const std::string& path, const Scene& s) {
    FILE* f = fopen(path.c_str(), "wb");
    if (!f) { return false; }
    uint32_t sr = (uint32_t)s.fs;
    uint32_t dataBytes = (uint32_t)(s.x.size() * 4);
    auto u32 = [&](uint32_t v) { fwrite(&v, 4, 1, f); };
    auto u16 = [&](uint16_t v) { fwrite(&v, 2, 1, f); };
    fwrite("RIFF", 1, 4, f); u32(36 + dataBytes); fwrite("WAVE", 1, 4, f);
    fwrite("fmt ", 1, 4, f); u32(16); u16(1); u16(2); u32(sr); u32(sr * 4); u16(4); u16(16);
    fwrite("data", 1, 4, f); u32(dataBytes);
    std::vector<int16_t> buf;
    buf.reserve(s.x.size() * 2);
    for (const auto& v : s.x) {
        buf.push_back((int16_t)std::clamp(v.real() * 60000.0f, -32767.0f, 32767.0f));
        buf.push_back((int16_t)std::clamp(v.imag() * 60000.0f, -32767.0f, 32767.0f));
    }
    fwrite(buf.data(), 2, buf.size(), f);
    fclose(f);
    return true;
}

int main(int argc, char** argv) {
    // sigid_test --wav <folder>: write a UHF test scene for SDR++'s File Source
    if (argc == 3 && std::string(argv[1]) == "--wav") {
        Scene s(390.0e6, 2.0);
        addTetra(s, 390.2125e6, 0.05);
        addDmr(s, 389.600e6, 0.05);
        addPocsag(s, 390.600e6, 0.05);
        addNfmVoice(s, 389.900e6, 0.04);
        s.noise(0.01);
        std::string path = std::string(argv[2]) + "/sigid_uhf_scene_390000000Hz.wav";
        bool ok = writeWav(path, s);
        printf("%s %s\n", ok ? "wrote" : "could not write", path.c_str());
        return ok ? 0 : 1;
    }

    runScene("Airband scene (131 MHz)", 131.0e6, [](Scene& s) {
        addAcars(s, 131.525e6, 0.05);
        addAmVoice(s, 130.500e6, 0.05);
        addCarrier(s, 131.300e6, 0.03);
        addNfmVoice(s, 130.800e6, 0.04);
    }, { { 131.525e6, "ACARS" }, { 130.500e6, "AM voice" }, { 131.300e6, "Carrier / CW" }, { 130.800e6, "NFM voice" } });

    runScene("UHF scene (390 MHz)", 390.0e6, [](Scene& s) {
        addTetra(s, 390.2125e6, 0.05);
        addDmr(s, 389.600e6, 0.05);
        addPocsag(s, 390.600e6, 0.05);
        addNfmVoice(s, 389.900e6, 0.04);
    }, { { 390.2125e6, "TETRA" }, { 389.600e6, "DMR / P25" }, { 390.600e6, "POCSAG pager" }, { 389.900e6, "NFM voice" } });

    runScene("Marine scene (162 MHz)", 162.0e6, [](Scene& s) {
        addAis(s, 161.975e6, 0.05);
        addAis(s, 162.025e6, 0.05);
    }, { { 161.975e6, "AIS" }, { 162.025e6, "AIS" } });

    runScene("FM broadcast scene (98 MHz)", 98.0e6, [](Scene& s) {
        addWfmStereo(s, 97.6e6, 0.1);
        addWfmStereo(s, 98.4e6, 0.1);
    }, { { 97.6e6, "WFM broadcast (stereo)" }, { 98.4e6, "WFM broadcast (stereo)" } });

    // Same signal types, much weaker (roughly 15-20 dB in-band SNR)
    runScene("Weak signals (390 MHz)", 390.0e6, [](Scene& s) {
        addTetra(s, 390.2125e6, 0.010);
        addDmr(s, 389.600e6, 0.008);
        addPocsag(s, 390.600e6, 0.008);
    }, { { 390.2125e6, "TETRA" }, { 389.600e6, "DMR / P25" }, { 390.600e6, "POCSAG pager" } }, 5);

    runScene("Weak ACARS (131 MHz)", 131.0e6, [](Scene& s) {
        addAcars(s, 131.725e6, 0.008);
    }, { { 131.725e6, "ACARS" } }, 5);

    // Noise only: nothing (or nothing confident) should be reported
    {
        printf("Noise only\n");
        Analyzer an;
        for (int p = 0; p < 3; p++) {
            Scene s(300e6);
            s.noise(0.01);
            an.analyze(s.x.data(), s.x.size(), s.fs, s.center);
        }
        printSignals(an);
        int confident = 0;
        for (auto& s : an.signals()) {
            if (s.cls.confidence > 0.3f) { confident++; }
        }
        printf("  %s %zu detections, %d confident\n", confident == 0 ? "ok  " : "FAIL", an.signals().size(), confident);
        if (confident) { failures++; }
    }

    if (failures) {
        printf("\n%d check(s) FAILED\n", failures);
        return 1;
    }
    printf("\nAll checks passed\n");
    return 0;
}
