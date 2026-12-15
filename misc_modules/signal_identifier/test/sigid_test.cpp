// Standalone tests for the signal identifier core (no SDR++ needed).
// Build (from a VS x64 developer prompt, in misc_modules/signal_identifier):
//   cl /std:c++17 /O2 /EHsc /Isrc test\sigid_test.cpp src\sigid\*.cpp
#include "sigid/sigid.h"
#include <cstdio>
#include <functional>
#include <random>
#include <string>


static int failures = 0;
#include "synth.h"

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

    // Learned classifier on signals 6 dB weaker than most of its training data, with a different random seed
    {
        printf("Learned classifier (weak signals, unseen seed)\n");
        rng.seed(777);
        int total = 0, right = 0;
        for (int fam = 0; fam < FAMILY_COUNT; fam++) {
            int ok = 0, n = 0;
            for (int k = 0; k < 15; k++) {
                std::vector<float> v;
                std::string d;
                int pred = -1;
                if (!sample(fam, v, d, 0.002, 0.02, &pred)) { continue; }
                n++;
                ok += pred == fam;
            }
            printf("    %-11s %2d/%2d\n", familyName(fam), ok, n);
            total += n;
            right += ok;
        }
        double acc = total ? 100.0 * right / total : 0;
        printf("  %s accuracy %.1f%% (%d signals)\n", acc >= 85 ? "ok  " : "FAIL", acc, total);
        if (acc < 85) { failures++; }
    }

    if (failures) {
        printf("\n%d check(s) FAILED\n", failures);
        return 1;
    }
    printf("\nAll checks passed\n");
    return 0;
}
