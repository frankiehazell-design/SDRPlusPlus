// Tests for the CTCSS detector (radio module, NFM).
#include "subtone.h"
#include <cstdio>
#include <random>
#include <string>
using namespace subtone;
static int failures = 0;
static void check(bool ok, const std::string& what) {
    printf("  %s %s\n", ok ? "ok  " : "FAIL", what.c_str());
    if (!ok) { failures++; }
}
static std::mt19937 rng(7);
// FM discriminator audio: a tone at 10% of peak deviation, plus band-limited "speech" and noise
static std::vector<float> audio(double fs, double secs, double tone, double speech, double noise) {
    std::normal_distribution<float> g(0, 1);
    std::vector<float> x((size_t)(fs * secs));
    double ph = 0, s1 = 0, s2 = 0;
    for (size_t i = 0; i < x.size(); i++) {
        double t = i / fs;
        // speech-like: noise through a 300-3000 Hz resonance, syllables at ~4 Hz
        double e = g(rng);
        s1 += 0.08 * (e - s1);
        s2 += 0.5 * (s1 - s2);
        double env = 0.5 + 0.5 * std::sin(2 * PI * 4 * t);
        double v = speech * env * (s1 - s2) * 6.0 + noise * g(rng);
        if (tone > 0) { v += 0.1 * std::sin(ph); }
        ph += 2 * PI * tone / fs;
        x[i] = (float)v;
    }
    return x;
}
int main() {
    const double fs = 50000.0;   // the NFM demodulator's audio rate
    printf("Every CTCSS tone, with speech and noise\n");
    int right = 0;
    std::string wrong;
    for (double t : ctcssTones()) {
        Detector d(fs);
        auto x = audio(fs, 3.0, t, 0.3, 0.05);
        d.process(x.data(), (int)x.size());
        if (std::abs(d.tone() - t) < 0.05) { right++; }
        else { wrong += " " + std::to_string(t) + "->" + std::to_string(d.tone()); }
    }
    check(right == 50, std::to_string(right) + "/50 tones identified exactly" + wrong);
    printf("No tone\n");
    {
        int falses = 0;
        for (int k = 0; k < 20; k++) {
            Detector d(fs);
            auto x = audio(fs, 3.0, 0, 0.3 + 0.05 * k, 0.05);
            d.process(x.data(), (int)x.size());
            falses += d.tone() != 0.0;
        }
        check(falses == 0, "speech and noise without a tone: no tone reported (" + std::to_string(falses) + " of 20)");
        Detector d(fs);
        auto x = audio(fs, 3.0, 0, 0.0, 0.5);
        d.process(x.data(), (int)x.size());
        check(d.tone() == 0.0, "strong noise alone (no carrier): no tone");
    }
    printf("Audio tones above the CTCSS band\n");
    {
        // A 1750 Hz repeater access burst, a 1000 Hz test tone and a 1250 Hz tone, each loud, no CTCSS
        int falses = 0;
        std::string which;
        for (double f : { 1750.0, 1000.0, 1250.0, 750.0, 2250.0 }) {
            Detector d(fs);
            std::vector<float> x((size_t)(fs * 3.0));
            for (size_t i = 0; i < x.size(); i++) { x[i] = (float)(0.8 * std::sin(2 * PI * f * i / fs)); }
            auto n = audio(fs, 3.0, 0, 0.0, 0.01);
            for (size_t i = 0; i < x.size(); i++) { x[i] += n[i]; }
            d.process(x.data(), (int)x.size());
            if (d.tone() != 0.0) {
                falses++;
                which += " " + std::to_string((int)f) + "->" + std::to_string(d.tone());
            }
        }
        check(falses == 0, "loud 750-2250 Hz audio tones give no CTCSS tone" + which);
        // ...and a real tone still shows through a 1750 Hz burst
        Detector d(fs);
        auto x = audio(fs, 3.0, 88.5, 0.0, 0.01);
        for (size_t i = 0; i < x.size(); i++) { x[i] += (float)(0.8 * std::sin(2 * PI * 1750.0 * i / fs)); }
        d.process(x.data(), (int)x.size());
        check(d.tone() == 88.5, "88.5 Hz found under a loud 1750 Hz tone");
    }
    printf("Tone goes away\n");
    {
        Detector d(fs);
        auto x = audio(fs, 3.0, 123.0, 0.3, 0.05);
        d.process(x.data(), (int)x.size());
        bool had = d.tone() == 123.0;
        auto y = audio(fs, 2.0, 0, 0.3, 0.05);
        d.process(y.data(), (int)y.size());
        check(had && d.tone() == 0.0, "123.0 Hz found, then cleared after the tone stops");
    }
    printf(failures ? "%d FAILED\n" : "All checks passed\n", failures);
    return failures ? 1 : 0;
}
