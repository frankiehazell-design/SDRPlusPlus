// Tests for the CTCSS detector (radio module, NFM).
#include "subtone.h"
#include <cstdio>
#include <cstdlib>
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
// DCS audio: the code's 23-bit word repeated at 134.4 bit/s, NRZ, at about 10% of peak deviation
static std::vector<float> dcsAudio(double fs, double secs, int code, bool invert, double speech) {
    auto x = audio(fs, secs, 0, speech, 0.05);
    uint32_t w = dcsWord(code);
    if (invert) { w = ~w & 0x7FFFFFu; }
    double start = (rng() % 1000) / 1000.0 * 23;   // start anywhere in the word
    for (size_t i = 0; i < x.size(); i++) {
        long b = (long)(i / fs * 134.4 + start);
        int bit = (w >> (b % 23)) & 1;
        x[i] += bit ? 0.1f : -0.1f;
    }
    return x;
}

static std::string octal(int c) {
    if (c < 0) { return "none"; }
    char b[16];
    snprintf(b, sizeof(b), "%03o", c);
    return b;
}

// subtone_test audio.f32 [fs]: run the detectors over FM discriminator audio (float32, default 50000 S/s) and print
// what they report whenever it changes
static int runFile(const char* path, double fs) {
    FILE* f = fopen(path, "rb");
    if (!f) {
        printf("cannot open %s\n", path);
        return 1;
    }
    Detector d(fs);
    std::vector<float> buf((size_t)(fs / 4));
    std::string last;
    double t = 0;
    size_t n;
    while ((n = fread(buf.data(), 4, buf.size(), f)) > 0) {
        d.process(buf.data(), (int)n);
        t += n / fs;
        bool inv = false;
        int dn = d.dcsCode(inv), di = d.dcsInverted();
        char line[160];
        snprintf(line, sizeof(line), "CTCSS %s  DCS %s%s  1750 bursts %d%s", d.tone() > 0 ? (std::to_string(d.tone()).substr(0, 5) + " Hz").c_str() : "none",
                 dn >= 0 && !inv ? ("D" + octal(dn) + "N").c_str() : "none", di >= 0 ? (" / D" + octal(di) + "I").c_str() : "",
                 d.toneBurst().bursts(), d.toneBurst().isActive() ? " (now)" : "");
        if (line != last) {
            printf("%7.2f s  %s\n", t, line);
            last = line;
        }
    }
    fclose(f);
    return 0;
}

int main(int argc, char** argv) {
    setvbuf(stdout, nullptr, _IONBF, 0);
    if (argc > 1) { return runFile(argv[1], argc > 2 ? atof(argv[2]) : 50000.0); }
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
    printf("DCS\n");
    {
        int right = 0, rightInv = 0, ctcss = 0;
        std::string wrong;
        for (int code : dcsCodes()) {
            Detector d(fs);
            auto x = dcsAudio(fs, 2.0, code, false, 0.3);
            d.process(x.data(), (int)x.size());
            bool inv = true;
            int got = d.dcsCode(inv);
            if (got == code && !inv) { right++; }
            else if (wrong.size() < 200) { wrong += " " + octal(code) + "->" + octal(got); }
            ctcss += d.tone() != 0.0;
            // Inverted: the inverted tracker must find the same code
            Detector dj(fs);
            auto y = dcsAudio(fs, 2.0, code, true, 0.3);
            dj.process(y.data(), (int)y.size());
            if (dj.dcsInverted() == code) { rightInv++; }
        }
        int n = (int)dcsCodes().size();
        check(right == n, std::to_string(right) + "/" + std::to_string(n) + " DCS codes read from 2 s of audio with speech" + wrong);
        check(rightInv == n, std::to_string(rightInv) + "/" + std::to_string(n) + " codes read when received inverted (as \"I\" codes)");
        check(ctcss == 0, "no CTCSS tone reported while a DCS code is present (" + std::to_string(ctcss) + ")");
        int falses = 0;
        for (int k = 0; k < 20; k++) {
            Detector d(fs);
            auto x = audio(fs, 4.0, k < 10 ? 0.0 : ctcssTones()[(k - 10) * 4], 0.3 + 0.05 * k, 0.05);
            d.process(x.data(), (int)x.size());
            bool inv;
            falses += d.dcsCode(inv) >= 0 || d.dcsInverted() >= 0;
        }
        check(falses == 0, "no DCS code from speech, noise or CTCSS (" + std::to_string(falses) + " of 20)");
    }
    printf("1750 Hz tone burst\n");
    {
        auto withBurst = [&](double len, double amp) {
            Detector d(fs);
            auto x = audio(fs, 2.0, 0, 0.3, 0.05);
            for (size_t i = 0; i < x.size(); i++) {
                double t = i / fs;
                if (t > 0.5 && t < 0.5 + len) { x[i] += (float)(amp * std::sin(2 * PI * 1750.0 * t)); }
            }
            d.process(x.data(), (int)x.size());
            return d.toneBurst().bursts();
        };
        check(withBurst(0.5, 0.8) == 1, "a 0.5 s 1750 Hz burst over speech is counted once");
        check(withBurst(0.25, 0.8) == 1, "a 0.25 s burst is counted");
        check(withBurst(0.08, 0.8) == 0, "an 80 ms blip is not a burst");
        int falses = 0;
        for (int k = 0; k < 10; k++) {
            Detector d(fs);
            auto x = audio(fs, 3.0, ctcssTones()[k * 5], 0.3 + 0.1 * k, 0.05);
            d.process(x.data(), (int)x.size());
            falses += d.toneBurst().bursts();
        }
        check(falses == 0, "no burst from speech, noise and CTCSS (" + std::to_string(falses) + " of 10)");
    }
    printf(failures ? "%d FAILED\n" : "All checks passed\n", failures);
    return failures ? 1 : 0;
}
