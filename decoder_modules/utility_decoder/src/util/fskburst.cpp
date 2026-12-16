#include "fskburst.h"
#include <algorithm>

namespace util {
    FskBurstSlicer::FskBurstSlicer(double rate, double chipRate) : rate(rate), sps(rate / chipRate), fm(rate) { reset(); }

    void FskBurstSlicer::reset() {
        fm.reset();
        noise = -1;
        avg = sig = 0;
        n = 0;
        in = false;
        quiet = 0;
        freq.clear();
    }

    void FskBurstSlicer::process(const cf* iq, int cnt) {
        // Power averaged over about 2 chips
        double a = 1.0 / std::max(2.0, 2.0 * sps);
        for (int i = 0; i < cnt; i++) {
            double p = std::norm(iq[i]);
            avg += a * (p - avg);
            float f = fm.step(iq[i]);
            n++;
            if (n < (long long)(20 * sps)) { continue; }
            if (noise < 0) { noise = std::max(avg, 1e-20); }
            double on = noise * std::pow(10.0, thresholdDb / 10.0);
            if (!in) {
                if (avg > on) {
                    in = true;
                    quiet = 0;
                    freq.clear();
                    sig = 0;
                }
                else {
                    // The floor follows slowly, and drops at once to a quieter level
                    noise = avg < noise ? avg : noise + 0.0005 * (avg - noise);
                    continue;
                }
            }
            freq.push_back(f);
            sig += avg;
            quiet = avg < on / 1.5 ? quiet + 1 : 0;
            if (quiet > (int)(16 * sps) || freq.size() > (size_t)(rate * 0.2)) { finish(); }
        }
    }

    void FskBurstSlicer::finish() {
        in = false;
        size_t len = freq.size() - std::min<size_t>(freq.size(), (size_t)quiet);
        double level = sig / std::max<size_t>(1, freq.size());
        freq.resize(len);
        if (len < (size_t)(40 * sps)) { return; }
        // Smooth over half a chip, then slice at the middle of the two tones
        int M = std::max(1, (int)(sps / 2));
        std::vector<float> f(len);
        double s = 0;
        for (size_t i = 0; i < len; i++) {
            s += freq[i];
            if (i >= (size_t)M) { s -= freq[i - M]; }
            f[i] = (float)(s / std::min<size_t>(i + 1, (size_t)M));
        }
        std::vector<float> srt(f.begin() + (size_t)(2 * sps), f.end());
        std::sort(srt.begin(), srt.end());
        double lo = srt[srt.size() / 10], hi = srt[srt.size() * 9 / 10], mid = (lo + hi) / 2;
        if (hi - lo < 0.1 * rate / sps) { return; }   // too little deviation to be FSK at this rate
        // Clock: sample in the middle of each chip, nudged by every transition
        std::vector<uint8_t> chips;
        double phase = 0;
        int prev = f[0] > mid;
        for (size_t i = 1; i < len; i++) {
            int d = f[i] > mid;
            if (d != prev) {
                double err = phase < 0.5 ? phase : phase - 1.0;
                phase -= 0.25 * err;
                if (phase < 0) { phase += 1.0; }
            }
            prev = d;
            double before = phase;
            phase += 1.0 / sps;
            if (phase >= 1.0) { phase -= 1.0; }
            if (before < 0.5 && (phase >= 0.5 || phase < before)) { chips.push_back((uint8_t)d); }
        }
        if (onBurst) { onBurst(chips, 10.0 * std::log10(std::max(1e-20, level) / std::max(1e-20, noise))); }
    }
}
