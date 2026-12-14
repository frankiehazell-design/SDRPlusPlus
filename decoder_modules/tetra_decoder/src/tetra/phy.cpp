#include "phy.h"
#include <algorithm>
#include <cmath>

namespace tetra {
    static const double PI = 3.14159265358979323846;

    static std::vector<float> rrcTaps(double alpha, int sps, int spanSymbols) {
        int n = spanSymbols * sps * 2 + 1;
        std::vector<float> h(n);
        double energy = 0.0;
        for (int i = 0; i < n; i++) {
            double t = (double)(i - n / 2) / sps;
            double v;
            if (std::abs(t) < 1e-9) {
                v = 1.0 - alpha + 4.0 * alpha / PI;
            }
            else if (std::abs(std::abs(4.0 * alpha * t) - 1.0) < 1e-9) {
                v = alpha / std::sqrt(2.0) * ((1.0 + 2.0 / PI) * std::sin(PI / (4.0 * alpha)) + (1.0 - 2.0 / PI) * std::cos(PI / (4.0 * alpha)));
            }
            else {
                v = (std::sin(PI * t * (1.0 - alpha)) + 4.0 * alpha * t * std::cos(PI * t * (1.0 + alpha))) /
                    (PI * t * (1.0 - std::pow(4.0 * alpha * t, 2.0)));
            }
            h[i] = (float)v;
            energy += v * v;
        }
        for (auto& v : h) { v /= (float)std::sqrt(energy); }
        return h;
    }

    Demodulator::Demodulator() {
        taps = rrcTaps(0.35, SPS, 6);
        reset();
    }

    void Demodulator::reset() {
        hist.assign(taps.size() * 2, { 0.0f, 0.0f });
        histPos = 0;
        buf.clear();
        t = 4.0;
        clockAdj = 0.0;
        lastSym = { 0.0f, 0.0f };
        power = 1e-6f;
        rot = 0.0f;
        magAvg = 1e-6f;
        phaseErrSq = 1.0f;
    }

    std::complex<float> Demodulator::interp(double pos) const {
        // Catmull-Rom cubic between buf[i] and buf[i+1]
        int i = (int)std::floor(pos);
        float mu = (float)(pos - i);
        const auto& y0 = buf[i - 1];
        const auto& y1 = buf[i];
        const auto& y2 = buf[i + 1];
        const auto& y3 = buf[i + 2];
        auto a0 = -0.5f * y0 + 1.5f * y1 - 1.5f * y2 + 0.5f * y3;
        auto a1 = y0 - 2.5f * y1 + 2.0f * y2 - 0.5f * y3;
        auto a2 = -0.5f * y0 + 0.5f * y2;
        return ((a0 * mu + a1) * mu + a2) * mu + y1;
    }

    void Demodulator::process(const std::complex<float>* in, int count, std::vector<float>& out) {
        const int nt = (int)taps.size();
        double inPower = 0.0;

        for (int k = 0; k < count; k++) {
            inPower += std::norm(in[k]);

            // Matched filter (history stored twice so the window is contiguous)
            hist[histPos] = in[k];
            hist[histPos + nt] = in[k];
            histPos = (histPos + 1) % nt;
            std::complex<float> acc(0.0f, 0.0f);
            const std::complex<float>* h = &hist[histPos];
            for (int j = 0; j < nt; j++) { acc += h[j] * taps[j]; }

            // Slow AGC on the filtered signal
            power += 0.0005f * (std::norm(acc) - power);
            buf.push_back(acc / std::sqrt(std::max(power, 1e-12f)));
        }
        if (count > 0) {
            float p = (float)(inPower / count);
            levelDb = 10.0f * std::log10(std::max(p, 1e-12f));
        }

        // Symbol timing (Gardner) and differential detection
        while (t + 3.0 < (double)buf.size()) {
            if (t < 3.0) { t = 3.0; }
            std::complex<float> ys = interp(t);
            std::complex<float> ym = interp(t - SPS / 2.0);

            // Timing error: positive when sampling early
            float e = std::real((lastSym - ys) * std::conj(ym));
            e = std::clamp(e, -1.0f, 1.0f);
            clockAdj += 0.0002 * e;
            clockAdj = std::clamp(clockAdj, -0.05, 0.05);
            t += SPS + 0.03 * e + clockAdj;

            std::complex<float> d = ys * std::conj(lastSym);
            lastSym = ys;
            float mag = std::abs(d);
            if (mag < 1e-9f) { continue; }

            // Remove the rotation caused by a carrier offset. Ideal symbols sit at +-45 and +-135
            // degrees, so -(d^4) points at 0 degrees; its angle/4 is the residual rotation.
            std::complex<float> dr = d * std::polar(1.0f, -rot);
            std::complex<float> un = dr / mag;
            std::complex<float> u4 = -(un * un * un * un);
            float err = std::arg(u4) / 4.0f;
            rot += 0.004f * err;
            if (rot > (float)PI) { rot -= 2.0f * (float)PI; }
            if (rot < -(float)PI) { rot += 2.0f * (float)PI; }
            phaseErrSq += 0.002f * (err * err - phaseErrSq);
            magAvg += 0.002f * (mag - magAvg);

            // Dibit mapping: +45 -> 00, +135 -> 01, -45 -> 10, -135 -> 11
            float scale = 1.0f / std::max(magAvg, 1e-9f);
            out.push_back(std::imag(dr) * scale);   // first bit is 1 when the phase step is negative
            out.push_back(std::real(dr) * scale);   // second bit is 1 when |phase step| > 90 degrees
        }

        freqOffsetHz = rot / (2.0f * (float)PI) * (float)SYMBOL_RATE;
        phaseErrorDeg = std::sqrt(phaseErrSq) * 180.0f / (float)PI;

        // Drop consumed samples, keeping enough history for interpolation
        int keep = (int)std::floor(t) - 8;
        if (keep > 4096) {
            buf.erase(buf.begin(), buf.begin() + keep);
            t -= keep;
        }
    }
}
