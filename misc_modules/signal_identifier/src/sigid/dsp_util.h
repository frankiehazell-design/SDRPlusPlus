#pragma once
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <vector>

// windows.h (pulled in by some SDR++ headers) defines min/max macros that break std::min/std::max
#ifdef min
#undef min
#endif
#ifdef max
#undef max
#endif

// Small self-contained DSP helpers for the signal identifier (no SDR++ dependencies).
namespace sigid {
    using cf = std::complex<float>;
    constexpr double PI = 3.14159265358979323846;

    inline size_t nextPow2(size_t n) {
        size_t p = 1;
        while (p < n) { p <<= 1; }
        return p;
    }

    inline size_t prevPow2(size_t n) {
        size_t p = 1;
        while ((p << 1) <= n) { p <<= 1; }
        return p;
    }

    // In-place iterative radix-2 FFT. Size must be a power of two.
    class FFT {
    public:
        explicit FFT(size_t n) : n(n), tw(n / 2), rev(n) {
            int bits = 0;
            while (((size_t)1 << bits) < n) { bits++; }
            for (size_t i = 0; i < n; i++) {
                size_t r = 0;
                for (int b = 0; b < bits; b++) { r |= ((i >> b) & 1) << (bits - 1 - b); }
                rev[i] = (uint32_t)r;
            }
            for (size_t i = 0; i < n / 2; i++) {
                double a = -2.0 * PI * (double)i / (double)n;
                tw[i] = cf((float)std::cos(a), (float)std::sin(a));
            }
        }

        size_t size() const { return n; }

        void forward(cf* d) const {
            for (size_t i = 0; i < n; i++) {
                if (i < rev[i]) { std::swap(d[i], d[rev[i]]); }
            }
            for (size_t len = 2; len <= n; len <<= 1) {
                size_t half = len / 2;
                size_t step = n / len;
                for (size_t i = 0; i < n; i += len) {
                    for (size_t j = 0; j < half; j++) {
                        cf t = d[i + j + half] * tw[j * step];
                        d[i + j + half] = d[i + j] - t;
                        d[i + j] += t;
                    }
                }
            }
        }

    private:
        size_t n;
        std::vector<cf> tw;
        std::vector<uint32_t> rev;
    };

    inline std::vector<float> hannWindow(size_t n) {
        std::vector<float> w(n);
        for (size_t i = 0; i < n; i++) { w[i] = (float)(0.5 - 0.5 * std::cos(2.0 * PI * i / (double)n)); }
        return w;
    }

    // Welch power spectrum (linear, FFT-shifted so index n/2 is 0 Hz), Hann window, 50% overlap.
    inline std::vector<float> welchPsd(const cf* x, size_t len, size_t fftSize, size_t maxSegments = 512) {
        std::vector<float> psd(fftSize, 0.0f);
        if (len < fftSize) { return psd; }
        FFT fft(fftSize);
        auto win = hannWindow(fftSize);
        std::vector<cf> buf(fftSize);
        size_t hop = fftSize / 2;
        size_t nseg = 0;
        for (size_t start = 0; start + fftSize <= len && nseg < maxSegments; start += hop, nseg++) {
            for (size_t i = 0; i < fftSize; i++) { buf[i] = x[start + i] * win[i]; }
            fft.forward(buf.data());
            for (size_t i = 0; i < fftSize; i++) { psd[i] += std::norm(buf[i]); }
        }
        std::vector<float> shifted(fftSize);
        float scale = nseg ? 1.0f / (float)nseg : 1.0f;
        for (size_t i = 0; i < fftSize; i++) { shifted[(i + fftSize / 2) % fftSize] = psd[i] * scale; }
        return shifted;
    }

    // Magnitude spectrum of a real sequence (mean removed), first half only (0 .. fs/2).
    inline std::vector<float> realSpectrum(const std::vector<float>& x, size_t maxLen = 65536) {
        size_t n = prevPow2(std::min(x.size(), maxLen));
        if (n < 64) { return {}; }
        double mean = 0.0;
        for (size_t i = 0; i < n; i++) { mean += x[i]; }
        mean /= (double)n;
        std::vector<cf> buf(n);
        auto win = hannWindow(n);
        for (size_t i = 0; i < n; i++) { buf[i] = cf((float)(x[i] - mean) * win[i], 0.0f); }
        FFT fft(n);
        fft.forward(buf.data());
        std::vector<float> mag(n / 2);
        for (size_t i = 0; i < n / 2; i++) { mag[i] = std::abs(buf[i]); }
        return mag;
    }

    inline float percentile(std::vector<float> v, double p) {
        if (v.empty()) { return 0.0f; }
        size_t k = (size_t)std::clamp(p * (double)(v.size() - 1), 0.0, (double)(v.size() - 1));
        std::nth_element(v.begin(), v.begin() + k, v.end());
        return v[k];
    }

    inline float toDb(float lin) { return 10.0f * std::log10(std::max(lin, 1e-30f)); }

    // Shift `offsetHz` to 0 Hz and decimate to roughly `targetRate` (>= 2.5x bandwidth),
    // keeping a band of `bandwidthHz`. Two stages: a 3rd-order CIC (cascaded boxcars)
    // for the bulk decimation, then a windowed-sinc FIR for the channel filter.
    inline std::vector<cf> extractChannel(const cf* x, size_t len, double fs, double offsetHz, double bandwidthHz,
                                          double& outRate) {
        double bw = std::max(bandwidthHz, 2000.0);
        double target = std::max(2.5 * bw, 20000.0);

        // Stage 1: CIC decimation to about 8x the bandwidth
        size_t d1 = (size_t)std::max(1.0, std::floor(fs / std::max(8.0 * bw, target)));
        std::vector<cf> mixed(len);
        double ph = 0.0;
        double step = -2.0 * PI * offsetHz / fs;
        cf rot(1.0f, 0.0f);
        cf rotStep((float)std::cos(step), (float)std::sin(step));
        for (size_t i = 0; i < len; i++) {
            if ((i & 1023) == 0) { rot = cf((float)std::cos(ph), (float)std::sin(ph)); }
            mixed[i] = x[i] * rot;
            rot *= rotStep;
            ph += step;
        }

        std::vector<cf> s1;
        if (d1 > 1) {
            // Three boxcars of length d1, then keep every d1-th sample
            std::vector<cf>* src = &mixed;
            std::vector<cf> tmp(len);
            for (int stage = 0; stage < 3; stage++) {
                std::complex<double> run(0.0, 0.0);
                for (size_t i = 0; i < len; i++) {
                    run += std::complex<double>((*src)[i]);
                    if (i >= d1) { run -= std::complex<double>((*src)[i - d1]); }
                    tmp[i] = cf((float)(run.real() / d1), (float)(run.imag() / d1));
                }
                std::swap(mixed, tmp);
                src = &mixed;
            }
            s1.reserve(len / d1 + 1);
            for (size_t i = 3 * d1; i < len; i += d1) { s1.push_back(mixed[i]); }
        }
        else {
            s1 = std::move(mixed);
        }
        double fs1 = fs / (double)d1;

        // Stage 2: FIR low-pass at 0.6 x bandwidth, decimate to the target rate
        size_t d2 = (size_t)std::max(1.0, std::floor(fs1 / target));
        double cutoff = std::min(0.6 * bw, 0.45 * fs1);
        double trans = std::max(0.3 * bw, 500.0);
        size_t ntaps = (size_t)std::clamp(3.3 * fs1 / trans, 31.0, 1023.0) | 1;
        std::vector<float> taps(ntaps);
        double sum = 0.0;
        for (size_t i = 0; i < ntaps; i++) {
            double m = (double)i - (double)(ntaps - 1) / 2.0;
            double h = (m == 0.0) ? 2.0 * cutoff / fs1 : std::sin(2.0 * PI * cutoff / fs1 * m) / (PI * m);
            double w = 0.54 - 0.46 * std::cos(2.0 * PI * i / (double)(ntaps - 1));
            taps[i] = (float)(h * w);
            sum += taps[i];
        }
        for (auto& t : taps) { t = (float)(t / sum); }

        std::vector<cf> out;
        if (s1.size() > ntaps) {
            out.reserve((s1.size() - ntaps) / d2 + 1);
            for (size_t i = ntaps; i < s1.size(); i += d2) {
                cf acc(0.0f, 0.0f);
                const cf* p = &s1[i - ntaps];
                for (size_t k = 0; k < ntaps; k++) { acc += taps[k] * p[k]; }
                out.push_back(acc);
            }
        }
        outRate = fs1 / (double)d2;
        return out;
    }
}
