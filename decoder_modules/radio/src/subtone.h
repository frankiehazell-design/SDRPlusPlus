#pragma once
#include <algorithm>
#include <cmath>
#include <vector>

// CTCSS sub-audible tone detector for NFM audio (the FM discriminator output, before de-emphasis or high-pass).
// The audio is low-passed (4th-order Butterworth at 300 Hz, so a 1750 Hz access tone or speech cannot fold down
// into the tone band) and averaged down to 2 kS/s; every 0.25 s the last 1.5 s are compared, through a Hann window, against the
// 50 standard CTCSS tones. A tone is reported once it is the clear winner twice running and holds most of the
// 60-260 Hz power, so speech or noise below 300 Hz does not produce one.
namespace subtone {
    const double PI = 3.14159265358979323846;

    inline const std::vector<double>& ctcssTones() {
        static const std::vector<double> t = { 67.0,  69.3,  71.9,  74.4,  77.0,  79.7,  82.5,  85.4,  88.5,  91.5,  94.8,  97.4,  100.0,
                                               103.5, 107.2, 110.9, 114.8, 118.8, 123.0, 127.3, 131.8, 136.5, 141.3, 146.2, 151.4, 156.7,
                                               159.8, 162.2, 165.5, 167.9, 171.3, 173.8, 177.3, 179.9, 183.5, 186.2, 189.9, 192.8, 196.6,
                                               199.5, 203.5, 206.5, 210.7, 218.1, 225.7, 229.1, 233.6, 241.8, 250.3, 254.1 };
        return t;
    }

    // RBJ low-pass biquad (Q sets the Butterworth stage), in double: at 50 kS/s the coefficients sit close to 1
    struct Biquad {
        double b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
        void lowPass(double fs, double fc, double q) {
            double w = 2.0 * PI * fc / fs, cw = std::cos(w), al = std::sin(w) / (2.0 * q), a0 = 1.0 + al;
            b0 = (1.0 - cw) / 2.0 / a0;
            b1 = (1.0 - cw) / a0;
            b2 = b0;
            a1 = -2.0 * cw / a0;
            a2 = (1.0 - al) / a0;
            z1 = z2 = 0;
        }
        double step(double x) {
            double y = b0 * x + z1;
            z1 = b1 * x - a1 * y + z2;
            z2 = b2 * x - a2 * y;
            return y;
        }
    };

    class Detector {
    public:
        explicit Detector(double sampleRate) { setSampleRate(sampleRate); }

        void setSampleRate(double sampleRate) {
            fs = sampleRate;
            dec = (std::max)(1, (int)std::lround(fs / 2000.0));
            rate = fs / dec;
            win = (size_t)(1.5 * rate);
            lp[0].lowPass(fs, 300.0, 0.5411961);   // 4th-order Butterworth: Q = 1/(2cos(pi/8)), 1/(2cos(3pi/8))
            lp[1].lowPass(fs, 300.0, 1.3065630);
            hop = (size_t)(0.25 * rate);
            reset();
        }

        void reset() {
            buf.assign(win, 0.0f);
            pos = filled = sinceUpdate = 0;
            acc = 0.0;
            accN = 0;
            lastBest = -1;
            current = 0.0;
            lp[0].z1 = lp[0].z2 = lp[1].z1 = lp[1].z2 = 0.0;
        }

        // Audio samples (any scale)
        void process(const float* x, int n) {
            for (int i = 0; i < n; i++) {
                acc += lp[1].step(lp[0].step(x[i]));
                if (++accN < dec) { continue; }
                buf[pos] = (float)(acc / dec);
                pos = (pos + 1) % win;
                acc = 0.0;
                accN = 0;
                if (filled < win) { filled++; }
                if (++sinceUpdate >= hop && filled == win) {
                    sinceUpdate = 0;
                    update();
                }
            }
        }

        // The tone in Hz, or 0 when none
        double tone() const { return current; }

    private:
        double power(const std::vector<float>& y, double hz) const {
            // Goertzel
            double w = 2.0 * PI * hz / rate, c = 2.0 * std::cos(w), s1 = 0, s2 = 0;
            for (float v : y) {
                double s0 = v + c * s1 - s2;
                s2 = s1;
                s1 = s0;
            }
            return s1 * s1 + s2 * s2 - c * s1 * s2;
        }

        void update() {
            std::vector<float> y(win);
            double mean = 0.0;
            for (size_t i = 0; i < win; i++) {
                y[i] = buf[(pos + i) % win];
                mean += y[i];
            }
            mean /= win;
            for (size_t i = 0; i < win; i++) { y[i] = (float)((y[i] - mean) * (0.5 - 0.5 * std::cos(2.0 * PI * i / (win - 1)))); }
            const auto& t = ctcssTones();
            int best = -1;
            double bestP = 0.0;
            std::vector<double> p(t.size());
            for (size_t k = 0; k < t.size(); k++) {
                p[k] = power(y, t[k]);
                if (p[k] > bestP) {
                    bestP = p[k];
                    best = (int)k;
                }
            }
            // Power in 60-260 Hz, one value per bin (1/1.5 s apart); a windowed tone spreads over about 3 bins
            double band = 0.0;
            for (double f = 60.0; f <= 260.0; f += 1.0 / 1.5) { band += power(y, f); }
            // Strongest other tone at least 2 tones away (neighbours share the main lobe)
            double other = 0.0;
            for (size_t k = 0; k < t.size(); k++) {
                if (std::abs((int)k - best) >= 2) { other = (std::max)(other, p[k]); }
            }
            bool clear = best >= 0 && bestP > 8.0 * other && bestP > 0.25 * band;
            if (!clear) {
                lastBest = -1;
                current = 0.0;
                return;
            }
            if (best == lastBest) { current = t[best]; }
            lastBest = best;
        }

        double fs = 48000.0, rate = 2000.0;
        int dec = 24;
        size_t win = 3000, hop = 500, pos = 0, filled = 0, sinceUpdate = 0;
        std::vector<float> buf;
        Biquad lp[2];
        double acc = 0.0;
        int accN = 0;
        int lastBest = -1;
        double current = 0.0;
    };
}
