#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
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

    // The 104 DCS codes (octal, as they are named: D023 ... D754)
    inline const std::vector<int>& dcsCodes() {
        static const std::vector<int> c = { 023, 025, 026, 031, 032, 036, 043, 047, 051, 053, 054, 065, 071, 072, 073, 074, 0114, 0115,
                                            0116, 0122, 0125, 0131, 0132, 0134, 0143, 0145, 0152, 0155, 0156, 0162, 0165, 0172, 0174, 0205, 0212, 0223,
                                            0225, 0226, 0243, 0244, 0245, 0246, 0251, 0252, 0255, 0261, 0263, 0265, 0266, 0271, 0274, 0306, 0311, 0315,
                                            0325, 0331, 0332, 0343, 0346, 0351, 0356, 0364, 0365, 0371, 0411, 0412, 0413, 0423, 0431, 0432, 0445, 0446,
                                            0452, 0454, 0455, 0462, 0464, 0465, 0466, 0503, 0506, 0516, 0523, 0526, 0532, 0546, 0565, 0606, 0612, 0624,
                                            0627, 0631, 0632, 0654, 0662, 0664, 0703, 0712, 0723, 0731, 0732, 0734, 0743, 0754 };
        return c;
    }

    // The 23-bit DCS word of a code: 9 code bits, then 0 0 1, then 11 Golay(23,12) parity bits; bit 0 is sent first
    inline uint32_t dcsWord(int code) {
        uint32_t cw = (uint32_t)code | 0x800u, w = cw;
        for (int i = 0; i < 12; i++) {
            w <<= 1;
            if (w & 0x1000u) { w ^= 0x08EAu; }
        }
        return cw | ((w & 0x0FFEu) << 11);
    }

    // DCS: the 23-bit word repeats continuously at 134.4 bit/s (NRZ, below 300 Hz). Input: the low-passed audio at
    // about 2 kS/s. A code is reported once its word has been seen three times in a row, 23 bits apart; inverted
    // reception (the "I" codes) is tracked separately, since every inverted word is also some other code's normal word.
    class Dcs {
    public:
        void setRate(double r) {
            sps = r / 134.4;
            avgLen = (size_t)std::lround(23 * sps);
            reset();
        }

        void reset() {
            hist.assign(avgLen, 0.0f);
            hpos = 0;
            hsum = 0.0;
            integ = 0.0;
            phase = 0.0;
            prev = 0.0f;
            reg = 0;
            nbits = 0;
            pastPos = 0;
            for (auto& v : past) { v = 0; }
            for (auto& t : trk) { t = Track(); }
        }

        void push(float v) {
            // Remove the carrier offset (and the word's own average) with a mean over one word
            hsum += v - hist[hpos];
            hist[hpos] = v;
            hpos = (hpos + 1) % avgLen;
            float y = v - (float)(hsum / avgLen);
            // Bit clock: transitions should fall on bit boundaries (phase 0)
            if ((y > 0) != (prev > 0)) {
                double e = phase > 0.5 ? phase - 1.0 : phase;
                phase -= 0.15 * e;
            }
            prev = y;
            integ += y;
            phase += 1.0 / sps;
            if (phase >= 1.0) {
                phase -= 1.0;
                bit(integ > 0);
                integ = 0.0;
            }
        }

        // Code in octal-as-decimal value (e.g. 023), or -1; inverted: received as an "I" code
        int inverted() const { return trk[1].locked; }

        int code(bool& inverted) const {
            if (trk[0].locked >= 0) {
                inverted = false;
                return trk[0].locked;
            }
            inverted = true;
            return trk[1].locked;
        }

    private:
        struct Track {
            int locked = -1;
            int since = 1000;
        };

        static int match(uint32_t w) {
            for (int code : dcsCodes()) {
                if (dcsWord(code) == w) { return code; }
            }
            return -1;
        }

        void bit(bool b) {
            reg = (reg >> 1) | ((uint32_t)b << 22);
            past[pastPos] = reg;
            pastPos = (pastPos + 1) % 47;
            if (nbits < 70) {
                nbits++;
                if (nbits < 47) { return; }
            }
            // A real code repeats: the same word 23 and 46 bits ago
            uint32_t r23 = past[(pastPos + 47 - 24) % 47], r46 = past[pastPos];
            bool repeats = reg == r23 && reg == r46;
            for (int inv = 0; inv < 2; inv++) {
                Track& t = trk[inv];
                t.since++;
                int m = repeats ? match(inv ? (~reg & 0x7FFFFFu) : reg) : -1;
                if (m >= 0) {
                    t.locked = m;
                    t.since = 0;
                }
                else if (t.since > 70) { t.locked = -1; }   // three words without it
            }
        }

        double sps = 14.88;
        size_t avgLen = 342, hpos = 0;
        std::vector<float> hist;
        double hsum = 0.0, integ = 0.0, phase = 0.0;
        float prev = 0.0f;
        uint32_t reg = 0, past[47] = {};
        int pastPos = 0, nbits = 0;
        Track trk[2];
    };

    // 1750 Hz tone burst (UK repeater access): in 20 ms blocks, the share of the audio power at 1750 Hz; a burst is at
    // least 150 ms of blocks where the tone holds most of the power
    class ToneBurst {
    public:
        void setRate(double r) {
            fs = r;
            blockLen = (int)std::lround(0.02 * fs);
            double w = 2.0 * PI * 1750.0 / fs;
            coef = 2.0 * std::cos(w);
            reset();
        }

        void reset() {
            s1 = s2 = energy = 0.0;
            n = 0;
            runBlocks = 0;
            active = false;
            count = 0;
            samples = lastEnd = 0;
        }

        void push(float x) {
            double s0 = x + coef * s1 - s2;
            s2 = s1;
            s1 = s0;
            energy += (double)x * x;
            samples++;
            if (++n < blockLen) { return; }
            double p = s1 * s1 + s2 * s2 - coef * s1 * s2;
            double share = energy > 0 ? 2.0 * p / (blockLen * energy) : 0.0;
            s1 = s2 = energy = 0.0;
            n = 0;
            if (share > 0.5) {
                runBlocks++;
                if (runBlocks * 0.02 >= 0.15 - 1e-9 && !active) {
                    active = true;
                    count++;
                }
                if (active) { lastEnd = samples; }
            }
            else {
                runBlocks = 0;
                active = false;
            }
        }

        bool isActive() const { return active; }
        int bursts() const { return count; }
        // Seconds since the last burst ended (or is still going), -1 if none yet
        double secondsSince() const { return count ? (double)(samples - lastEnd) / fs : -1.0; }

    private:
        double fs = 50000.0, coef = 0.0, s1 = 0.0, s2 = 0.0, energy = 0.0;
        int blockLen = 1000, n = 0, runBlocks = 0, count = 0;
        bool active = false;
        uint64_t samples = 0, lastEnd = 0;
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
            dcs.setRate(rate);
            burst.setRate(fs);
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
            dcs.reset();
            burst.reset();
        }

        // Audio samples (any scale)
        void process(const float* x, int n) {
            for (int i = 0; i < n; i++) {
                burst.push(x[i]);
                acc += lp[1].step(lp[0].step(x[i]));
                if (++accN < dec) { continue; }
                buf[pos] = (float)(acc / dec);
                dcs.push(buf[pos]);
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

        // The tone in Hz, or 0 when none (also 0 while a DCS code is being received: its bits have power at 67 Hz)
        double tone() const {
            bool inv;
            return dcs.code(inv) >= 0 ? 0.0 : current;
        }

        // DCS code (octal digits as a number, e.g. 023), or -1
        int dcsCode(bool& inverted) const { return dcs.code(inverted); }
        // The code read as an inverted ("I") word, or -1; a signal usually reads both ways (D023N is D047I)
        int dcsInverted() const { return dcs.inverted(); }

        const ToneBurst& toneBurst() const { return burst; }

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
        Dcs dcs;
        ToneBurst burst;
        double acc = 0.0;
        int accN = 0;
        int lastBest = -1;
        double current = 0.0;
    };
}
