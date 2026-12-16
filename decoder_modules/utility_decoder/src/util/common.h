#pragma once
#include <cmath>
#include <complex>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

// Shared pieces for the Utility Decoder's modes. Each mode takes complex baseband at its own rate (the module's
// VFO delivers exactly that) and reports what it decodes as Events. Receive only; modes that might carry personal
// content report metadata only (unit IDs, tone digits with phone-like numbers hidden, sensor types...).
namespace util {
    typedef std::complex<float> cf;
    const double PI = 3.14159265358979323846;

    struct Event {
        std::string kind;      // short type, e.g. "MDC1200 PTT ID", "Selcall"
        std::string summary;   // the main result, e.g. "unit 1234"
        std::string detail;    // anything else
        bool alert = false;    // emergency, distress: shown in red
    };

    class Mode {
    public:
        virtual ~Mode() {}
        virtual void reset() = 0;
        virtual void process(const cf* iq, int n) = 0;
        // One line on what the mode is doing now ("listening", "carrier, 90 Hz ahead 12%"...)
        virtual std::string status() { return ""; }
        std::function<void(const Event&)> onEvent;
        // Folder for files a mode saves (pictures); empty: save nothing
        std::string outDir;

    protected:
        void emit(const std::string& kind, const std::string& summary, const std::string& detail = "", bool alert = false) {
            if (onEvent) { onEvent(Event{ kind, summary, detail, alert }); }
        }
    };

    // ---- Small DSP helpers ---------------------------------------------------------------------------

    // FM discriminator: instantaneous frequency in Hz
    class FmDemod {
    public:
        explicit FmDemod(double rate) : k(rate / (2 * PI)) {}
        float step(cf x) {
            float v = (float)(std::arg(x * std::conj(prev)) * k);
            prev = x;
            return v;
        }
        void reset() { prev = cf(1, 0); }

    private:
        double k;
        cf prev{ 1, 0 };
    };

    // One-pole DC blocker
    class DcBlock {
    public:
        explicit DcBlock(float a = 0.999f) : a(a) {}
        float step(float x) {
            float y = x - px + a * py;
            px = x;
            py = y;
            return y;
        }
        void reset() { px = py = 0; }

    private:
        float a, px = 0, py = 0;
    };

    // Goertzel over a block: complex DFT bin at frequency f
    inline std::complex<double> goertzel(const float* x, int n, double f, double rate) {
        double w = 2 * PI * f / rate, c = 2 * std::cos(w), s0 = 0, s1 = 0, s2 = 0;
        for (int i = 0; i < n; i++) {
            s0 = x[i] + c * s1 - s2;
            s2 = s1;
            s1 = s0;
        }
        return std::complex<double>(s1 - s2 * std::cos(w), s2 * std::sin(w));
    }

    inline double energy(const float* x, int n) {
        double e = 0;
        for (int i = 0; i < n; i++) { e += (double)x[i] * x[i]; }
        return e;
    }

    // Simple biquad low-pass (RBJ)
    class Biquad {
    public:
        void lowpass(double f, double rate, double q = 0.7071) {
            double w = 2 * PI * f / rate, al = std::sin(w) / (2 * q), cw = std::cos(w), a0 = 1 + al;
            b0 = (1 - cw) / 2 / a0;
            b1 = (1 - cw) / a0;
            b2 = b0;
            a1 = -2 * cw / a0;
            a2 = (1 - al) / a0;
        }
        void bandpass(double f, double rate, double q) {
            double w = 2 * PI * f / rate, al = std::sin(w) / (2 * q), cw = std::cos(w), a0 = 1 + al;
            b0 = al / a0;
            b1 = 0;
            b2 = -al / a0;
            a1 = -2 * cw / a0;
            a2 = (1 - al) / a0;
        }
        float step(float x) {
            double y = b0 * x + z1;
            z1 = b1 * x - a1 * y + z2;
            z2 = b2 * x - a2 * y;
            return (float)y;
        }
        void reset() { z1 = z2 = 0; }

    private:
        double b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
    };

    std::string fmt(const char* f, ...);
    std::string hex(uint64_t v, int digits);
}
