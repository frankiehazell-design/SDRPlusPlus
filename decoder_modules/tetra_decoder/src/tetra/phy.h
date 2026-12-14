#pragma once
#include <atomic>
#include <complex>
#include <vector>

// pi/4-DQPSK demodulator for the TETRA downlink (18 ksymbols/s).
// Input: complex baseband at 72 kHz (4 samples per symbol), roughly centred on the carrier.
// Output: two soft bits per symbol (+1 = bit 0, -1 = bit 1), in transmission order.
//
// Root-raised-cosine matched filter (alpha 0.35), Gardner symbol timing with cubic
// interpolation, differential detection, and frequency-offset removal from the
// fourth power of the differential symbols.

namespace tetra {
    constexpr double SYMBOL_RATE = 18000.0;
    constexpr int SPS = 4;
    constexpr double SAMPLE_RATE = SYMBOL_RATE * SPS;

    class Demodulator {
    public:
        Demodulator();
        void reset();

        // Appends 2 soft bits per recovered symbol to out
        void process(const std::complex<float>* in, int count, std::vector<float>& out);

        std::atomic<float> freqOffsetHz { 0.0f };   // carrier offset estimate
        std::atomic<float> phaseErrorDeg { 90.0f }; // RMS phase error of the symbols (lower is better)
        std::atomic<float> levelDb { -100.0f };     // input power in dBFS

    private:
        std::complex<float> interp(double t) const;

        std::vector<float> taps;
        std::vector<std::complex<float>> hist;   // matched-filter input history
        size_t histPos = 0;

        std::vector<std::complex<float>> buf;    // matched-filter output
        double t = 0.0;                          // next symbol position in buf
        double clockAdj = 0.0;                   // timing loop integrator

        std::complex<float> lastSym { 0.0f, 0.0f };
        float power = 1e-6f;
        float rot = 0.0f;
        float magAvg = 1e-6f;
        float phaseErrSq = 1.0f;
    };
}
