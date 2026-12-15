#pragma once
#include "ax25.h"
#include <atomic>
#include <complex>
#include <cstdint>
#include <functional>
#include <vector>

namespace aprs {
    // Input: complex baseband at 48 kHz, the FM channel at 0 Hz
    const double SAMPLE_RATE = 48000.0;
    const double BAUD = 1200.0;
    const double MARK_HZ = 1200.0, SPACE_HZ = 2200.0;

    // One AFSK slicer with its own mark/space balance and bit clock
    class AfskSlicer {
    public:
        explicit AfskSlicer(float spaceGain);
        void push(float markPower, float spacePower);
        void reset();
        Hdlc hdlc;

    private:
        float spaceGain;
        float last = 0;
        double bitPhase = 0;
    };

    class Demodulator {
    public:
        Demodulator();
        void process(const std::complex<float>* in, int count);
        // Audio input (FM-demodulated) at 48 kHz, used by process() and by tests
        void processAudio(const float* audio, int count);
        void reset();

        // bytes without FCS
        std::function<void(const std::vector<uint8_t>&)> onFrame;
        std::atomic<uint64_t> frames { 0 };
        std::atomic<float> levelDb { -100.0f };

    private:
        void frameFound(const std::vector<uint8_t>& bytes);

        std::complex<float> lastIq { 1, 0 };
        // Sliding one-bit correlators for the two tones
        static const int WIN = 40;
        float hist[WIN] = {};
        std::complex<double> markSum = 0, spaceSum = 0;
        std::complex<double> markRot = 1, spaceRot = 1, markStep, spaceStep;
        std::complex<double> markHist[WIN], spaceHist[WIN];
        int pos = 0;
        uint64_t n = 0;
        float dcAvg = 0, powerAvg = 0;

        std::vector<AfskSlicer> slicers;
        struct Recent { uint16_t crc; uint64_t at; };
        std::vector<Recent> recent;
    };
}
