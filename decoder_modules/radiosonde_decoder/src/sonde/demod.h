#pragma once
#include "rs41.h"
#include <atomic>
#include <complex>
#include <cstdint>
#include <functional>
#include <vector>

namespace sonde {
    // Input: complex baseband at 48 kHz with the sonde at 0 Hz (10 samples per bit at 4800 Bd)
    const double SAMPLE_RATE = 48000.0;
    const double BAUD = 4800.0;

    class Rs41Demod {
    public:
        Rs41Demod() { reset(); }
        void process(const std::complex<float>* in, int count);
        void reset();

        // Descrambled frame (320 or 518 bytes)
        std::function<void(std::vector<uint8_t>&)> onFrame;
        std::atomic<uint64_t> frames { 0 };
        std::atomic<float> freqOffsetHz { 0 };
        std::atomic<float> levelDb { -100 };

    private:
        void pushBit(int bit);

        std::vector<float> taps;
        std::vector<std::complex<float>> hist;
        int histPos = 0;
        std::complex<float> last { 1, 0 };
        float dc = 0, powerAvg = 0;
        float box[5] = {};
        int boxPos = 0;
        float lastV = 0;
        double bitPhase = 0;

        uint64_t shreg = 0;        // last 64 hard bits, newest in bit 0
        uint64_t headerBits = 0;   // the header as it appears in shreg
        bool inFrame = false;
        bool inverted = false;
        std::vector<uint8_t> raw;
        int bitCount = 0;
        int frameLen = RS41_FRAME_STD;
    };
}
