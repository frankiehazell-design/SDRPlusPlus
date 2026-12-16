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

    // 9600 bit/s G3RUH packet: FSK straight from the FM discriminator, scrambled with x^17 + x^12 + 1 (the
    // receiver's descrambler undoes it whatever the starting state), then NRZI and HDLC as for 1200 Bd
    const double G3RUH_BAUD = 9600.0;
    class G3ruhSlicer {
    public:
        explicit G3ruhSlicer(double baud = G3RUH_BAUD);   // 9600, or 4800 as some satellites use
        void push(float audio);
        void reset();
        // For tests: scramble a bit stream (after NRZI) as a G3RUH modem sends it
        static std::vector<int> scramble(const std::vector<int>& levels);
        Hdlc hdlc;

    private:
        double baud;
        double b0, b1, b2, a1, a2;   // low-pass at 0.625 x the bit rate
        double z1 = 0, z2 = 0;
        double dc = 0, last = 0, bitPhase = 0;
        uint32_t sr = 0;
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
        std::atomic<uint64_t> frames { 0 }, frames9600 { 0 };   // frames9600: 9600 and 4800 Bd
        std::atomic<float> levelDb { -100.0f };

    private:
        void frameFound(const std::vector<uint8_t>& bytes, bool fast);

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
        G3ruhSlicer g3ruh { 9600.0 }, g3ruh4800 { 4800.0 };
        struct Recent { uint16_t crc; uint64_t at; };
        std::vector<Recent> recent;
    };
}
