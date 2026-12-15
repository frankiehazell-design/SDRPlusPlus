#pragma once
#include <atomic>
#include <complex>
#include <cstdint>
#include <functional>
#include <vector>

namespace ais {
    // Input: complex baseband at 96 kHz centred on 162.000 MHz.
    // Channel A (87B, 161.975 MHz) sits at -25 kHz and channel B (88B, 162.025 MHz) at +25 kHz.
    const double SAMPLE_RATE = 96000.0;
    const double CHANNEL_OFFSET = 25000.0;
    const double BAUD = 9600.0;

    struct Frame {
        std::vector<uint8_t> payload;   // without FCS, payload bits MSB first
        int bits = 0;
        char channel = 'A';
        float levelDb = 0;
        float freqOffsetHz = 0;
    };

    class Hdlc {
    public:
        // One NRZI level per bit; calls onFrame with the bytes (FCS included) of every frame with a good CRC
        void push(int level);
        void reset();
        std::function<void(const std::vector<uint8_t>&)> onFrame;

    private:
        int prev = 0;
        uint32_t shreg = 0;
        int ones = 0;
        bool inFrame = false;
        std::vector<uint8_t> bits;
    };

    class Channel {
    public:
        Channel(double offsetHz, char name);
        // in: 96 kHz samples; calls emit for each new frame
        void process(const std::complex<float>* in, int count);
        void reset();

        std::function<void(Frame&)> emit;
        char name;
        std::atomic<float> levelDb { -100.0f };
        std::atomic<float> freqOffsetHz { 0.0f };

    private:
        void onBits(const std::vector<uint8_t>& bytes, int phase);

        double phaseInc;
        double phase = 0;
        std::vector<float> taps;
        std::vector<std::complex<float>> hist;
        int histPos = 0;
        int decim = 0;

        std::complex<float> lastSample { 1, 0 };
        float dc = 0;
        bool inBurst = false;
        int burstSamples = 0;
        float dcSum = 0;
        float powerAvg = 0, noiseFloor = 1.0f;
        float smooth[5] = { 0, 0, 0, 0, 0 };
        uint64_t sampleIndex = 0;   // at 48 kHz

        Hdlc hdlc[5];
        float burstLevel = 0;

        // Duplicate suppression across the five sample phases
        struct Recent { uint16_t crc; uint64_t at; };
        std::vector<Recent> recent;
    };

    class Demodulator {
    public:
        Demodulator();
        void process(const std::complex<float>* in, int count);
        void reset();

        std::function<void(Frame&)> onFrame;
        Channel chA, chB;
        std::atomic<uint64_t> frames { 0 };
    };
}
