#pragma once
#include <atomic>
#include <complex>
#include <cstdint>
#include <functional>
#include <vector>

// Mode S pulse-position demodulator. Input: complex baseband at 4 MHz centred on 1090 MHz.
// Mode S: 8 us preamble (pulses at 0, 1, 3.5 and 4.5 us), then 56 or 112 bits of 1 us each;
// a pulse in the first half of a bit period is a 1, in the second half a 0.

namespace adsb {
    constexpr double SAMPLE_RATE = 4e6;

    struct Frame {
        uint8_t data[14];
        int bits;
        float levelDb;     // pulse amplitude in dBFS
        uint64_t sample;   // position in the input stream
        int fixedBit;      // bit repaired by error correction, or -1
    };

    class Demodulator {
    public:
        // Return true from isKnown for addresses seen recently in DF11/17/18 messages; used to
        // accept replies whose address is only recoverable from their parity.
        std::function<bool(uint32_t)> isKnown;
        std::function<void(const Frame&, uint32_t addressFromParity)> onFrame;

        void reset();
        void process(const std::complex<float>* in, int count);

        std::atomic<uint64_t> framesOk { 0 };
        std::atomic<uint64_t> framesFixed { 0 };
        std::atomic<uint64_t> preambles { 0 };
        std::atomic<float> noiseDb { -100.0f };

    private:
        bool tryDecode(size_t pos);

        std::vector<float> mag;
        uint64_t magStart = 0;   // stream position of mag[0]
        float noise = 1e-3f;
    };
}
