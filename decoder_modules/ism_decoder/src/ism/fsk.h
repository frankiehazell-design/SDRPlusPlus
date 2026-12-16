#pragma once
#include "devices.h"
#include <complex>
#include <cstdint>
#include <functional>
#include <vector>

namespace ism {
    // One FSK burst, sliced to bits (PCM: one bit per bit period, the higher tone = 1)
    struct FskBurst {
        std::vector<uint8_t> bits;
        int bitUs = 0;
        double freqOffsetHz = 0, deviationHz = 0, rssiDb = 0, snrDb = 0;
        int64_t endSample = 0;   // detector sample count when the burst ended
    };

    // Finds bursts by power, then demodulates them with a frequency discriminator. The bit rate is measured
    // from the shortest common run length (the 1010... preamble), so any rate from about 2 to 60 kbit/s works.
    class FskDetector {
    public:
        void process(const std::complex<float>* in, int count);
        void reset();
        std::function<void(const FskBurst&)> onBurst;
        float thresholdDb = 6.0f;

    private:
        void finish();
        double noise = 1e-6;
        bool learned = false, inBurst = false;
        int64_t n = 0;
        int quiet = 0;
        float avg[16] = {};
        double avgSum = 0, sigSum = 0;
        int ai = 0;
        std::complex<float> last { 0, 0 };
        std::vector<float> freq;
        std::vector<double> learnBuf;
    };

    // Timing evidence that one transmitter repeated the same FSK frame, as key fobs and car keys do on each
    // press: frames repeated inside one burst, or bursts up to 0.5 s apart on the same channel. It never
    // identifies the device or whether its code rolls; callers show only these numbers, never the bits.
    struct FskRemote {
        int bits = 0, repeats = 0, bitUs = 0, deviationHz = 0;
        bool newPress = false;   // first report for this group of frames
    };
    // Frame length and count when one burst holds the same frame back to back (bits = 0 if not)
    FskRemote repeatedFrame(const std::vector<uint8_t>& bits);
    class FskRemoteTracker {
    public:
        FskRemote add(const FskBurst& b);
        void reset() { recent.clear(); }

    private:
        struct Frame {
            std::vector<uint8_t> body;
            int64_t end;
            double freq, dev;
            int bitUs, repeats;
        };
        std::vector<Frame> recent;
    };

    // Slices a frequency track (Hz per sample) to bits; returns false if it does not look like 2-FSK
    bool sliceFsk(const std::vector<float>& freqHz, FskBurst& out);

    // Known FSK sensors (all start with ...AAAA 2DD4): Fine Offset WH31E/WH32 family, LaCrosse TX29/TX35 IT+,
    // Bresser 5-in-1 and 6-in-1 weather stations
    std::vector<Reading> decodeFskDevices(const FskBurst& b);

    // Helpers shared with the tests
    uint8_t crc8(const uint8_t* b, int n, uint8_t poly, uint8_t init);
    uint16_t lfsrDigest16(const uint8_t* msg, int bytes, uint16_t gen, uint16_t key);
}
