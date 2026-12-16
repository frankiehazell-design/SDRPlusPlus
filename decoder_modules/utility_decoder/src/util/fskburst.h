#pragma once
#include "common.h"

// Bursts of fast 2-FSK (tens to hundreds of kbit/s): found by power above the noise floor, demodulated with a
// frequency discriminator and cut into chips by a clock that locks to the transitions. Used by wM-Bus and Z-Wave.
namespace util {
    class FskBurstSlicer {
    public:
        FskBurstSlicer(double rate, double chipRate);
        void reset();
        void process(const cf* iq, int n);
        // Chips of one burst (higher tone = 1), and its signal-to-noise ratio
        std::function<void(const std::vector<uint8_t>& chips, double snrDb)> onBurst;
        double thresholdDb = 8.0;

    private:
        void finish();
        double rate, sps;
        FmDemod fm;
        double noise = -1, avg = 0, sig = 0;
        long long n = 0;
        bool in = false;
        int quiet = 0;
        std::vector<float> freq;
    };
}
