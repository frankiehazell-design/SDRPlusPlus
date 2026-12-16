#pragma once
#include "common.h"

// GPS L1 C/A acquisition (1575.42 MHz, needs an active antenna and bias-tee or LNA). Every few seconds a 4 ms
// snapshot is searched for all 32 satellites: FFT circular correlation with each C/A code over +-6 kHz of Doppler
// in 500 Hz steps, 4 one-millisecond correlations added. The work is spread over later process() calls so the DSP
// thread never stalls. Shows which satellites are heard, their strength (C/N0), Doppler and code phase.
// Positions need the navigation message and tracking loops: not done here.
namespace util {
    namespace gps {
        const double RATE = 2.048e6;
        std::vector<int> caCode(int prn);   // 1023 chips, 0/1
        struct Sat {
            int prn;
            double cn0, dopplerHz, codePhaseChips;
        };
    }

    class GpsMode : public Mode {
    public:
        GpsMode();
        double iqRate() const { return gps::RATE; }
        void reset() override;
        void process(const cf* iq, int n) override;
        std::string status() override;
        // Run a whole search on the current snapshot at once (tests)
        void finishNow();
        std::vector<gps::Sat> lastResult;

    private:
        void work(int units);
        void report();

        static const int N = 2048, MS = 4, DOP = 13;   // dopplers: -6..+6 kHz in whole bins, two half-bin offsets
        std::vector<std::vector<cf>> codeFft;           // conj(FFT(code)), per PRN
        std::vector<cf> snap;
        std::vector<std::vector<cf>> X;                 // [ms * 2 + half] FFT of the snapshot blocks
        int state = 0;                                  // 0 capturing, 1 searching, 2 waiting
        int64_t waitLeft = 0;
        int unit = 0;                                   // next (prn, doppler) to search
        std::vector<float> acc;
        std::vector<gps::Sat> found;
        float bestPeak = 0, bestMean = 0;
        int bestDop = 0, bestPhase = 0;
        int scans = 0;
        std::vector<cf> tmp;
    };
}
