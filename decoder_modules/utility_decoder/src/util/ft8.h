#pragma once
#include "common.h"
#include <set>

// FT8 and FT4 (amateur weak-signal modes) with ft8_lib's decoder (MIT, Karlis Goba; in src/ft8lib). The VFO sits
// 1.5 kHz above the dial frequency, so the audio passband (0-3 kHz) is the -1.5..+1.5 kHz of the baseband.
// Slots are aligned to UTC: 15 s (FT8) or 7.5 s (FT4). Messages are public amateur exchanges: callsigns,
// locators and signal reports.
namespace util {
    void fft(std::vector<std::complex<float>>& a);   // in place, radix 2

    class FtxMode : public Mode {
    public:
        explicit FtxMode(bool ft4);
        static double iqRate(bool ft4);
        void reset() override;
        void process(const cf* iq, int n) override;
        std::string status() override;
        // UTC seconds (with fraction) at the next sample: for files and tests; live, the system clock is used
        void setTime(double utc);
        // Decode one slot's worth of audio (starting at the slot boundary): for tests
        int decodeSlot(const std::vector<float>& audio);

    private:
        bool ft4;
        double rate, slotSec;
        int slotLen;
        double sampleUtc = -1;     // UTC of the next sample
        bool fixedTime = false;
        std::vector<float> slot;   // audio since the current slot began
        double slotStart = -1;
        double mixPh = 0;
        Biquad lpI[2], lpQ[2];   // keep only -1.5..+1.5 kHz, so the audio has no mirror-image noise
        int lastCount = 0, slots = 0;
    };
}
