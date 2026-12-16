#pragma once
#include "common.h"

// NOAA HRPT (1698-1707 MHz): 665.4 kbit/s split-phase (Manchester) data phase-modulating the carrier. Six minor
// frames a second, each 11090 ten-bit words starting with the sync 0x284 0x16F 0x35C 0x19D 0x20F 0x095; words
// 750-10989 are the AVHRR's 2048 pixels x 5 channels. Channel 2 (near infrared) is saved as a picture, one line
// per frame, in utility/hrpt_*.png. Receiving it needs a dish or helix that tracks the satellite.
namespace util {
    namespace hrpt {
        const int WORDS = 11090, PIXELS = 2048;
        const double BITRATE = 665400.0;
        extern const uint16_t SYNC[6];
        // For the tests: one frame's words with AVHRR channel values given by f(pixel, channel)
        std::vector<uint16_t> frameWords(int line, uint16_t (*f)(int, int, int));
    }

    class HrptMode : public Mode {
    public:
        HrptMode();
        ~HrptMode();
        double iqRate() const { return 2400000.0; }
        void reset() override;
        void process(const cf* iq, int n) override;
        std::string status() override;
        std::vector<std::vector<uint16_t>> lines;   // channel 2, 10-bit values
#ifdef HRPT_DEBUG
        std::vector<uint8_t> dbgBits;
#endif

    private:
        void bit(int b);
        void frameDone();
        void save();

        double rate = 2400000.0;
        // Carrier PLL
        double ncoPh = 0, ncoFreq = 0;
        bool acquired = false;
        std::vector<cf> coarse;
        // Bit timing on the phase signal
        double prevD = 0, t = 0, bitPos = 0;   // bitPos: time within the bit, in samples
        double acc1 = 0, acc2 = 0, midFrac = 0;
        bool midPending = false;
        int64_t n = 0;
        uint64_t sh = 0;
        bool inFrame = false, inverted = false;
        std::vector<uint16_t> words;
        int wordBits = 0;
        uint16_t cur = 0;
        int frames = 0;
        std::string file;
    };
}
