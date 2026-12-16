#pragma once
#include "common.h"

// ILS localiser (108.10-111.95 MHz, odd tenths) and glideslope (329.15-335.00 MHz): AM carrying 90 Hz and 150 Hz.
// The difference in depth of modulation (DDM) says which side of the course you are; the localiser also sends
// its ident in Morse at 1020 Hz.
namespace util {
    std::string morseLetter(const std::string& code);   // ".-" -> "A", "" when unknown

    // Morse from on/off decisions every 10 ms
    class MorseKeyer {
    public:
        void reset();
        // Returns a finished word when a long gap ends it, else ""
        std::string push(bool on);

    private:
        int run = 0;
        bool state = false;
        std::string code, word;
        double unit = 0;
        std::vector<int> ons;
    };

    class IlsMode : public Mode {
    public:
        static const double IQ_RATE;
        explicit IlsMode(bool glideslope);
        void reset() override;
        void process(const cf* iq, int n) override;
        std::string status() override;
        double m90 = 0, m150 = 0;   // depths of modulation, 0..1, over the last second
        bool carrier = false;

    private:
        void second();
        void identBlock();
        bool gs;
        std::vector<float> env;
        std::vector<float> blk;
        MorseKeyer keyer;
        std::string ident, lastIdent;
        int secondsSinceEvent = 1000;
        double identLevel = 0;
    };
}
