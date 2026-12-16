#pragma once
#include "common.h"
#include <deque>

// Tone signalling heard over FM (and AM for the ELT): DTMF, 5-tone selcall, 121.5 MHz ELT swept tone.
namespace util {
    // Every 10 ms: the strongest tone in 250..3100 Hz over the last 20 ms, to about 1 Hz, and how much of the
    // audio's energy it holds (1 = a pure tone)
    class ToneTracker {
    public:
        explicit ToneTracker(double rate);
        void reset();
        // Returns true when a new 10 ms result is ready
        bool push(float x);
        double freq = 0, purity = 0, level = 0;
        static const int HOP_MS = 10;

    private:
        double rate;
        int hop, win, fill = 0;
        std::vector<float> buf;
        void analyse();
    };

    class DtmfMode : public Mode {
    public:
        static const double IQ_RATE;
        DtmfMode();
        void reset() override;
        void process(const cf* iq, int n) override;
        std::string status() override;
        // The digits as shown: runs of 7 or more digits are hidden, since they are likely phone numbers
        static std::string shown(const std::string& digits);

    private:
        void block();
        FmDemod fm;
        DcBlock dc;
        std::vector<float> buf;
        int fill = 0, hopFill = 0;
        char last = 0, cur = 0;
        int curRun = 0, silentHops = 0;
        std::string seq;
    };

    struct SelcallSystem {
        const char* name;
        double tones[16];   // digits 0-9, A-F (Hz)
        int repeat;         // index of the repeat tone, or -1
    };
    const std::vector<SelcallSystem>& selcallSystems();

    class SelcallMode : public Mode {
    public:
        static const double IQ_RATE;
        SelcallMode();
        void reset() override;
        void process(const cf* iq, int n) override;
        std::string status() override;
        // Name a run of tones (Hz, ms): system and digits, or false
        static bool decode(const std::vector<double>& f, const std::vector<int>& ms, std::string& system, std::string& digits);

    private:
        void tone(double f, double purity);
        void endRun();
        void endSequence();
        FmDemod fm;
        DcBlock dc;
        ToneTracker tt;
        double runF = 0;
        int runHops = 0, gapHops = 0, quietHops = 0;
        std::vector<double> runFs;
        std::vector<double> seqF;
        std::vector<int> seqMs;
        std::string lastText;
    };

    // 121.5 MHz emergency locator transmitters (old analogue type) and 243 MHz military beacons: AM with a tone
    // sweeping down by 700 Hz or more, 2 to 4 times a second
    class EltMode : public Mode {
    public:
        static const double IQ_RATE;
        EltMode();
        void reset() override;
        void process(const cf* iq, int n) override;
        std::string status() override;

    private:
        void tone(double f, double purity);
        DcBlock dc;
        ToneTracker tt;
        std::deque<double> fs;      // last 3 s of 10 ms tone estimates (0 = none)
        int hopsSinceEvent = 1 << 20;
        int sweepsNow = 0;
    };
}
