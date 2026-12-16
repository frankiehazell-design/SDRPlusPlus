#pragma once
#include "common.h"

// Measures PSK transmissions whose contents are not decoded here: Iridium (25 kBd DE-QPSK bursts), Inmarsat-C
// (1200 Bd BPSK, continuous from the land stations) and HFDL (1800 Bd PSK bursts on HF). For each burst, or each
// second of a continuous carrier: length, symbol rate (the line at the symbol rate in |x|^2), PSK order (the
// strongest of the x^2, x^4 and x^8 carrier lines) and frequency offset. That tells the signal apart from others
// and shows whether it is strong enough; reading the messages needs the full decoder chains.
namespace util {
    class PskBurstMode : public Mode {
    public:
        PskBurstMode(const char* name, double rate, double baud, bool continuous, int expectOrder);
        double iqRate() const { return rate; }
        void reset() override;
        void process(const cf* iq, int n) override;
        std::string status() override;

        struct Result {
            double seconds = 0, baud = 0, offsetHz = 0, snrDb = 0;
            int order = 0;   // 2, 4, 8, or 0 when no line stood out
        };
        static Result analyse(const std::vector<cf>& x, double rate, double baudGuess);

    private:
        void burstDone();
        std::string name;
        double rate, baud;
        bool continuous;
        int expectOrder;
        double floorPow = -1, lastEmit = -1e9, t = 0, smooth = 0;
        std::vector<cf> burst;
        int quiet = 0, bursts = 0, matching = 0;
        int64_t warm = 0;
        std::string last;
    };
}
