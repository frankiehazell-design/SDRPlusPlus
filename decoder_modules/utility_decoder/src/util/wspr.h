#pragma once
#include "common.h"

// WSPR (weak signal propagation reporter beacons): 162 4-FSK symbols at 12000/8192 baud, 1.46 Hz apart, in two
// minute slots starting one second after each even minute. 50 data bits (callsign, locator, power) under a K=32,
// rate 1/2 convolutional code, interleaved by bit-reversed index and merged with a fixed sync vector.
// Encoding as in JTEncode (Jason Milldrum, GPL) and the G4JNT notes; decoding written here (Fano sequential).
// Only standard (type 1) messages are named: a callsign of up to 6 characters, a 4-character locator, power.
// The VFO sits 1.5 kHz above the dial frequency, so the WSPR window (1400-1600 Hz audio) is -100..+100 Hz.
namespace util {
    namespace wspr {
        const double RATE = 375.0;        // samples a second: 256 per symbol
        const int SPS = 256;
        const int NSYM = 162;
        extern const uint8_t SYNC[NSYM];
        // Pack a type 1 message to 162 channel symbols (0..3); false if it is not a type 1 message
        bool encode(const std::string& call, const std::string& grid, int dbm, uint8_t symbols[NSYM]);
        // 162 soft bits (positive: 1) in channel order -> call, grid, dBm
        bool decodeSoft(const float soft[NSYM], std::string& call, std::string& grid, int& dbm, int& cycles);
    }

    class WsprMode : public Mode {
    public:
        static const double IQ_RATE;
        WsprMode();
        void reset() override;
        void process(const cf* iq, int n) override;
        std::string status() override;
        void setTime(double utc);
        // Search and decode a slot's worth of baseband starting at the even minute: for tests
        int decodeSlot(const std::vector<cf>& x);

    private:
        double sampleUtc = -1;
        bool fixedTime = false;
        std::vector<cf> slot;
        double slotStart = -1;
        bool decoded = false;
        int slots = 0, lastCount = 0;
    };
}
