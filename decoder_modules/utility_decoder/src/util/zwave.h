#pragma once
#include "common.h"
#include "fskburst.h"

// Z-Wave (ITU-T G.9959) home automation. Europe: 868.42 MHz for R1 (9.6 kbit/s Manchester) and R2 (40 kbit/s NRZ),
// 869.85 MHz for R3 (100 kbit/s). After the 0x55 preamble and the 0xF0 start of frame: home ID (4), source node,
// frame control (2), length, destination node, payload, then an XOR checksum (R1, R2) or CRC-16 (R3).
// Shown: the nodes, the frame type and the command class name. The home ID is cut to its last 2 hex digits, and
// payload values are not shown.
namespace util {
    namespace zwave {
        // MPDU (home ID .. checksum) for the tests
        std::vector<uint8_t> frame(uint32_t home, int src, int dst, int type, const std::vector<uint8_t>& payload, bool r3);
        std::vector<uint8_t> chips(const std::vector<uint8_t>& mpdu, int rateClass);   // 1, 2 or 3
        std::string commandClass(int cc);
    }

    class ZwaveMode : public Mode {
    public:
        explicit ZwaveMode(bool r3);
        double iqRate() const { return r3 ? 800000.0 : 400000.0; }
        void reset() override;
        void process(const cf* iq, int n) override;
        std::string status() override;

    private:
        void burst(const std::vector<uint8_t>& chips, double snr, int rateClass);
        bool tryBits(const std::vector<uint8_t>& bits, double snr, int rateClass);
        bool r3;
        FskBurstSlicer s1, s2;   // R1 and R2 (or R3 in s2)
        int frames = 0;
        std::string last;
    };
}
