#pragma once
#include "common.h"
#include "sondes.h"

// D-STAR (GMSK, 4800 bit/s). Each transmission starts with a radio header: bit sync, the frame sync
// 111011001010000, then 660 bits (41 bytes, rate-1/2 K=3 convolutional code, interleaved, scrambled with
// x^7 + x^4 + 1). The header names the station (MY), who it calls (UR) and the repeaters (RPT1, RPT2), with a
// CRC. Amateur callsigns are public; voice is not decoded.
namespace util {
    namespace dstar {
        struct Header {
            uint8_t flags[3] = {};
            std::string rpt2, rpt1, ur, my, suffix;
        };
        // 41 bytes with the CRC filled in
        std::vector<uint8_t> headerBytes(const Header& h);
        // Bits as sent, after the frame sync (660)
        std::vector<uint8_t> encodeHeader(const Header& h);
        bool decodeHeader(const uint8_t* bits660, Header& h);
        uint16_t crc(const uint8_t* b, int n);
    }

    class DstarMode : public Mode {
    public:
        DstarMode();
        double iqRate() const { return 48000.0; }
        void reset() override;
        void process(const cf* iq, int n) override;
        std::string status() override;

    private:
        SymbolSlicer slicer;
        uint32_t sh = 0;
        bool inHeader = false, inverted = false;
        std::vector<uint8_t> bits;
        int headers = 0, failed = 0;
        std::string last;
    };
}
