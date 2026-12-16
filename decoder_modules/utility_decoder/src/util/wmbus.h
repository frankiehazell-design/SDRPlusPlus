#pragma once
#include "common.h"
#include "fskburst.h"

// Wireless M-Bus (EN 13757-4) utility meters. Modes C and T at 868.95 MHz (100 kbit/s; T is 3-out-of-6 coded),
// mode S at 868.3 MHz (32.768 kchip/s Manchester). Frame layout and CRC (0x3D65) as in rtl_433's m_bus.c.
// Only the manufacturer, the meter type and its version are shown: the meter's ID and its readings are not.
namespace util {
    namespace wmbus {
        // A telegram's bytes (format A with block CRCs, or format B) -> manufacturer, type, version; false if a CRC fails
        bool parseA(const std::vector<uint8_t>& b, std::string& manuf, int& type, int& version, int& len);
        bool parseB(const std::vector<uint8_t>& b, std::string& manuf, int& type, int& version, int& len);
        std::string typeName(int t);
        std::string manufName(const std::string& code);
        uint16_t crc(const uint8_t* b, int n);
        // For the tests: the chips a meter sends
        std::vector<uint8_t> chipsC(const std::vector<uint8_t>& frame, bool formatB);
        std::vector<uint8_t> chipsT(const std::vector<uint8_t>& frame);
        std::vector<uint8_t> chipsS(const std::vector<uint8_t>& frame);
        // Format A frame from block 1 (10 bytes) and user data: CRCs added
        std::vector<uint8_t> frameA(const std::vector<uint8_t>& block1, const std::vector<uint8_t>& data);
    }

    class WmbusMode : public Mode {
    public:
        explicit WmbusMode(bool modeS);
        double iqRate() const { return modeS ? 327680.0 : 800000.0; }
        void reset() override;
        void process(const cf* iq, int n) override;
        std::string status() override;

    private:
        void burst(const std::vector<uint8_t>& chips, double snr);
        bool modeS;
        FskBurstSlicer slicer;
        int bursts = 0, frames = 0;
        std::string last;
    };
}
