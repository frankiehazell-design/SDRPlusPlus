#pragma once
#include "common.h"
#include "afsk.h"

// Radiosondes other than the RS41 (which the Radiosonde Decoder handles): Meteomodem M10 and M20, Graw DFM-06/09/17,
// InterMet iMet-1/iMet-4. Frame layouts from rs1729's RS decoders (m10mod.c, mXXmod.c, dfm09mod.c, imet1rs_dft.c).
// Weather balloons broadcast their position for anyone to track: the serial number and position are shown.
namespace util {
    namespace sonde {
        uint16_t checkM10(const uint8_t* b, int n);
        // For the tests: symbols as sent
        std::vector<uint8_t> mxxSymbols(const std::vector<uint8_t>& frame);   // sync header + biphase-mark frame
        std::vector<uint8_t> dfmSymbols(const std::vector<uint8_t>& conf7, const std::vector<uint8_t>& dat1, const std::vector<uint8_t>& dat2);
        // DFM: 13 data nibbles for a data block
        std::vector<uint8_t> dfmBlock(int id, uint32_t a, uint16_t b);
        std::vector<uint8_t> imetGps(float lat, float lon, int altM, int sats, int h, int m, int s);
        std::vector<int> uartBits(const std::vector<uint8_t>& bytes);   // 8N1, LSB first
    }

    // Symbol slicer for FM-demodulated NRZ symbols with a clock locked to the transitions
    class SymbolSlicer {
    public:
        SymbolSlicer(double rate, double symRate, double cutoffHz);
        int push(cf x);   // 0/1 when a symbol is ready, -1 otherwise
        void reset();

    private:
        double sps;
        FmDemod fm;
        Biquad lp[2];
        double dc = 0, phase = 0;
        int prev = 0;
    };

    class MxxMode : public Mode {
    public:
        explicit MxxMode(bool m20);
        double iqRate() const { return 96000.0; }
        void reset() override;
        void process(const cf* iq, int n) override;
        std::string status() override;

    private:
        void frame();
        bool m20;
        SymbolSlicer slicer;
        uint64_t sh = 0;
        std::vector<uint8_t> sym;
        bool inFrame = false;
        bool inverted = false;
        int frames = 0, shown = 0;
        std::string last;
    };

    class DfmMode : public Mode {
    public:
        DfmMode();
        double iqRate() const { return 50000.0; }
        void reset() override;
        void process(const cf* iq, int n) override;
        std::string status() override;

    private:
        void frame();
        void dataBlock(const std::vector<uint8_t>& nib);
        SymbolSlicer slicer;
        uint64_t sh = 0;
        std::vector<uint8_t> sym;
        bool inFrame = false, inverted = false;
        int posMode = 2;
        double lat = 0, lon = 0, alt = 0;
        int got = 0;   // bits: lat, lon, alt
        int frames = 0, fixes = 0;
        std::string last;
    };

    class ImetMode : public Mode {
    public:
        ImetMode();
        double iqRate() const { return 48000.0; }
        void reset() override;
        void process(const cf* iq, int n) override;
        std::string status() override;

    private:
        void byte(uint8_t b);
        FmDemod fm;
        Afsk1200 afsk;
        int state = -1, nbits = 0;
        unsigned cur = 0;
        std::vector<uint8_t> buf;
        int packets = 0, shown = 0;
        std::string last;
    };
}
