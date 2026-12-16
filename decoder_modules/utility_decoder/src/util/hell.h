#pragma once
#include "common.h"

// Feld Hell: text sent as a picture. An on-off keyed carrier paints columns of 14 pixels (a 7-dot font, each dot two
// pixels tall), bottom to top, 17.5 columns a second (245 pixels a second). It is read by eye, so the mode saves each
// stretch of signal as a picture, two copies of the column stacked as on a Hellschreiber tape (that way slanted text
// from a small timing error stays readable), in utility/hell_YYYYMMDD_HHMMSS.png.
namespace util {
    bool writePngGrey(const std::string& path, const std::vector<uint8_t>& px, int w, int h);

    class HellMode : public Mode {
    public:
        static const double IQ_RATE;
        HellMode();
        void reset() override;
        void process(const cf* iq, int n) override;
        std::string status() override;
        // The last finished strip (columns x 14 pixels, 0..255, row 0 at the top)
        const std::vector<uint8_t>& lastStrip() const { return strip; }
        int lastColumns() const { return stripCols; }

    private:
        void finish();
        Biquad lpI[2], lpQ[2];
        double peak = 1, floor = 0;
        float recent[245];
        int recentPos = 0, recentN = 0;
        double acc = 0;
        int accN = 0, row = 0;
        uint8_t col[14];
        std::vector<uint8_t> cols;   // columns so far, 14 each
        int quietCols = 0, activeCols = 0;
        std::vector<uint8_t> strip;
        int stripCols = 0, strips = 0;
        std::string lastFile;
    };
}
