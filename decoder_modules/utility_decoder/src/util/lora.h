#pragma once
#include "common.h"

// LoRa physical layer: what a packet shows without decoding its contents. The VFO runs at the LoRa bandwidth;
// for each spreading factor (7-12) the signal is dechirped in blocks of 2^SF samples. A preamble shows as the same
// FFT bin over several blocks; the SFD (down-chirps) then gives the timing and frequency offset, which locate the
// two sync-word symbols (0x34 LoRaWAN, 0x2B Meshtastic, 0x12 private networks) and the packet's length in symbols.
// Payloads are not decoded (LoRaWAN and Meshtastic payloads are encrypted anyway).
namespace util {
    namespace lora {
        // For the tests: one packet at 1 sample per chip
        std::vector<cf> packet(int sf, int syncWord, const std::vector<int>& dataSymbols, int preamble = 8);
        std::string networkName(int syncWord);
        std::string meshtasticPreset(int sf, double bw);
    }

    class LoraMode : public Mode {
    public:
        explicit LoraMode(double bw);
        double iqRate() const { return bw; }
        void reset() override;
        void process(const cf* iq, int n) override;
        std::string status() override;

    private:
        struct Det {
            int sf = 7, N = 128;
            std::vector<cf> up, dn;   // reference up-chirp and down-chirp
            int state = 0;            // 0 search, 1 preamble, 2 data, 3 down-chirp seen
            int64_t downStart = 0;
            int downBin = 0;
            int run = 0, lastBin = -1, misses = 0, preBin = 0, preCount = 0;
            int64_t nextSym = 0;      // data: start of the next aligned symbol
            int dataSyms = 0, weak = 0;
            double cfoBins = 0, snr = 0;
            int syncWord = -1;
        };
        // Dechirped block power peak: bin and peak/mean ratio
        void dechirp(const Det& d, int64_t start, bool down, int& bin, double& ratio);
        void block(Det& d);
        void analyse(Det& d, int64_t start, int bd, double TH);
        void finish(Det& d);
        cf at(int64_t i) const { return ring[(size_t)(i & (RING - 1))]; }

        static const int64_t RING = 1 << 17;
        double bw;
        std::vector<cf> ring;
        int64_t total = 0;
        std::vector<Det> dets;
        std::vector<cf> buf;
        int packets = 0;
        std::string last;
    };
}
