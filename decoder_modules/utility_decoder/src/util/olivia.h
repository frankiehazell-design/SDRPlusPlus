#pragma once
#include "common.h"

// Olivia and Contestia (Pawel Jalocha's MFSK modes, as in fldigi): T tones across B Hz, B/T baud. Each block of
// 64 symbols (Olivia) or 32 (Contestia) carries log2(T) characters, each spread by a Walsh-Hadamard code over the
// whole block and scrambled, so a character survives most of its symbols being lost. Tone = Gray code of the symbol.
// Olivia sends 7-bit ASCII; Contestia a 6-bit upper-case set. Amateur keyboard chat, so text is shown.
namespace util {
    namespace olivia {
        struct Params {
            bool contestia;
            int tones, bandwidth;
            int bitsPerSymbol() const;
            int symbolsPerBlock() const { return contestia ? 32 : 64; }
            double baud() const { return (double)bandwidth / tones; }
        };
        // Encode bitsPerSymbol characters to symbolsPerBlock symbols (0..tones-1, before Gray coding)
        void encodeBlock(const Params& p, const uint8_t* chars, uint8_t* symbols);
        // Soft bits [symbolsPerBlock][bitsPerSymbol] (positive: 1) -> characters; returns signal-to-noise
        double decodeBlock(const Params& p, const float* soft, uint8_t* chars);
        // Tone index for a symbol
        inline int toneOf(int symbol) { return symbol ^ (symbol >> 1); }
    }

    class OliviaMode : public Mode {
    public:
        OliviaMode(bool contestia, int tones, int bandwidth);
        double iqRate() const { return rate; }
        void reset() override;
        void process(const cf* iq, int n) override;
        std::string status() override;

    private:
        void symbolAt(int phase);
        void flush(bool force);
        olivia::Params p;
        double rate;
        int N;                      // samples a symbol: 2 * tones
        int F;                      // frequency offsets searched (half-tone steps)
        std::vector<cf> hist;       // last 2 symbols of samples
        long long count = 0;
        std::vector<float> win;
        // Per (time phase, frequency offset): ring of soft bits for the last block
        struct Track {
            std::vector<float> soft;   // symbolsPerBlock * bits, ring
            int pos = 0, filled = 0;
            std::vector<double> snr;   // averaged block SNR for each alignment (symbol index mod block)
        };
        std::vector<Track> tracks;
        int symIndex[4] = { 0, 0, 0, 0 };
        int best = -1, bestAlign = -1;
        double bestSnr = 0;
        std::string line;
        int idleBlocks = 0;
        long long lastEnd = -1;
        int chars = 0;
    };
}
