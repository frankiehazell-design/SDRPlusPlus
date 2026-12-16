#pragma once
#include "common.h"

// MFSK16 and MFSK32 (IZ8BLY, as in fldigi): 16 tones, tone spacing = baud (15.625 or 31.25). Text in the MFSK
// varicode (codes start with 1, contain no 00, and end in 00), a K=7 rate 1/2 convolutional code (0x6D, 0x4F),
// a 4x4 diagonal interleaver 10 deep, 4 bits a symbol, Gray coded to a tone. Amateur keyboard chat.
namespace util {
    namespace mfsk {
        // Bits for a string (varicode then convolutional code), and back
        std::vector<int> encodeBits(const std::string& text);
        // Interleaver (fldigi interleave.cxx): forward when sending, reverse when receiving
        template <class T>
        class Interleaver {
        public:
            Interleaver(int size, int depth, bool forward) : size(size), depth(depth), fwd(forward), t((size_t)size * size * depth, T(0)) {}
            void symbols(T* s) {
                for (int k = 0; k < depth; k++) {
                    for (int i = 0; i < size; i++) {
                        for (int j = 0; j < size - 1; j++) { at(k, i, j) = at(k, i, j + 1); }
                    }
                    for (int i = 0; i < size; i++) { at(k, i, size - 1) = s[i]; }
                    for (int i = 0; i < size; i++) { s[i] = fwd ? at(k, i, size - i - 1) : at(k, i, i); }
                }
            }
        private:
            T& at(int k, int i, int j) { return t[(size_t)size * size * k + (size_t)size * i + j]; }
            int size, depth;
            bool fwd;
            std::vector<T> t;
        };
        // Symbols (0..15, before Gray coding) for a string, as sent
        std::vector<int> encodeSymbols(const std::string& text);
        inline int gray(int s) { return s ^ (s >> 1); }
    }

    class MfskMode : public Mode {
    public:
        explicit MfskMode(double baud);
        double iqRate() const { return 32.0 * baud; }
        void reset() override;
        void process(const cf* iq, int n) override;
        std::string status() override;

    private:
        struct Track;
        void symbolAt(int phase);
        void decoded(Track& tr, int bit);
        void flush();
        double baud;
        int N, F;
        std::vector<cf> hist;
        long long count = 0;
        struct Viterbi {
            double m[64];
            uint64_t path[64];
            double quality = 0;
            int bits = 0;
            void reset();
            int step(float s1, float s2);   // returns a decoded bit (40 steps late) or -1
        };
        struct Track {
            Track() : il(4, 10, false) {}
            mfsk::Interleaver<float> il;
            float pending = 0;
            int npend = 0;
            Viterbi vit[2];
            float half = 0;            // the extra bit for the second pairing
            bool haveHalf = false;
            double conc = 0;           // averaged tone concentration
            unsigned shreg = 1;
        };
        std::vector<Track> tracks;
        int best = -1;
        std::string line;
        int quiet = 0;
        int chars = 0;
    };
}
