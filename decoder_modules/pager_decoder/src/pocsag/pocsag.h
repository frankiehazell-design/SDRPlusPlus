#pragma once
#include <complex>
#include <cstdint>
#include <functional>
#include <vector>

// POCSAG paging receiver (metadata only).
//
// Input: complex baseband with the POCSAG channel at 0 Hz. All three speeds (512, 1200, 2400 baud) are searched at
// once. Output: one Page per address (capcode, function bits, number of message codewords). Message contents are
// never decoded: pages are personal.
//
// Codewords use the same BCH(31,21) + even parity code as FLEX, sent most significant bit first.
namespace pocsag {
    struct Page {
        uint32_t capcode = 0;     // 18 address bits from the codeword and 3 from its frame position
        int function = 0;         // 0-3; by convention 0 numeric, 3 alphanumeric, 1-2 tone/other
        int messageWords = 0;     // message codewords after the address (0 = tone only)
        int baud = 0;
        bool complete = true;     // false if sync was lost before the message ended
        int corrected = 0;        // bits corrected in this page's codewords
    };

    struct Stats {
        uint64_t transmissions = 0, batches = 0, codewords = 0, codewordsOk = 0, pages = 0;
        uint64_t badBatches = 0;   // fewer than MIN_GOOD_CODEWORDS readable: no pages taken from them
    };

    // The 32 bits of a codeword for 21 information bits (bit 20 is the flag: 0 address, 1 message), MSB first
    uint32_t encodeCodeword(uint32_t info21);
    // Corrects up to 2 bit errors; returns the 21 information bits or -1
    int32_t decodeCodeword(uint32_t cw, const float* rel = nullptr, int* corrected = nullptr);

    const uint32_t SYNC = 0x7CD215D8u;
    const uint32_t IDLE = 0x7A89C197u;
    // A batch needs this many of its 16 codewords readable before pages are taken from it
    const int MIN_GOOD_CODEWORDS = 10;

    class Receiver {
    public:
        explicit Receiver(double sampleRate);
        void reset();
        void process(const std::complex<float>* x, size_t n);

        std::function<void(const Page&)> onPage;
        std::function<void(int baud)> onBatch;   // each batch received (for a "signal present" display)
        const Stats& stats() const { return st; }

    private:
        struct Rate {
            int baud;
            double sps;
            int phases;
            std::vector<uint32_t> reg;
            std::vector<float> dc;
            std::vector<int> filled;
            bool cand = false;   // best sync candidate within one symbol
            size_t candN = 0;      // first hit (the window runs one symbol from here)
            size_t candBest = 0;   // sample of the best hit
            int candErr = 99;
            bool candInv = false;
            float candEye = 0;
        };
        float avg(double centre, double width) const;
        float toneMag(double centre, double width, double hz) const;
        void search(Rate& r, size_t n);
        bool startLock(Rate& r, size_t n, bool inv);
        void decodeBatch();
        void flushPage(bool complete);
        void trim();

        double fs;
        std::vector<Rate> rates;
        std::complex<float> prev = { 1, 0 };
        std::vector<std::complex<double>> cum;   // prefix sums of x[n] * conj(x[n-1])
        std::vector<std::complex<float>> iq;
        size_t base = 0, total = 0;

        // Lock
        bool locked = false;
        int lockRate = 0;
        double syncEnd = 0;      // centre of the last bit of the most recent sync word (absolute samples)
        double f1 = 0, f0 = 0;   // tone frequencies of bit 1 and bit 0
        size_t resumeAt = 0;     // no new sync search before this sample

        // Page being assembled (it may run over several batches)
        bool inPage = false;
        Page cur;
        Stats st;
    };
}
