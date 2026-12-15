#pragma once
#include <complex>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

// FLEX paging receiver (metadata only).
//
// Input: complex baseband with the FLEX channel at 0 Hz. Output: one FrameInfo per frame header (cycle and frame
// number, speed) and one Page per address found (capcode, message type, length in words). Message contents are
// never decoded: pages are personal.
//
// Checked on air (UK, 153 MHz, 1600 bps 2-level): sync, frame header, bit order and polarity, block layout. Idle
// frames carry only the first 160 ms data block; the transmitter is off for the rest of the frame.
namespace flex {
    // Bits of one 32-bit FLEX word in transmission order (first sent = index 0): 21 data bits (data bit 0 sent
    // first), 10 BCH(31,21) check bits, even parity. Returns the 21 data bits, or -1 when it cannot be corrected.
    // rel (optional): per-bit reliability; failing words are retried with the least reliable bits flipped.
    int32_t decodeWord(const uint8_t bits[32], const float* rel = nullptr, int* corrected = nullptr);
    // The 32 transmitted bits of a word carrying 21 data bits
    void encodeWord(uint32_t data21, uint8_t bits[32]);
    // FIW, BIW and vector words carry a 4-bit checksum: all nibbles of the 21 data bits add up to 0xF
    bool checksumOk(uint32_t data21);
    uint32_t withChecksum(uint32_t data21);   // sets bits 0-3 so that checksumOk holds

    struct Mode {
        uint16_t code;   // first half of the sync A word (receiver's raw bit sense)
        int baud;        // symbols per second in the data part
        int levels;      // 2 or 4
        int phases() const { return baud / 1600 * (levels == 4 ? 2 : 1); }
        int bps() const { return baud * (levels == 4 ? 2 : 1); }
    };
    const std::vector<Mode>& modes();

    struct FrameInfo {
        int cycle = 0, frame = 0;   // 15 cycles of 4 minutes per hour, 128 frames of 1.875 s per cycle
        Mode mode;
        int fiwCorrected = 0;
        int phasesWithBiw = 0;      // phases whose block information word decoded
        int wordsOk = 0, words = 0; // data words that passed BCH (all phases)
        float levelDb = 0;          // eye opening relative to the noise in the gap, dB (rough)
        // Seconds past the hour this frame starts at (the network's own clock)
        double secondsPastHour() const { return cycle * 240.0 + frame * 1.875; }
    };

    enum MessageType { MSG_SECURE, MSG_INSTRUCTION, MSG_SHORT, MSG_NUMERIC, MSG_SPECIAL_NUMERIC, MSG_ALPHA, MSG_BINARY, MSG_NUMBERED_NUMERIC };
    const char* messageTypeName(int type);

    struct Page {
        int cycle = 0, frame = 0;
        char phase = 'A';
        uint32_t capcode = 0;
        bool longAddress = false;
        int type = 0;
        int lengthWords = 0;      // message words (0 for tone-only and instructions)
        bool vectorChecksumOk = false;
    };

    struct Stats {
        uint64_t syncs = 0, frames = 0, fiwFailed = 0, pages = 0;
        uint64_t wordsOk = 0, words = 0;
    };

    class Receiver {
    public:
        explicit Receiver(double sampleRate);
        void reset();
        void process(const std::complex<float>* x, size_t n);

        std::function<void(const FrameInfo&)> onFrame;
        std::function<void(const Page&)> onPage;
        const Stats& stats() const { return st; }

    private:
        void searchSample(size_t n);
        void decodeFrame();
        float avg(double centre, double width) const;   // mean discriminator output (Hz) over [centre-width/2, centre+width/2)
        float toneMag(double centre, double width, double hz) const;   // |correlation with a tone| over the same span
        void trim();

        double fs, sps;
        int phases;                      // sync search phases (samples per 1600-baud symbol, rounded)
        std::complex<float> prev = { 1, 0 };
        // Prefix sums of x[n] * conj(x[n-1]): the angle of a windowed sum is the window's mean frequency, with weak
        // (noisy) samples weighted less than a plain discriminator would
        std::vector<std::complex<double>> cum;
        std::vector<std::complex<float>> iq;   // the input, iq[i] = sample base + i
        size_t base = 0;                 // absolute index of cum[0]
        size_t total = 0;                // samples seen
        // Sync search: per phase, 64 raw bits and a running mean
        std::vector<uint64_t> reg;
        std::vector<float> dc;
        std::vector<int> filled;
        // Sync candidate and lock
        bool candidate = false;
        size_t candN = 0;
        int candErr = 99, candMode = 0;
        bool candInv = false;
        float candEye = 0;
        bool locked = false;
        size_t lockN = 0;                // centre of the last bit of the 64-bit sync match (absolute sample index)
        int lockMode = 0;
        bool lockInv = false;
        size_t resumeAt = 0;             // do not search before this sample
        Stats st;
    };
}
