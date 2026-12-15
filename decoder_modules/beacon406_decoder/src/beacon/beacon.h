#pragma once
#include <complex>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

// COSPAS-SARSAT 406 MHz distress beacon (first generation) receiver and message decoder.
//
// Bursts: 160 ms of unmodulated carrier, then 400 bit/s biphase-L phase modulation (+-1.1 rad): 15 bit-sync "1"s,
// a 9-bit frame sync (000101111, or 011010000 in self-test), then 88 (short) or 120 (long) message bits.
// Bits 25-106 are BCH(82,61) protected (up to 3 errors corrected); long messages add bits 107-144 with BCH(38,26)
// (up to 2 errors). Layout and codes follow C/S T.001 (Issue 4 Rev. 7).
namespace beacon {
    using cf = std::complex<float>;

    const double IQ_RATE = 128000.0;   // covers the whole 406.0-406.1 MHz band

    // ---- Coding ------------------------------------------------------------------------------------------------
    // Bits are numbered as in the specification: bits[1] is the first bit sent; bits[0] is unused.
    using Bits = std::vector<uint8_t>;
    uint32_t bch1Remainder(const Bits& b);              // 21-bit BCH code for bits 25-85
    uint32_t bch2Remainder(const Bits& b);              // 12-bit BCH code for bits 107-132
    void writeBch(Bits& b);                             // fills bits 86-106 (and 133-144 for a long message)
    int correctBch1(Bits& b);                           // errors corrected in bits 25-106, or -1
    int correctBch2(Bits& b);                           // errors corrected in bits 107-144, or -1

    // ---- Message -----------------------------------------------------------------------------------------------
    struct Message {
        Bits bits;                 // 145 entries (1-based), bits 113-144 zero for a short message
        bool longMessage = false;
        bool selfTest = false;     // self-test frame sync
        int bch1Errors = 0;        // corrected
        int bch2Errors = -1;       // -1: short message, or PDF-2 failed its check (PDF-2 fields not used)
        std::string hexId;         // 15 hex characters: bits 26-85 with position bits at their defaults
        int country = 0;
        std::string protocol;      // e.g. "Standard location: EPIRB (MMSI)"
        std::string beaconType;    // EPIRB, ELT, PLB, ship security, test...
        bool testProtocol = false;
        std::string identity;      // what the identification data says, where it is a number
        bool hasPosition = false;
        double lat = 0, lon = 0;
        std::string positionNote;  // resolution and source
        bool homing121 = false;    // 121.5 MHz homing transmitter fitted (where the protocol says)
        double freqHz = 0;         // carrier, relative to the centre of the input
        float snrDb = 0;
    };

    // Fills every field from bits 1-144 (after BCH correction)
    void parse(Message& m);
    std::string countryName(int mid);

    // Builds the 144 bits of a message (for tests): first bits 25-85 (and 107-132) set by the caller
    Bits frame(const Bits& data, bool selfTest);

    // ---- Receiver ----------------------------------------------------------------------------------------------
    class Receiver {
    public:
        explicit Receiver(double sampleRate = IQ_RATE);
        void reset();
        void process(const cf* x, size_t n);
        bool receiving() const { return !pending.empty(); }

        std::function<void(const Message&)> onMessage;
        int bursts = 0, decoded = 0, failed = 0;

    private:
        struct Pending {
            size_t start;    // absolute sample where the carrier was first seen
            double freq;     // coarse carrier frequency (Hz)
            float snrDb;
        };
        void spectrum();
        void demodulate(const Pending& p);
        cf sample(size_t abs) const { return iq[abs - base]; }

        double fs;
        int nfft;
        std::vector<float> window;
        std::vector<cf> fftBuf;
        std::vector<cf> iq;
        size_t base = 0, total = 0, nextFft = 0;
        std::vector<int> run;           // consecutive FFT frames each bin has been strong
        std::vector<int> quiet;         // consecutive FFT frames each bin has been weak
        std::vector<int> quietBefore;   // how long it was weak before its current strong run
        std::vector<size_t> holdUntil;  // no new burst on this bin before this sample
        std::vector<Pending> pending;
    };
}
