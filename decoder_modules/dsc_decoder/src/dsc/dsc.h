#pragma once
#include <complex>
#include <functional>
#include <string>
#include <vector>

// VHF Digital Selective Calling (ITU-R M.493), marine channel 70, 156.525 MHz. Receive only.
// FM carrying 1200 bit/s FSK: 2100 Hz = B = 0, 1300 Hz = Y = 1. Each 10-bit character has 7 information bits
// (LSB first) and 3 check bits holding the number of B (0) bits, MSB first. Characters are sent twice, the
// repeat (RX) five characters after the first copy (DX), so one burst of interference can't wipe out both.
namespace dsc {
    typedef std::complex<float> cf;
    const double IQ_RATE = 24000.0;
    const double BAUD = 1200.0;

    // ---- Character code -----------------------------------------------------------------------------
    int encodeChar(int symbol);                  // 0..127 -> 10-bit word, bit 0 transmitted first
    int decodeChar(int word);                    // -1 when the check bits don't match

    // ---- A decoded call -----------------------------------------------------------------------------
    struct Call {
        int format = 0;               // 102 area, 112 distress, 114 group, 116 all ships, 120 individual, 123 automatic
        int category = -1;            // 100 routine, 108 safety, 110 urgency, 112 distress
        std::string to;               // MMSI, area description, or "all ships"
        std::string from;             // MMSI of the caller
        int nature = -1;              // distress: nature of distress
        std::string distressId;       // distress relay / acknowledgement: the ship in distress
        std::string position;         // "51 23N 001 05W" or ""
        std::string utc;              // "1432" or ""
        int tc1 = -1, tc2 = -1;       // telecommands
        std::string channel;          // proposed working channel or frequency
        int eos = 0;                  // 117 ack requested, 122 ack, 127 other
        bool eccOk = false;
        int correctedByRepeat = 0;    // characters taken from the RX copy
        std::vector<int> symbols;     // the message characters (format specifier to ECC)
    };

    std::string formatName(int f);
    std::string categoryName(int c);
    std::string natureName(int n);
    std::string telecommandName(int t);
    std::string eosName(int e);
    std::string mmsiCountry(const std::string& mmsi);   // from the first three digits, where known
    bool parseCall(const std::vector<int>& chars, Call& c);   // chars: format specifier .. ECC

    // ---- Receiver ------------------------------------------------------------------------------------
    class Receiver {
    public:
        Receiver();
        void reset();
        void process(const cf* iq, int n);
        std::function<void(const Call&)> onCall;
        int bitsSeen() const { return bitCount; }
        bool inMessage() const { return synced; }

    private:
        void bit(int b);
        void character(int word);
        void finishCall();

        // Demodulator
        cf prevIq = 0;
        double phY = 0, phB = 0;
        std::vector<cf> bufY, bufB;
        std::vector<float> bufP;
        double sP = 0;
        size_t bi = 0;
        cf sY = 0, sB = 0;
        float prevD = 0;
        double clk = 0;
        int bitCount = 0;

        // Framing
        unsigned long long hist = 0;   // last 64 bits, newest in bit 0
        bool synced = false;
        int bitInChar = 0, word = 0;
        int streamIdx = 0;              // position in the DX/RX interleaved character stream
        std::vector<int> dx, rx;        // decoded characters (-1 invalid), message part only
        int badRun = 0;
        bool havePending = false;       // a possible end of call not yet confirmed (see character())
        int pendingK = 0;
        Call pending;
    };

    // ---- Test generator: one call as IQ at IQ_RATE (FM, 1300/2100 Hz FSK) ----------------------------
    std::vector<int> buildCall(int format, const std::string& to, int category, const std::string& from, const std::vector<int>& body,
                               int eos);   // the message characters, format specifier to ECC
    std::vector<cf> modulate(const std::vector<int>& message, double clockPpm = 0);
}
