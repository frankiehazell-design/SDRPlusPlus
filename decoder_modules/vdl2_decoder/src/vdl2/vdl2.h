#pragma once
#include <complex>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>
#include "acars/message.h"

// VDL Mode 2 (aviation VHF datalink, 136.975 MHz and others). Receive only.
// D8PSK at 10 500 symbols/s, scrambled, Reed-Solomon RS(255,249) with interleaving, HDLC framing, AVLC frames.
// Layer details follow the open-source dumpvdl2 decoder (szpajder/dumpvdl2, GPL-3.0); ACARS carried in AVLC
// frames is parsed with the fork's own ACARS block parser.
namespace vdl2 {
    typedef std::complex<float> cf;
    const double SYMBOL_RATE = 10500.0;
    const int SPS = 10;
    const double FS = SYMBOL_RATE * SPS;   // 105 000 samples/s

    // ---- Building blocks (exposed for the tests) ------------------------------------------------------
    namespace rs {
        const int N = 255, K = 249, NROOTS = 6;
        void encode(const uint8_t* data249, uint8_t* parity6);
        // Corrects block[255] in place. Positions in `erasures` are unknown. Returns the number of symbols fixed, -1 if it can't.
        int decode(uint8_t* block, const std::vector<int>& erasures = {});
        bool fieldOk();   // the field polynomial is primitive
    }
    int fecOctetCount(int lastBlockLen);   // parity bytes sent for a short last block
    uint32_t headerEncode(uint32_t dataLenBits);   // 25-bit header word, bit 24 sent first
    bool headerDecode(uint32_t word, uint32_t& dataLenBits, int& corrected);
    uint16_t fcs(const uint8_t* data, size_t len);   // CRC-16/X.25 as transmitted (append low byte first)

    // ---- AVLC frames ---------------------------------------------------------------------------------
    enum AddrType { ADDR_AIRCRAFT = 1, ADDR_GS_ADM = 4, ADDR_GS_DEL = 5, ADDR_ALL = 7 };

    struct Frame {
        uint32_t src = 0, dst = 0;     // 24-bit addresses (aircraft: ICAO address)
        int srcType = 0, dstType = 0;
        bool onGround = false;         // dst status bit (A/G)
        bool response = false;         // src status bit (C/R)
        std::string control;           // "I", "S RR", "UI", "XID", ...
        bool isAcars = false;
        bool acarsCrcOk = false;
        acars::Message acars;
        std::vector<uint8_t> info;     // information field
        float levelDb = 0;             // burst level, dBFS
        float freqOffsetHz = 0;
        int rsFixed = 0;               // octets corrected by Reed-Solomon in the burst
    };

    std::string addrTypeName(int t);
    std::string describe(const Frame& f);   // one line of text
    bool parseAvlc(const std::vector<uint8_t>& bytes, Frame& f);   // bytes include the FCS

    // ---- Receiver ------------------------------------------------------------------------------------
    class Receiver {
    public:
        Receiver();
        void reset();
        void process(const cf* iq, int n);   // complex samples at FS
        std::function<void(const Frame&)> onFrame;
        int bursts = 0, badHeaders = 0, badFrames = 0, frames = 0;
        std::vector<int>* debugSymbols = nullptr;   // tests: decided phase changes of the last burst

    private:
        void searchSync(int64_t n);
        void demodSymbols();
        void bits(int v);
        void finishBurst();

        static const int RING = 16384;
        std::vector<float> taps;
        std::vector<cf> hist;   // input history for the FIR
        int hi = 0;
        std::vector<cf> y;      // filtered samples, ring
        std::vector<cf> d;      // symbol-spaced products, ring
        int64_t ns = 0;         // samples filtered so far
        std::vector<cf> pref;   // expected preamble phase changes (conjugated)
        float nf = 0;           // noise floor of |d|
        int64_t peakAt = -1;
        float peakMetric = 0;
        cf peakC = 0;

        // Burst
        bool inBurst = false;
        double t = 0;           // next symbol time (absolute sample)
        double w = 0;           // frequency offset, radians per sample
        cf prev = 0;
        uint16_t lfsr = 0;
        std::vector<uint8_t> bitbuf;
        uint32_t needBits = 0, dataLen = 0;
        int headerFixed = 0;
        double power = 0;
        int symbols = 0;
    };

    // ---- Test generator ------------------------------------------------------------------------------
    std::vector<uint8_t> makeAvlc(uint32_t src, int srcType, uint32_t dst, int dstType, bool onGround, bool response, uint8_t control,
                                  const std::vector<uint8_t>& info);   // FCS appended
    std::vector<uint8_t> makeAcarsInfo(char mode, const std::string& reg, const std::string& label, char blockId,
                                       const std::string& text);    // FF FF 01 ... ETX BCS DEL
    std::vector<int> burstSymbols(const std::vector<std::vector<uint8_t>>& frames);   // phase changes (0..7) after the preamble
    std::vector<cf> modulate(const std::vector<std::vector<uint8_t>>& frames, double freqOffsetHz = 0, double clockPpm = 0);
}
