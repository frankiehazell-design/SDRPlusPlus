#pragma once
#include "common.h"
#include <deque>

// 1200 baud AFSK (1200/1800 Hz) over FM, and the two PMR ID systems that use it: Motorola MDC1200 and Kenwood
// FleetSync II. Only unit IDs and the kind of message are shown; no messages or positions beyond that.
namespace util {
    // Bits from audio: 1 = 1200 Hz (mark), 0 = 1800 Hz
    class Afsk1200 {
    public:
        explicit Afsk1200(double rate, double spaceHz = 1800.0);   // mark 1200 Hz; space 1800 (MDC) or 2200 (Bell 202)
        void reset();
        // Returns 0/1 when a bit is ready, -1 otherwise
        int push(float x);

    private:
        double rate, sps;
        int n;
        std::vector<std::complex<double>> rm, rs;
        std::complex<double> sm, ss, pm{ 1, 0 }, ps{ 1, 0 }, stm, sts;
        int at = 0;
        double phase = 0;
        int prevD = 0;
        int count = 0;
    };

    // MDC1200: NRZI coded bits; sync 0x07092A446F; then 112 bits, interleaved 16 x 7, holding 56 data bits and 56
    // parity bits (rate 1/2 code, taps 0, 2, 5, 6; majority-logic correction). Data: op, arg, unit ID (16 bits),
    // CRC-16 (reflected 0x8408, init 0, final xor FFFF over the first 32 data bits), status. As in sdrtrunk.
    namespace mdc {
        const uint64_t SYNC = 0x07092A446Full;
        // 7 data bytes (op, arg, id hi, id lo, crc lo, crc hi, status) -> 112 coded bits (as sent, before NRZI)
        std::vector<int> encodePacket(const uint8_t data[7]);
        // 112 coded bits -> data bytes; false when the CRC fails even after correction
        bool decodePacket(const std::vector<int>& coded, uint8_t data[7], int& corrected);
        uint16_t crc(const uint8_t* bytes, int n);   // over the first 4 bytes, as in the packet
        std::string opName(int op, int arg);
    }

    class MdcMode : public Mode {
    public:
        static const double IQ_RATE;
        MdcMode();
        void reset() override;
        void process(const cf* iq, int n) override;
        std::string status() override;

    private:
        void bit(int b);
        FmDemod fm;
        DcBlock dc;
        Afsk1200 afsk;
        int prevS = 0;
        uint64_t sr = 0;
        bool inv = false;
        int collecting = -1;
        std::vector<int> pkt;
        std::string last;
    };

    // FleetSync II: 01010 + sync 0x23EB, then two 64-bit blocks of 48 data bits, CRC-15 (0x6815, init 1) and
    // even parity. Status/flags, fleet (+99), from and to IDs (+999). As in sdrtrunk.
    namespace fleetsync {
        const uint32_t SYNC21 = (0x0Au << 16) | 0x23EBu;   // 01010 0010001111101011
        uint16_t crc15(const int* bits48);
        // Fill the CRC and parity of a 64-bit block whose first 48 bits are set
        void seal(int* block64);
        // Check (and fix a single bad bit); false when it cannot
        bool check(int* block64, int& corrected);
    }

    class FleetSyncMode : public Mode {
    public:
        static const double IQ_RATE;
        FleetSyncMode();
        void reset() override;
        void process(const cf* iq, int n) override;
        std::string status() override;
        // bits: the 128 bits after the sync word (two blocks)
        bool decode(std::vector<int> bits, Event& e);

    private:
        void bit(int b);
        FmDemod fm;
        DcBlock dc;
        Afsk1200 afsk;
        uint32_t sr = 0;
        int collecting = -1;
        std::vector<int> msg;
        std::string last;
    };
}
