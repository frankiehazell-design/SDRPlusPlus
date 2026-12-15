#pragma once
#include <cstdint>
#include <vector>

// NXDN channel coding (metadata channels only: SACCH and FACCH1).
// Frame body after the 10-symbol sync: 182 dibits, all scrambled with the PN9 sequence. Bits are taken MSB first
// from each dibit: bits 0-15 LICH, 16-75 SACCH, 76-219 FACCH1 (or voice), 220-363 FACCH1 (or voice).
namespace nxdn {
    // PN9 scrambler (x^9 + x^5 + 1, seed 0xE4): flips the MSB of dibit i when bit i of the sequence is 1
    void scramble(uint8_t* dibits, int n);

    // K=5, rate 1/2 convolutional code (generators 0x19, 0x17); four zero tail bits are appended
    std::vector<uint8_t> convEncode(const std::vector<uint8_t>& bits);
    // Hard-decision Viterbi; `erased` marks punctured positions (no information)
    std::vector<uint8_t> viterbi(const std::vector<uint8_t>& coded, const std::vector<uint8_t>& erased, int infoBits);

    int crc6(const uint8_t* bits, int n);
    int crc12(const uint8_t* bits, int n);

    // SACCH: 60 channel bits <-> 26 bits (SF 2, RAN 6, data 18); returns false on CRC error
    bool sacchDecode(const uint8_t* ch60, uint8_t* out26);
    void sacchEncode(const uint8_t* in26, uint8_t* ch60);
    // FACCH1: 144 channel bits <-> 80-bit layer-3 message
    bool facch1Decode(const uint8_t* ch144, uint8_t* out80);
    void facch1Encode(const uint8_t* in80, uint8_t* ch144);

    uint32_t bitsValue(const uint8_t* b, int at, int n);
    void putBits(uint8_t* b, int at, int n, uint32_t v);

    // Layer-3 voice call message (VCALL, type 0x01) and the fields this decoder shows
    struct Message {
        int type = -1;
        bool emergency = false, group = true;
        int callType = 0, cipher = 0, keyId = 0;
        uint32_t src = 0, dst = 0;
    };
    Message parseMessage(const uint8_t* bits, int nBits);
    const char* messageName(int type);
}
