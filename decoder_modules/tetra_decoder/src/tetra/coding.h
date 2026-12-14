#pragma once
#include <cstdint>
#include <vector>

// TETRA (EN 300 392-2) lower-MAC channel coding for pi/4-DQPSK downlink channels:
// CRC-16, rate-1/4 mother convolutional code punctured to 2/3, block interleaving,
// scrambling and the shortened (30,14) Reed-Muller code of the AACH.
//
// Hard bits are uint8_t 0/1. Soft bits are floats where +1 means bit 0, -1 means bit 1
// and 0 means "no information" (erased).

namespace tetra {
    // Layout of one coded block. type1 = information bits, K = transmitted (type-5) bits.
    struct BlockParams {
        int type1;
        int K;
        int a;   // interleaver parameter
    };

    extern const BlockParams BLK_SB1;     // BSCH: synchronisation block 1
    extern const BlockParams BLK_HALF;    // SCH/HD, BNCH, STCH: half-slot block
    extern const BlockParams BLK_FULL;    // SCH/F: full-slot block

    // Scrambling code used for the BSCH (before the cell's colour code is known)
    constexpr uint32_t SCRAMB_BSCH = 3;
    uint32_t scramblingCode(uint16_t mcc, uint16_t mnc, uint8_t colourCode);
    void scramblingSequence(uint32_t init, uint8_t* out, int len);

    // CRC: returns true when the data followed by its 16 FCS bits is consistent
    uint16_t crc16(const uint8_t* bits, int len);
    bool crcOk(const uint8_t* bitsWithFcs, int len);
    void appendFcs(std::vector<uint8_t>& bits);

    uint32_t bitsToUint(const uint8_t* bits, int len);
    void uintToBits(uint32_t v, int len, std::vector<uint8_t>& out);

    // Encode type-1 bits into K scrambled type-5 bits (used by tests to build signals)
    std::vector<uint8_t> encodeBlock(const std::vector<uint8_t>& type1, const BlockParams& p, uint32_t scramb);

    // Decode K soft type-5 bits. Returns true if the CRC matched; type1 receives the information bits.
    bool decodeBlock(const float* soft, const BlockParams& p, uint32_t scramb, std::vector<uint8_t>& type1);

    // AACH: 14 information bits <-> 30 coded bits (scrambled)
    std::vector<uint8_t> encodeAach(uint16_t info14, uint32_t scramb);
    // Returns false if more than 3 bit errors were found (uncorrectable)
    bool decodeAach(const float* soft30, uint32_t scramb, uint16_t& info14);
}
