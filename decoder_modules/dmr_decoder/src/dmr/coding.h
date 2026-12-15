#pragma once
#include <cstdint>
#include <vector>

namespace dmr {
    // Golay(20,8) slot type: 8 data bits (colour code << 4 | data type) -> 20-bit codeword
    uint32_t golay2087Encode(uint8_t data);
    // Nearest codeword within 3 bit errors; returns data or -1
    int golay2087Decode(uint32_t cw);

    // BPTC(196,96): bits are 0/1 values. Decode corrects single errors per row/column; returns 96 info bits
    std::vector<uint8_t> bptc196Decode(const uint8_t* rx196, int* corrected = nullptr, bool* clean = nullptr);
    std::vector<uint8_t> bptc196Encode(const std::vector<uint8_t>& info96);

    // RS(12,9) over GF(256) for the full link control: 3 parity bytes (highest order first)
    void rs129Parity(const uint8_t* data9, uint8_t* parity3);

    // CRC-CCITT as used for CSBK / data headers (x^16+x^12+x^5+1, init 0, inverted)
    uint16_t crcCcitt(const uint8_t* d, int len, uint16_t init = 0x0000);

    std::vector<uint8_t> bitsToBytes(const std::vector<uint8_t>& bits);
    std::vector<uint8_t> bytesToBits(const uint8_t* bytes, int n);

    // Embedded LC: 128 bits from four voice-burst fragments -> 72 LC bits (9 bytes) if the 5-bit checksum matches
    bool embeddedLcDecode(const std::vector<uint8_t>& bits128, uint8_t* lc9);
    std::vector<uint8_t> embeddedLcEncode(const uint8_t* lc9);
}
