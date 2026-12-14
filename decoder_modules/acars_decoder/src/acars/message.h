#pragma once
#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

// ACARS (ARINC 618) block and message handling.
// Plain C++ with no SDR++ dependencies so it can be unit tested on its own.
namespace acars {
    // Control characters as they appear on air (7-bit ASCII + odd parity in bit 7)
    constexpr uint8_t CHR_SOH = 0x01;
    constexpr uint8_t CHR_STX = 0x02;
    constexpr uint8_t CHR_ETX = 0x83; // 0x03 with parity bit
    constexpr uint8_t CHR_ETB = 0x97; // 0x17 with parity bit
    constexpr uint8_t CHR_SYN = 0x16;
    constexpr uint8_t CHR_DEL = 0x7F;
    constexpr uint8_t CHR_NAK = 0x15;

    // Shortest valid block: mode(1) + address(7) + ack(1) + label(2) + block id(1) + STX/ETX(1)
    constexpr size_t MIN_BLOCK_LEN = 13;
    // Longest block we accept (220 text chars + header + margin)
    constexpr size_t MAX_BLOCK_LEN = 250;

    // CRC-16 used by ACARS (reflected CCITT, poly 0x8408, init 0, no final xor).
    // Running it over block bytes followed by the two BCS bytes gives 0 for a good block.
    uint16_t crc16(const uint8_t* data, size_t len, uint16_t crc = 0);

    // True when the byte has odd parity (every on-air ACARS character should)
    bool oddParity(uint8_t b);

    // Raw block as received: everything after SOH up to and including ETX/ETB, then the 2 BCS bytes.
    struct RawBlock {
        std::vector<uint8_t> bytes; // includes parity bits
        uint8_t bcs[2] = { 0, 0 };
    };

    struct Message {
        std::chrono::system_clock::time_point time;
        double frequency = 0.0;    // Hz, filled in by the caller if known
        float levelDb = 0.0f;      // carrier level when the block was received, dBFS
        int correctedBits = 0;     // bits fixed by error correction

        char mode = 0;
        std::string registration;  // aircraft address with leading dots removed
        char ack = 0;              // ack character, or '!' for NAK
        std::string label;         // 2 characters
        char blockId = 0;
        bool downlink = false;     // aircraft -> ground (block id is a digit)
        std::string msgNo;         // downlink only
        std::string flightId;      // downlink only
        std::string text;          // free text (may contain CR/LF)
        bool moreToFollow = false; // block ended with ETB (multi-block message)

        // Short human description of the label, empty if unknown
        std::string labelDescription() const;
        // One JSON object on a single line
        std::string toJson() const;
    };

    enum class BlockResult {
        OK,
        CORRECTED,
        TOO_SHORT,
        BAD_CRC,
        BAD_PARITY,
    };

    // Check CRC/parity, try to fix small errors, and parse the block.
    // Returns OK or CORRECTED when `out` was filled.
    BlockResult decodeBlock(RawBlock block, Message& out);
}
