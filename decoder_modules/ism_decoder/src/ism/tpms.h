#pragma once
#include "devices.h"
#include <cstdint>
#include <vector>

// Tyre pressure sensors (433.92 MHz FSK, Manchester coded). Frame layouts from rtl_433's tpms_*.c (GPL-2+):
// Citroen/Peugeot and Hyundai (VDO), Renault, Ford, Toyota (Pacific PMV-C210), Kia, BMW/Audi (HUF, Schrader,
// Continental). Only the last 3 hex digits of a sensor's ID are shown: enough to tell four wheels apart, not
// enough to follow a car.
namespace ism {
    struct FskBurst;
    std::vector<Reading> decodeTpms(const FskBurst& b);

    // Encoders for the tests: the PCM bits a sensor sends (preamble, then the coded bytes)
    std::vector<uint8_t> tpmsManchester(const std::vector<uint8_t>& preamble, const std::vector<uint8_t>& bytes, bool zeroBit = false);
    std::vector<uint8_t> tpmsDiffManchester(const std::vector<uint8_t>& preamble, const std::vector<uint8_t>& bytes, int nbits);
    std::vector<uint8_t> bitsOf(const char* pattern);   // "0101..." -> bits
}
