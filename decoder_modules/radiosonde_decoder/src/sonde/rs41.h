#pragma once
#include "ptu.h"
#include <cstdint>
#include <string>
#include <vector>

namespace sonde {
    const int RS41_FRAME_STD = 320;
    const int RS41_FRAME_EXT = 518;
    extern const uint8_t RS41_MASK[64];
    // Header bytes as sent on air (LSB first), before descrambling
    extern const uint8_t RS41_HEADER_RAW[8];

    // CRC-16/CCITT-FALSE (0x1021, init 0xFFFF), used on every RS41 block
    uint16_t crc16ccitt(const uint8_t* d, int len);

    // Reed-Solomon RS(255,231) over GF(2^8), poly 0x11D, first consecutive root alpha^0.
    // cw[i] is the coefficient of x^i, parity in cw[0..23]. Returns the number of corrected symbols, or -1.
    int rsDecode(uint8_t* cw);
    void rsEncode(uint8_t* cw);   // fills cw[0..23] from cw[24..254]

    // RS41 frames carry two interleaved codewords: parity at 8..55, data at 56.. (even bytes / odd bytes)
    int rs41Correct(std::vector<uint8_t>& frame);
    void rs41AddParity(std::vector<uint8_t>& frame);

    struct Rs41Data {
        bool valid = false;
        int frameNumber = -1;
        std::string serial;
        double batteryV = -1;
        bool hasGps = false;
        double lat = 0, lon = 0, altM = 0;
        double velEast = 0, velNorth = 0, velUp = 0;
        int sats = 0;
        int gpsWeek = 0;
        double gpsTow = 0;   // seconds
        int blocksOk = 0, blocksBad = 0;
        int rsCorrected = 0;   // -1: not correctable
        bool extended = false;
        Rs41Raw raw;   // calibration fragment and PTU counts
    };

    // frame: descrambled, 320 or 518 bytes
    Rs41Data parseRs41(std::vector<uint8_t>& frame);

    void ecefToGeodetic(double x, double y, double z, double& lat, double& lon, double& alt);
    void geodeticToEcef(double lat, double lon, double alt, double& x, double& y, double& z);
    // GPS week and time of week to "YYYY-MM-DD HH:MM:SS" UTC (18 leap seconds)
    std::string gpsToUtc(int week, double tow);
}
