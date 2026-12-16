#pragma once
#include <cstdint>
#include <string>

// Mode S / ADS-B (1090 MHz extended squitter) message decoding.
// References: ICAO Annex 10 Vol IV, DO-260B, and "The 1090 MHz Riddle" (J. Sun).

namespace adsb {
    // CRC-24 (generator 0xFFF409) over the first bits-24 bits of a frame
    uint32_t crc24(const uint8_t* msg, int bits);
    // CRC of the data XOR the parity field: 0 for a valid DF11/17/18, or the address for DF0/4/5/16/20/21
    uint32_t residue(const uint8_t* msg, int bits);
    // Try to fix one wrong bit in a 112-bit extended squitter; returns the bit fixed or -1
    int fixSingleBit(uint8_t* msg);

    inline int frameBits(int df) { return df >= 16 ? 112 : 56; }

    // Bits counted from 1, as in the standards
    uint32_t getBits(const uint8_t* msg, int first, int last);

    std::string callsign(const uint8_t* me);          // 8 characters from an identification message
    int altitudeAc13(uint32_t ac13);                  // DF0/4/16/20 altitude field -> feet, or INT32_MIN if unknown
    int altitudeEs12(uint32_t alt12);                 // extended squitter altitude -> feet, or INT32_MIN
    int squawk(uint32_t id13);                        // 4-digit octal identity code as a decimal number (e.g. 7700)
    int modeAToModeC(uint32_t modeA);                 // Gillham decode, in 100 ft units, or INT32_MIN

    // CPR position decoding (latitude/longitude are 17-bit fractions)
    int cprNL(double lat);
    bool cprGlobal(int latEven, int lonEven, int latOdd, int lonOdd, bool oddIsNewest, double& lat, double& lon);
    void cprLocal(double refLat, double refLon, int latCpr, int lonCpr, bool odd, double& lat, double& lon);
    void cprEncode(double lat, double lon, bool odd, int& latCpr, int& lonCpr);   // for tests

    // Everything one message says about an aircraft
    struct Message {
        int df = -1;
        uint32_t icao = 0;
        bool valid = false;          // CRC passed and address known/derivable
        int fixedBit = -1;           // bit corrected by error correction, if any

        int typeCode = 0;
        std::string callsign;
        int category = 0;            // emitter category (set with typeCode for identification)

        bool hasAltitude = false;
        int altitudeFt = 0;
        bool altitudeGnss = false;

        bool hasPosition = false;    // raw CPR fields
        bool cprOdd = false;
        int cprLat = 0, cprLon = 0;
        bool onGround = false;

        bool hasVelocity = false;
        double groundSpeedKt = -1;   // -1 if unknown
        double trackDeg = -1;
        double airspeedKt = -1;
        bool airspeedTrue = false;
        double headingDeg = -1;
        bool hasVerticalRate = false;
        int verticalRateFpm = 0;

        bool hasSquawk = false;
        int squawk = 0;
        // Comm-B reply (DF20/21) contents, when the register could be told from its contents
        int bds = 0;                 // 0x20, 0x40, 0x50 or 0x60
        int selectedAltFt = -1;      // BDS 4,0: autopilot (MCP/FCU) selected altitude
        double rollDeg = 999;        // BDS 5,0
        double tasKt = -1;           // BDS 5,0: true airspeed
        double iasKt = -1;           // BDS 6,0: indicated airspeed
        double mach = -1;            // BDS 6,0
        double magHeadingDeg = -1;   // BDS 6,0
        int emergency = 0;           // from aircraft status messages: 0 none, 1 general, 2 medical, 3 fuel, 4 comms, 5 unlawful interference, 6 downed
    };

    // Decode a frame whose CRC has already been checked. For DF0/4/5/16/20/21 pass the
    // address recovered from the parity (residue); for DF11/17/18 it is read from the message.
    Message decode(const uint8_t* msg, uint32_t addressFromParity);

    // Comm-B: MB field (56 bits, 7 bytes) of a DF20/21 reply. Registers are not labelled, so each is tried with
    // the usual plausibility checks (status bits, reserved bits, ranges); an MB field that fits none, or both
    // 5,0 and 6,0, is left alone. Fills m.bds and the fields that register carries.
    void decodeCommB(const uint8_t* mb, Message& m);

    const char* countryForIcao(uint32_t icao);
    const char* emergencyName(int e);
}
