#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace ais {
    // CRC-16/X.25 as used by HDLC: run over data + FCS, a good frame leaves 0xF0B8
    uint16_t crc16(const uint8_t* data, int len);
    const uint16_t CRC_RESIDUE = 0xF0B8;

    // Payload bits, MSB first from byte 0; start is 0-based
    uint32_t getBits(const std::vector<uint8_t>& p, int start, int len);
    int32_t getSigned(const std::vector<uint8_t>& p, int start, int len);
    std::string getText(const std::vector<uint8_t>& p, int start, int len);

    // NMEA armouring: payload bytes <-> 6-bit ASCII
    std::string armour(const std::vector<uint8_t>& payload, int bits, int& fillBits);
    std::vector<uint8_t> dearmour(const std::string& s, int fillBits, int& bits);
    // !AIVDM sentences (split into several if needed) for one payload
    std::vector<std::string> toNmea(const std::vector<uint8_t>& payload, int bits, char channel, int seqId);

    struct Message {
        int type = 0;
        uint32_t mmsi = 0;
        int bits = 0;
        bool valid = false;

        bool hasPosition = false;
        double lat = 0, lon = 0;
        bool accurate = false;
        double sogKt = -1;      // -1: not available
        double cogDeg = -1;
        int headingDeg = -1;
        int navStatus = -1;
        int rot = -128;         // raw rate-of-turn field, -128: not available

        std::string name, callsign, destination;
        int shipType = -1;
        int imo = 0;
        int dimBow = 0, dimStern = 0, dimPort = 0, dimStarboard = 0;
        double draughtM = 0;
        int etaMonth = 0, etaDay = 0, etaHour = 24, etaMinute = 60;

        int aidType = -1;       // type 21
        int partNumber = -1;    // type 24
        int year = 0, month = 0, day = 0, hour = 0, minute = 0, second = 0;   // type 4
    };

    Message decode(const std::vector<uint8_t>& payload, int bits);

    const char* messageTypeName(int type);
    const char* navStatusName(int status);
    std::string shipTypeName(int type);
    const char* aidTypeName(int type);
    const char* countryForMmsi(uint32_t mmsi);
    // "Class A", "Class B", "Base station", "Aid to navigation", "SAR aircraft", ...
    const char* stationKind(uint32_t mmsi, int lastType);
}
