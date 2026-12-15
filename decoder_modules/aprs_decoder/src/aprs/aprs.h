#pragma once
#include <string>

namespace aprs {
    enum class PacketType { Unknown, Position, MicE, Object, Item, Message, Status, Weather, Telemetry, Other };

    struct Weather {
        bool valid = false;
        int windDirDeg = -1;
        double windSpeedMph = -1, gustMph = -1;
        double tempF = -999;
        double rain1hIn = -1, rain24hIn = -1, rainMidnightIn = -1;
        int humidityPct = -1;
        double pressureHpa = -1;
    };

    struct Packet {
        PacketType type = PacketType::Unknown;
        bool hasPosition = false;
        double lat = 0, lon = 0;
        char symTable = '/', symCode = ' ';
        double speedKt = -1, courseDeg = -1;
        double altitudeFt = -1e9;
        std::string comment;

        std::string objectName;   // objects and items
        bool killed = false;

        std::string addressee, messageText, messageId;   // messages

        Weather wx;
    };

    // dest is the AX.25 destination callsign (Mic-E keeps the latitude there)
    Packet parse(const std::string& dest, const std::string& info);

    const char* typeName(PacketType t);
    // Rough description of the common symbols, e.g. "/>" -> "Car"
    const char* symbolName(char table, char code);
}
