#pragma once
#include "modes.h"
#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace adsb {
    struct Aircraft {
        uint32_t icao = 0;
        std::string callsign;
        int category = 0;
        int squawk = -1;
        int emergency = 0;
        bool hasAltitude = false;
        int altitudeFt = 0;
        double groundSpeedKt = -1;
        double trackDeg = -1;
        double airspeedKt = -1;
        double headingDeg = -1;
        bool hasVerticalRate = false;
        int verticalRateFpm = 0;
        bool onGround = false;
        // From Comm-B replies (Enhanced Surveillance), when the radar asks for them
        int selectedAltFt = -1;
        double rollDeg = 999, tasKt = -1, iasKt = -1, mach = -1, magHeadingDeg = -1;

        bool hasPosition = false;
        double lat = 0, lon = 0;
        double posTime = 0;
        std::vector<std::pair<double, double>> trail;   // recent positions, oldest first

        double firstSeen = 0, lastSeen = 0;
        uint64_t messages = 0;
        float levelDb = -100.0f;

        // CPR state
        int evenLat = 0, evenLon = 0, oddLat = 0, oddLon = 0;
        double evenTime = -1e9, oddTime = -1e9;
    };

    class Tracker {
    public:
        // Optional receiver location: enables distance/bearing and rejects impossible positions
        void setReceiver(bool valid, double lat, double lon);
        void handle(const Message& m, float levelDb, double now);
        bool isKnown(uint32_t icao, double now);
        void expire(double now, double maxAge = 60.0);
        std::vector<Aircraft> snapshot();
        void clear();

        static double distanceKm(double lat1, double lon1, double lat2, double lon2);
        static double bearingDeg(double lat1, double lon1, double lat2, double lon2);

        bool receiverValid = false;
        double rxLat = 0, rxLon = 0;

    private:
        void updatePosition(Aircraft& a, const Message& m, double now);

        std::mutex mtx;
        std::unordered_map<uint32_t, Aircraft> aircraft;
    };
}
