#pragma once
#include "ais.h"
#include "demod.h"
#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace ais {
    struct Vessel {
        uint32_t mmsi = 0;
        int lastType = 0;
        std::string name, callsign, destination;
        int shipType = -1;
        int imo = 0;
        int lengthM = 0, beamM = 0;
        double draughtM = 0;
        int navStatus = -1;
        int aidType = -1;

        bool hasPosition = false;
        double lat = 0, lon = 0;
        double sogKt = -1, cogDeg = -1;
        int headingDeg = -1;
        double posTime = 0;
        std::vector<std::pair<double, double>> trail;

        double firstSeen = 0, lastSeen = 0;
        uint64_t messages = 0;
        float levelDb = -100;
        char lastChannel = 'A';
    };

    class VesselTracker {
    public:
        void handle(const Message& m, const Frame* f, double now);
        void expire(double now, double maxAge);
        std::vector<Vessel> snapshot();
        void clear();

    private:
        std::mutex mtx;
        std::unordered_map<uint32_t, Vessel> vessels;
    };
}
