#include "vessels.h"
#include "demod.h"
#include <cmath>

namespace ais {
    void VesselTracker::handle(const Message& m, const Frame* f, double now) {
        if (!m.valid) { return; }
        std::lock_guard<std::mutex> lck(mtx);
        Vessel& v = vessels[m.mmsi];
        if (v.messages == 0) {
            v.mmsi = m.mmsi;
            v.firstSeen = now;
        }
        v.messages++;
        v.lastSeen = now;
        // Static-data-only messages don't say what kind of station this is
        if (m.type != 5 && m.type != 24) { v.lastType = m.type; }
        else if (v.lastType == 0) { v.lastType = m.type == 24 ? 18 : 1; }
        if (f) {
            v.levelDb = (v.messages == 1) ? f->levelDb : 0.7f * v.levelDb + 0.3f * f->levelDb;
            v.lastChannel = f->channel;
        }

        if (!m.name.empty()) { v.name = m.name; }
        if (!m.callsign.empty()) { v.callsign = m.callsign; }
        if (!m.destination.empty()) { v.destination = m.destination; }
        if (m.shipType > 0) { v.shipType = m.shipType; }
        if (m.imo > 0) { v.imo = m.imo; }
        if (m.dimBow + m.dimStern > 0) {
            v.lengthM = m.dimBow + m.dimStern;
            v.beamM = m.dimPort + m.dimStarboard;
        }
        if (m.type == 5 && m.draughtM > 0) { v.draughtM = m.draughtM; }
        if (m.navStatus >= 0 && m.navStatus != 15) { v.navStatus = m.navStatus; }
        if (m.aidType >= 0) { v.aidType = m.aidType; }

        if (m.hasPosition) {
            v.lat = m.lat;
            v.lon = m.lon;
            v.hasPosition = true;
            v.posTime = now;
            if (v.trail.empty() || std::abs(v.trail.back().first - m.lat) + std::abs(v.trail.back().second - m.lon) > 0.0005) {
                v.trail.emplace_back(m.lat, m.lon);
                if (v.trail.size() > 300) { v.trail.erase(v.trail.begin()); }
            }
        }
        if (m.sogKt >= 0) { v.sogKt = m.sogKt; }
        if (m.cogDeg >= 0) { v.cogDeg = m.cogDeg; }
        if (m.headingDeg >= 0) { v.headingDeg = m.headingDeg; }
    }

    void VesselTracker::expire(double now, double maxAge) {
        std::lock_guard<std::mutex> lck(mtx);
        for (auto it = vessels.begin(); it != vessels.end();) {
            if (now - it->second.lastSeen > maxAge) { it = vessels.erase(it); }
            else { ++it; }
        }
    }

    std::vector<Vessel> VesselTracker::snapshot() {
        std::lock_guard<std::mutex> lck(mtx);
        std::vector<Vessel> out;
        out.reserve(vessels.size());
        for (const auto& [k, v] : vessels) { out.push_back(v); }
        return out;
    }

    void VesselTracker::clear() {
        std::lock_guard<std::mutex> lck(mtx);
        vessels.clear();
    }
}
