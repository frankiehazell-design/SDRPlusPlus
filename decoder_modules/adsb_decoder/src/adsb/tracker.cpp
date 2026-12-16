#include "tracker.h"
#include <cmath>

namespace adsb {
    static const double PI = 3.14159265358979323846;
    static const double MAX_RANGE_KM = 600.0;

    void Tracker::setReceiver(bool valid, double lat, double lon) {
        std::lock_guard<std::mutex> lck(mtx);
        receiverValid = valid;
        rxLat = lat;
        rxLon = lon;
    }

    double Tracker::distanceKm(double lat1, double lon1, double lat2, double lon2) {
        double p1 = lat1 * PI / 180, p2 = lat2 * PI / 180;
        double dp = p2 - p1, dl = (lon2 - lon1) * PI / 180;
        double a = std::sin(dp / 2) * std::sin(dp / 2) + std::cos(p1) * std::cos(p2) * std::sin(dl / 2) * std::sin(dl / 2);
        return 6371.0 * 2.0 * std::atan2(std::sqrt(a), std::sqrt(1 - a));
    }

    double Tracker::bearingDeg(double lat1, double lon1, double lat2, double lon2) {
        double p1 = lat1 * PI / 180, p2 = lat2 * PI / 180, dl = (lon2 - lon1) * PI / 180;
        double y = std::sin(dl) * std::cos(p2);
        double x = std::cos(p1) * std::sin(p2) - std::sin(p1) * std::cos(p2) * std::cos(dl);
        double b = std::atan2(y, x) * 180 / PI;
        return b < 0 ? b + 360 : b;
    }

    bool Tracker::isKnown(uint32_t icao, double now) {
        std::lock_guard<std::mutex> lck(mtx);
        auto it = aircraft.find(icao);
        return it != aircraft.end() && now - it->second.lastSeen < 30.0;
    }

    void Tracker::updatePosition(Aircraft& a, const Message& m, double now) {
        if (m.cprOdd) {
            a.oddLat = m.cprLat;
            a.oddLon = m.cprLon;
            a.oddTime = now;
        }
        else {
            a.evenLat = m.cprLat;
            a.evenLon = m.cprLon;
            a.evenTime = now;
        }

        double lat, lon;
        bool ok = false;
        if (a.hasPosition && now - a.posTime < 30.0) {
            // Local decode relative to the aircraft's last position
            cprLocal(a.lat, a.lon, m.cprLat, m.cprLon, m.cprOdd, lat, lon);
            ok = distanceKm(a.lat, a.lon, lat, lon) < 5.0 + 1.0 * (now - a.posTime);   // under ~3600 km/h
        }
        else if (std::abs(a.evenTime - a.oddTime) < 10.0) {
            // Global decode from an even/odd pair received within 10 s
            ok = cprGlobal(a.evenLat, a.evenLon, a.oddLat, a.oddLon, m.cprOdd, lat, lon);
        }
        if (!ok) { return; }
        if (receiverValid && distanceKm(rxLat, rxLon, lat, lon) > MAX_RANGE_KM) { return; }

        a.lat = lat;
        a.lon = lon;
        a.posTime = now;
        a.hasPosition = true;
        if (a.trail.empty() || distanceKm(a.trail.back().first, a.trail.back().second, lat, lon) > 0.3) {
            a.trail.emplace_back(lat, lon);
            if (a.trail.size() > 200) { a.trail.erase(a.trail.begin()); }
        }
    }

    void Tracker::handle(const Message& m, float levelDb, double now) {
        if (!m.valid || m.icao == 0) { return; }
        std::lock_guard<std::mutex> lck(mtx);
        Aircraft& a = aircraft[m.icao];
        if (a.messages == 0) {
            a.icao = m.icao;
            a.firstSeen = now;
        }
        a.messages++;
        a.lastSeen = now;
        a.levelDb = (a.messages == 1) ? levelDb : 0.8f * a.levelDb + 0.2f * levelDb;

        if (!m.callsign.empty()) { a.callsign = m.callsign; }
        if (m.category) { a.category = m.category; }
        if (m.hasSquawk) { a.squawk = m.squawk; }
        if (m.typeCode == 28) { a.emergency = m.emergency; }
        if (m.hasAltitude && !m.altitudeGnss) {
            a.hasAltitude = true;
            a.altitudeFt = m.altitudeFt;
        }
        if (m.df == 17 || m.df == 18 || m.df == 4 || m.df == 5 || m.df == 20 || m.df == 21) {
            a.onGround = m.onGround || (m.typeCode >= 5 && m.typeCode <= 8);
        }
        if (m.hasVelocity) {
            if (m.groundSpeedKt >= 0) {
                a.groundSpeedKt = m.groundSpeedKt;
                a.trackDeg = m.trackDeg;
            }
            if (m.airspeedKt >= 0) { a.airspeedKt = m.airspeedKt; }
            if (m.headingDeg >= 0) { a.headingDeg = m.headingDeg; }
        }
        if (m.hasVerticalRate) {
            a.hasVerticalRate = true;
            a.verticalRateFpm = m.verticalRateFpm;
        }
        if (m.selectedAltFt >= 0) { a.selectedAltFt = m.selectedAltFt; }
        if (m.rollDeg < 999) { a.rollDeg = m.rollDeg; }
        if (m.tasKt >= 0) { a.tasKt = m.tasKt; }
        if (m.iasKt >= 0) { a.iasKt = m.iasKt; }
        if (m.mach >= 0) { a.mach = m.mach; }
        if (m.magHeadingDeg >= 0) { a.magHeadingDeg = m.magHeadingDeg; }
        if (m.hasPosition) { updatePosition(a, m, now); }
    }

    void Tracker::expire(double now, double maxAge) {
        std::lock_guard<std::mutex> lck(mtx);
        for (auto it = aircraft.begin(); it != aircraft.end();) {
            if (now - it->second.lastSeen > maxAge) { it = aircraft.erase(it); }
            else { ++it; }
        }
    }

    std::vector<Aircraft> Tracker::snapshot() {
        std::lock_guard<std::mutex> lck(mtx);
        std::vector<Aircraft> v;
        v.reserve(aircraft.size());
        for (const auto& [k, a] : aircraft) { v.push_back(a); }
        return v;
    }

    void Tracker::clear() {
        std::lock_guard<std::mutex> lck(mtx);
        aircraft.clear();
    }
}
