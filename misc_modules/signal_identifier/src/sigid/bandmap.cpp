#include "bandmap.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace sigid {
    std::vector<double> scanCentres(double startHz, double stopHz, double sampleRate, double usable, int sweep) {
        std::vector<double> c;
        if (stopHz < startHz) { std::swap(startHz, stopHz); }
        double step = sampleRate * usable;
        if (step <= 0) { return c; }
        double span = stopHz - startHz;
        if (span <= step) {
            double mid = (startHz + stopHz) / 2.0;
            if (sweep & 1) {
                // Two windows an eighth of a step either side of the middle: together they cover the range,
                // and each one's DC spike falls well inside the other
                c.push_back(mid - step / 8.0);
                c.push_back(mid + step / 8.0);
            }
            else { c.push_back(mid); }
            return c;
        }
        int n = (int)std::ceil(span / step);
        double first = startHz + step / 2.0;
        // Spread the windows evenly so the last one does not hang past the stop frequency
        double pitch = n > 1 ? (span - step) / (n - 1) : 0;
        if (sweep & 1) {
            // Half a step down, plus one more window, so both ends stay covered
            for (int i = 0; i <= n; i++) { c.push_back(first - pitch / 2.0 + i * pitch); }
        }
        else {
            for (int i = 0; i < n; i++) { c.push_back(first + i * pitch); }
        }
        return c;
    }

    void BandMap::addPass(const std::vector<TrackedSignal>& sigs, double centreHz, double sampleRate, double now, int sweep, double usable) {
        double half = sampleRate * usable / 2.0;
        for (const auto& s : sigs) {
            if (!s.activeNow) { continue; }
            if (std::abs(s.freqHz - centreHz) > half) { continue; }
            // The receiver's own DC spike sits exactly at the centre and spoils any signal on top of it: skip both,
            // the next (shifted) sweep sees that signal clear of the spike
            if (std::abs(s.freqHz - centreHz) < std::max(3000.0, s.bandwidthHz / 2.0 + 2000.0)) { continue; }
            add(s, now, sweep);
        }
    }

    void BandMap::add(const TrackedSignal& s, double now, int sweep) {
        MapEntry* best = nullptr;
        double bestD = 0;
        for (auto& e : list) {
            double tol = std::max(3000.0, 0.5 * std::max(e.bandwidthHz, s.bandwidthHz));
            double d = std::abs(e.freqHz - s.freqHz);
            if (d <= tol && (!best || d < bestD)) {
                best = &e;
                bestD = d;
            }
        }
        if (!best) {
            MapEntry e;
            e.id = nextId++;
            e.freqHz = s.freqHz;
            e.bandwidthHz = s.bandwidthHz;
            e.snrDb = e.bestSnrDb = s.snrDb;
            e.cls = s.cls;
            e.hits = 1;
            e.sweepsSeen = 1;
            e.lastSweep = sweep;
            e.firstSeen = e.lastSeen = now;
            auto it = std::lower_bound(list.begin(), list.end(), e.freqHz, [](const MapEntry& a, double f) { return a.freqHz < f; });
            list.insert(it, e);
            return;
        }
        MapEntry& e = *best;
        // Weighted towards stronger observations
        double w = 1.0 / (e.hits + 1);
        e.freqHz += (s.freqHz - e.freqHz) * w;
        e.bandwidthHz += (s.bandwidthHz - e.bandwidthHz) * w;
        e.snrDb = s.snrDb;
        e.bestSnrDb = std::max(e.bestSnrDb, s.snrDb);
        // Keep the most confident classification; a decoder-backed label beats a generic one of equal confidence
        bool better = s.cls.confidence > e.cls.confidence + 0.05f ||
                      (std::abs(s.cls.confidence - e.cls.confidence) <= 0.05f && !s.cls.decoder.empty() && e.cls.decoder.empty());
        if (better) { e.cls = s.cls; }
        e.hits++;
        if (sweep != e.lastSweep) {
            e.sweepsSeen++;
            e.lastSweep = sweep;
        }
        e.lastSeen = now;
        std::sort(list.begin(), list.end(), [](const MapEntry& a, const MapEntry& b) { return a.freqHz < b.freqHz; });
    }

    int BandMap::missingSince(double centreHz, double sampleRate, double visitStart, double usable) const {
        double half = sampleRate * usable / 2.0;
        int n = 0;
        for (const auto& e : list) {
            if (std::abs(e.freqHz - centreHz) > half) { continue; }
            // Not the DC-spike zone, which addPass never fills on this visit
            if (std::abs(e.freqHz - centreHz) < std::max(3000.0, e.bandwidthHz / 2.0 + 2000.0)) { continue; }
            if (e.lastSeen < visitStart) { n++; }
        }
        return n;
    }

    int activityChange(const std::vector<TrackedSignal>& before, const std::vector<TrackedSignal>& after) {
        auto unmatched = [](const std::vector<TrackedSignal>& a, const std::vector<TrackedSignal>& b) {
            int n = 0;
            for (const auto& s : a) {
                if (!s.activeNow) { continue; }
                bool found = false;
                for (const auto& t : b) {
                    if (t.activeNow && std::abs(s.freqHz - t.freqHz) <= std::max(3000.0, 0.5 * std::max(s.bandwidthHz, t.bandwidthHz))) {
                        found = true;
                        break;
                    }
                }
                n += !found;
            }
            return n;
        };
        return unmatched(before, after) + unmatched(after, before);
    }

    bool stayLonger(int passesHere, int basePasses, int maxPasses, int changedLastPass, int missing) {
        if (passesHere < basePasses) { return true; }
        if (passesHere >= std::max(basePasses, maxPasses)) { return false; }
        return changedLastPass > 0 || missing > 0;
    }

    bool BandMap::writeCsv(const std::string& path) const {
        FILE* f = fopen(path.c_str(), "w");
        if (!f) { return false; }
        fprintf(f, "frequency_hz,bandwidth_hz,best_snr_db,type,confidence,details,decoder,hits,sweeps_seen\n");
        for (const auto& e : list) {
            std::string d = e.cls.details;
            for (char& c : d) {
                if (c == '"') { c = '\''; }
            }
            fprintf(f, "%.0f,%.0f,%.1f,\"%s\",%.2f,\"%s\",%s,%d,%d\n", e.freqHz, e.bandwidthHz, e.bestSnrDb, e.cls.label.c_str(),
                    e.cls.confidence, d.c_str(), e.cls.decoder.c_str(), e.hits, e.sweepsSeen);
        }
        fclose(f);
        return true;
    }

    std::string signalGroup(const Classification& c) {
        const std::string& d = c.decoder;
        if (c.confidence < 0.3f || c.label == "Unknown") { return "unknown"; }
        if (c.label.find("Carrier") != std::string::npos) { return "carrier"; }
        if (!d.empty() && d.rfind("radio:", 0) != 0) { return "decoder"; }
        if (d.rfind("radio:", 0) == 0) { return "voice"; }
        return "digital";
    }
}
