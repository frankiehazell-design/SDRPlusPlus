#include "sigid.h"

namespace sigid {
    void Analyzer::setConfig(const AnalyzerConfig& c) {
        std::lock_guard<std::mutex> lck(mtx);
        cfg = c;
    }

    AnalyzerConfig Analyzer::getConfig() {
        std::lock_guard<std::mutex> lck(mtx);
        return cfg;
    }

    uint64_t Analyzer::passCount() {
        std::lock_guard<std::mutex> lck(mtx);
        return pass;
    }

    void Analyzer::clear() {
        std::lock_guard<std::mutex> lck(mtx);
        tracks.clear();
    }

    std::vector<TrackedSignal> Analyzer::signals() {
        std::lock_guard<std::mutex> lck(mtx);
        std::vector<TrackedSignal> out;
        out.reserve(tracks.size());
        for (const auto& t : tracks) { out.push_back(t.sig); }
        std::sort(out.begin(), out.end(), [](const TrackedSignal& a, const TrackedSignal& b) { return a.freqHz < b.freqHz; });
        return out;
    }

    void Analyzer::analyze(const cf* x, size_t len, double fs, double centerFreqHz) {
        AnalyzerConfig c = getConfig();

        // Heavy work happens without holding the lock
        auto dets = detectSignals(x, len, fs, c.detector);
        std::sort(dets.begin(), dets.end(), [](const Detection& a, const Detection& b) { return a.snrDb > b.snrDb; });

        struct Result {
            double freq;
            Detection det;
            bool analysed;
            Features feat;
            Classification cls;
        };
        std::vector<Result> results;
        int analysed = 0;
        for (const auto& d : dets) {
            Result r;
            r.freq = centerFreqHz + d.offsetHz;
            r.det = d;
            r.analysed = false;
            r.feat.bandwidthHz = d.bandwidthHz;
            r.feat.snrDb = d.snrDb;
            if (d.bandwidthHz > c.maxChannelBandwidthHz) {
                r.cls = classify(r.feat, r.freq);
            }
            else if (analysed < c.maxAnalyzedPerPass) {
                double chRate = 0.0;
                auto ch = extractChannel(x, len, fs, d.offsetHz, d.bandwidthHz, chRate);
                r.feat = extractFeatures(ch, chRate, d);
                r.cls = classify(r.feat, r.freq);
                r.analysed = true;
                analysed++;
            }
            else {
                r.cls.label = "Signal";
                r.cls.details = "not analysed (too many signals this pass)";
                r.cls.confidence = 0.05f;
            }
            results.push_back(r);
        }

        std::lock_guard<std::mutex> lck(mtx);
        pass++;
        std::vector<bool> matched(tracks.size(), false);
        for (const auto& r : results) {
            // Nearest unmatched track that overlaps this detection
            long best = -1;
            double bestDist = 0.0;
            for (size_t i = 0; i < tracks.size(); i++) {
                if (matched[i]) { continue; }
                double dist = std::abs(tracks[i].sig.freqHz - r.freq);
                double tol = std::max(2000.0, 0.5 * std::max(tracks[i].sig.bandwidthHz, r.det.bandwidthHz));
                if (dist <= tol && (best < 0 || dist < bestDist)) {
                    best = (long)i;
                    bestDist = dist;
                }
            }
            if (best < 0) {
                Track t;
                t.sig.id = nextId++;
                t.sig.freqHz = r.freq;
                t.sig.bandwidthHz = r.det.bandwidthHz;
                t.sig.firstSeen = pass;
                tracks.push_back(t);
                matched.push_back(true);
                best = (long)tracks.size() - 1;
            }
            else {
                matched[best] = true;
            }
            update(tracks[best], r.freq, r.det, r.analysed ? &r.feat : nullptr, r.cls);
        }

        for (auto& t : tracks) { t.sig.activeNow = (t.sig.lastSeen == pass); }
        tracks.erase(std::remove_if(tracks.begin(), tracks.end(), [&](const Track& t) {
            return pass - t.sig.lastSeen > (uint64_t)c.forgetAfterPasses;
        }), tracks.end());
    }

    void Analyzer::update(Track& t, double freq, const Detection& d, const Features* f, const Classification& cls) {
        TrackedSignal& s = t.sig;
        if (s.timesSeen == 0) {
            s.freqHz = freq;
            s.bandwidthHz = d.bandwidthHz;
        }
        else {
            s.freqHz += 0.3 * (freq - s.freqHz);
            s.bandwidthHz += 0.3 * (d.bandwidthHz - s.bandwidthHz);
        }
        s.snrDb = d.snrDb;
        s.lastSeen = pass;
        s.timesSeen++;
        if (f) { s.feat = *f; }
        else {
            s.feat.bandwidthHz = d.bandwidthHz;
            s.feat.snrDb = d.snrDb;
        }

        // Vote: decay old opinions a little, add this pass's label weighted by confidence
        for (auto& v : t.votes) { v.second *= 0.9f; }
        bool found = false;
        for (auto& v : t.votes) {
            if (v.first.label == cls.label) {
                v.first = cls;
                v.second += cls.confidence;
                found = true;
                break;
            }
        }
        if (!found) { t.votes.push_back({ cls, cls.confidence }); }

        float total = 0.0f;
        size_t bi = 0;
        for (size_t i = 0; i < t.votes.size(); i++) {
            total += t.votes[i].second;
            if (t.votes[i].second > t.votes[bi].second) { bi = i; }
        }
        s.cls = t.votes[bi].first;
        if (total > 0.0f) {
            // Agreement across passes raises confidence, disagreement lowers it
            s.cls.confidence = t.votes[bi].first.confidence * (0.5f + 0.5f * t.votes[bi].second / total);
        }
    }
}
