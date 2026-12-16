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
        DetectorConfig dc = c.detector;
        if (std::abs(centerFreqHz - 1090e6) < fs / 2 + 2e6) { dc.rejectImpulses = false; }   // ADS-B replies are broadband pulses
        // Speech pauses can leave just a small patch above the RF noise
        // floor. Admit weaker candidates only for a separate pilot test.
        const float threshold = dc.thresholdDb;
        const bool broadcast = centerFreqHz + fs/2 >= 87.5e6 && centerFreqHz - fs/2 <= 108e6;
        if (broadcast) { dc.thresholdDb = std::min(6.0f, threshold); }
        auto dets = detectSignals(x, len, fs, dc);
        std::sort(dets.begin(), dets.end(), [](const Detection& a, const Detection& b) { return a.snrDb > b.snrDb; });
        std::vector<double> pilots;
        if (broadcast) {
            int probes = 0;
            for (const auto& d : dets) {
                const double freq = centerFreqHz + d.offsetHz;
                if (freq < 87.5e6 || freq > 108e6 || d.bandwidthHz < 4000 || d.bandwidthHz > 250000 ||
                    d.snrDb < 4 || d.peakDb < threshold - 4) { continue; }
                if (std::any_of(pilots.begin(), pilots.end(), [&](double p) { return std::abs(p-d.offsetHz) < 75000; })) { continue; }
                if (++probes > 4) { break; }
                if (broadcastPilot(x, len, fs, d.offsetHz)) { pilots.push_back(d.offsetHz); }
            }
            dets.erase(std::remove_if(dets.begin(), dets.end(), [&](const Detection& d) {
                if (std::find(pilots.begin(),pilots.end(),d.offsetHz) != pilots.end()) { return false; }
                return d.peakDb < threshold || std::any_of(pilots.begin(), pilots.end(),
                    [&](double p) { return std::abs(p-d.offsetHz) < 75000; });
            }),dets.end());
        }

        struct Result {
            double freq;
            Detection det;
            bool analysed;
            Features feat;
            Classification cls;
        };
        std::vector<Result> results;
        int analysed = 0;

        // Wide-shift FSK with slow symbols (pagers) shows up as two narrow tones with a gap between them.
        // Try each such pair as one channel and keep the merge only when the result is FSK: two unrelated
        // carriers beat against each other, so together they never look like a constant-envelope FSK signal.
        std::vector<bool> used(dets.size(), false);
        auto fskLabel = [](const std::string& l) {
            for (const char* k : { "FSK", "pager", "DMR", "NXDN", "RTTY", "GMSK" }) {
                if (l.find(k) != std::string::npos) { return true; }
            }
            return false;
        };
        // Pair tries have their own small budget so that, in a crowded band, they never take
        // feature analysis away from the signals themselves (only a kept merge counts as analysed)
        int pairTries = 0;
        const int MAX_PAIR_TRIES = 4;
        for (size_t i = 0; i < dets.size() && pairTries < MAX_PAIR_TRIES; i++) {
            for (size_t j = i + 1; j < dets.size() && !used[i] && pairTries < MAX_PAIR_TRIES; j++) {
                const Detection &a = dets[i], &b = dets[j];
                if (used[j] || a.bandwidthHz >= 4000.0 || b.bandwidthHz >= 4000.0) { continue; }
                double sep = std::abs(a.offsetHz - b.offsetHz);
                if (sep < 2500.0 || sep > 12500.0 || std::abs(a.snrDb - b.snrDb) > 4.0f) { continue; }
                pairTries++;
                Detection m;
                double lo = std::min(a.offsetHz - a.bandwidthHz / 2, b.offsetHz - b.bandwidthHz / 2);
                double hi = std::max(a.offsetHz + a.bandwidthHz / 2, b.offsetHz + b.bandwidthHz / 2);
                m.offsetHz = (lo + hi) / 2;
                m.bandwidthHz = hi - lo;
                // Mean in-band power over the floor across the merged band (the gap adds bandwidth, not power)
                double p = std::pow(10.0, a.snrDb / 10.0) * a.bandwidthHz + std::pow(10.0, b.snrDb / 10.0) * b.bandwidthHz;
                m.snrDb = (float)(10.0 * std::log10(p / m.bandwidthHz));
                m.peakDb = std::max(a.peakDb, b.peakDb);
                double chRate = 0.0;
                auto ch = extractChannel(x, len, fs, m.offsetHz, m.bandwidthHz, chRate);
                Result r;
                r.freq = centerFreqHz + m.offsetHz;
                r.det = m;
                r.analysed = true;
                r.feat = extractFeatures(ch, chRate, m);
                r.cls = classify(r.feat, r.freq);
                if (!fskLabel(r.cls.label)) { continue; }
                analysed++;
                used[i] = used[j] = true;
                results.push_back(r);
            }
        }

        for (size_t di = 0; di < dets.size(); di++) {
            if (used[di]) { continue; }
            const Detection& d = dets[di];
            Result r;
            r.freq = centerFreqHz + d.offsetHz;
            r.det = d;
            r.analysed = false;
            r.feat.bandwidthHz = d.bandwidthHz;
            r.feat.snrDb = d.snrDb;
            if (std::find(pilots.begin(), pilots.end(), d.offsetHz) != pilots.end()) {
                r.feat.stereoPilot = true;
                r.analysed = true;
                r.cls = { "WFM broadcast (stereo)", "19 kHz pilot detected in wideband FM", "radio:WFM", 0.95f, "" };
            }
            else if (d.bandwidthHz > c.maxChannelBandwidthHz) {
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
        if (f && f->burstSeconds > 0.0f && f->burstSeconds < 0.4f) { t.shortBursts++; }
        if (f && f->onThroughout) { t.onThroughout++; }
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
        // A previous talk spurt must not turn current hiss or data into voice.
        if (s.cls.label == "NFM voice" && cls.label != "NFM voice") { s.cls = cls; }
        // Most passes catch a short burst cut by the window edge, so whole bursts shorter than any POCSAG transmission
        // (0.47 s at least) say this is not a pager, unless at least as many passes saw it on for the whole window:
        // then the short "burst" was a fade in a long transmission
        if (t.shortBursts > t.onThroughout && s.cls.label == "POCSAG pager") {
            s.cls.label = "FSK data bursts (telemetry?)";
            s.cls.details += ", bursts too short for POCSAG";
            s.cls.decoder.clear();
            s.cls.confidence = std::min(s.cls.confidence, 0.5f);
        }
    }
}
