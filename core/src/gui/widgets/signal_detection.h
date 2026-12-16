#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

// Lightweight display-spectrum heuristic. It identifies occupied regions, not
// modulation types or individual transmitters. All coordinates are in FFT bins.
namespace signal_detection {
    struct Peak {
        int left, right; // Inclusive.
        double center;
        float level;     // Strongest displayed sample, in dBFS.
    };

    inline std::vector<Peak> findPeaks(const float* db, int count) {
        if (!db || count < 5) { return {}; }
        // The renderer uses -1000 for missing samples. Never bridge a data gap.
        const auto valid = [](float x) { return std::isfinite(x) && x > -300 && x < 300; };

        std::vector<float> scratch;
        scratch.reserve(count);
        for (int i = 1; i < count; ++i) {
            if (valid(db[i]) && valid(db[i-1])) { scratch.push_back(std::abs(db[i] - db[i-1])); }
        }
        if (scratch.size() < 3) { return {}; }
        auto median = scratch.begin() + scratch.size() / 2;
        std::nth_element(scratch.begin(), median, scratch.end());
        // Adjacent differences are insensitive to slow changes in receiver gain.
        const float noise = (std::min)(*median, 4.0f);
        const float edge = (std::max)(4.0f, 2.0f * noise);
        const float threshold = (std::max)(10.0f, 4.5f * noise);
        const float isolated = (std::max)(14.0f, 5.5f * noise);

        // Deep filter skirts and narrow notches are not representative noise
        // samples. Keep them from dragging down the floor across the passband.
        scratch.clear();
        for (int i = 0; i < count; ++i) {
            if (valid(db[i])) { scratch.push_back(db[i]); }
        }
        auto lower = scratch.begin() + scratch.size() / 6;
        std::nth_element(scratch.begin(), lower, scratch.end());
        const float skirtLimit = *lower - 4.0f;

        // Estimate the floor from the quiet part of each tile. Propagate a
        // neighbouring floor across sudden upward steps (wide occupied bands),
        // while allowing a slowly sloping baseline in either direction.
        const int tiles = std::clamp(count / 48, 1, 32);
        std::vector<float> floor(tiles);
        for (int t = 0; t < tiles; ++t) {
            scratch.clear();
            for (int i = t * count / tiles; i < (t+1) * count / tiles; ++i) {
                if (valid(db[i])) { scratch.push_back(db[i]); }
            }
            if (scratch.empty()) { floor[t] = 300; continue; }
            auto quiet = scratch.begin() + (scratch.size() - 1) / 4;
            std::nth_element(scratch.begin(), quiet, scratch.end());
            floor[t] = (std::max)(skirtLimit, *quiet + 0.7f * noise);
        }
        for (int t = 1; t < tiles; ++t) {
            if (floor[t] > floor[t-1] + 7) { floor[t] = floor[t-1]; }
        }
        for (int t = tiles - 2; t >= 0; --t) {
            if (floor[t] > floor[t+1] + 7) { floor[t] = floor[t+1]; }
        }
        std::vector<float> above(count);
        for (int i = 0; i < count; ++i) {
            const float pos = std::clamp((i + 0.5f) * tiles / count - 0.5f, 0.0f, (float)(tiles - 1));
            const int t = (int)pos;
            const float local = floor[t] + (pos - t) * (floor[(std::min)(t+1, tiles-1)] - floor[t]);
            above[i] = valid(db[i]) ? db[i] - local : -1000;
        }

        struct Candidate { Peak peak; float prominence; };
        std::vector<Candidate> candidates;
        const auto add = [&](int l, int r) {
            int top = l;
            double weighted = 0, total = 0;
            for (int i = l; i <= r; ++i) {
                if (db[i] > db[top]) { top = i; }
                // Saturating the weight keeps one loud sideband from pulling
                // the estimated centre away from the occupied bandwidth.
                const double weight = std::clamp(above[i] - edge + 2, 0.0f, 12.0f);
                weighted += i * weight;
                total += weight;
            }
            if (above[top] < (l == r ? isolated : threshold) || total == 0) { return; }
            double center = weighted / total;
            // Interpolate narrow carriers on a parabola in log power. Use
            // the whole region for broad signals and flat-topped peaks.
            if (r-l < 4 && top > 0 && top + 1 < count &&
                valid(db[top-1]) && valid(db[top+1]) &&
                db[top] > db[top-1] && db[top] > db[top+1]) {
                const double curvature = 2.0 * db[top] - db[top-1] - db[top+1];
                center = top + 0.5 * (db[top+1] - db[top-1]) / curvature;
            }
            candidates.push_back({ { l, r, std::clamp(center, (double)l, (double)r), db[top] }, above[top] });
        };

        for (int i = 0; i < count;) {
            if (above[i] < edge) { ++i; continue; }
            int left = i++;
            while (i < count) {
                if (above[i] >= edge) { ++i; continue; }
                // Close a one-bin notch between sustained shoulders.
                if (valid(db[i]) && i - left >= 2 && i + 2 < count && above[i+1] >= edge && above[i+2] >= edge) {
                    i += 3;
                    continue;
                }
                break;
            }
            const int right = i - 1;
            // Split neighbouring emitters only at a substantial valley.
            // A three-bin median suppresses single-bin fades in wide signals.
            float high = above[left], low = high;
            int valley = left;
            for (int j = left + 1; j <= right; ++j) {
                float a = above[j];
                if (right - left >= 6 && j < right) {
                    a = std::clamp(a, (std::min)(above[j-1], above[j+1]), (std::max)(above[j-1], above[j+1]));
                }
                const float shoulder = (std::min)(high, a);
                // A valley still above the detection threshold can be the
                // centre of one modulated channel with two strong lobes.
                if (low < threshold && shoulder - low >= threshold && low < 0.6f * shoulder) {
                    add(left, valley);
                    left = valley + 1;
                    high = low = a;
                    valley = j;
                }
                else if (a >= high) { high = low = a; valley = j; }
                else if (a < low) { low = a; valley = j; }
            }
            add(left, right);
        }

        // Keep a crowded view usable, with deterministic ordering for hit tests.
        constexpr int limit = 24;
        if (candidates.size() > limit) {
            std::nth_element(candidates.begin(), candidates.begin() + limit, candidates.end(), [](const Candidate& a, const Candidate& b) {
                return a.prominence == b.prominence ? a.peak.left < b.peak.left : a.prominence > b.prominence;
            });
            candidates.resize(limit);
            std::sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) { return a.peak.left < b.peak.left; });
        }
        std::vector<Peak> peaks;
        peaks.reserve(candidates.size());
        for (const auto& c : candidates) { peaks.push_back(c.peak); }
        return peaks;
    }
}
