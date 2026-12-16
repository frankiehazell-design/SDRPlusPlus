#include "fsk.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace ism {
    // Frames longer than this are not remotes, and capping keeps the search cheap at high bit rates
    static const size_t MAX_FRAME = 1024, MAX_SEARCH = 2048;

    // Drop the 1010... preamble: its length depends on when the detector caught the burst
    static std::vector<uint8_t> body(const std::vector<uint8_t>& b) {
        size_t i = 0;
        while (i + 1 < b.size() && b[i] != b[i + 1]) { i++; }
        size_t end = std::min(b.size(), i + MAX_SEARCH);
        return std::vector<uint8_t>(b.begin() + i, b.begin() + end);
    }

    // Fraction of positions where f[i] != f[i + p]
    static double mismatch(const uint8_t* f, size_t n, size_t p) {
        if (n <= p) { return 1.0; }
        size_t d = 0;
        for (size_t i = 0; i + p < n; i++) { d += f[i] != f[i + p]; }
        return (double)d / (double)(n - p);
    }

    // A frame worth reporting carries data: not constant, not a pure tone pattern, not periodic with a short period
    static bool carriesData(const uint8_t* f, size_t n) {
        if (n < 32) { return false; }
        size_t ones = 0, same = 0;
        for (size_t i = 0; i < n; i++) {
            ones += f[i];
            if (i && f[i] == f[i - 1]) { same++; }
        }
        if (ones < n * 15 / 100 || ones > n * 85 / 100 || same < n / 10) { return false; }
        for (size_t p = 1; p < 16; p++) {
            if (mismatch(f, n, p) < 0.10) { return false; }
        }
        return true;
    }

    FskRemote repeatedFrame(const std::vector<uint8_t>& bits) {
        FskRemote r;
        auto b = body(bits);
        const size_t n = b.size();
        for (size_t p = 32; p <= MAX_FRAME && p * 2 <= n; p++) {
            // At most 3% of bits may differ between neighbouring copies (a repeat counter, a sliced edge)
            size_t limit = std::max<size_t>(2, (n - p) * 3 / 100), d = 0;
            for (size_t i = 0; i + p < n && d <= limit; i++) { d += b[i] != b[i + p]; }
            if (d > limit || !carriesData(b.data(), p)) { continue; }
            r.bits = (int)p;
            r.repeats = (int)(n / p);
            return r;
        }
        return r;
    }

    // Same frame, allowing a few bits of shift where the preamble ended and a few flipped bits
    static bool sameFrame(const std::vector<uint8_t>& a, const std::vector<uint8_t>& b) {
        const size_t n = std::min(a.size(), b.size());
        if (n < 32 || std::max(a.size(), b.size()) - n > std::max<size_t>(8, n / 8)) { return false; }
        const size_t limit = std::max<size_t>(2, n * 3 / 100);
        for (int s = -3; s <= 3; s++) {
            size_t d = 0, cmp = 0;
            for (size_t i = 0; i < n && d <= limit; i++) {
                long j = (long)i + s;
                if (j < 0 || (size_t)j >= b.size()) { continue; }
                d += a[i] != b[(size_t)j];
                cmp++;
            }
            if (d <= limit && cmp + 4 >= n) { return true; }
        }
        return false;
    }

    FskRemote FskRemoteTracker::add(const FskBurst& b) {
        FskRemote out;
        const FskRemote inside = repeatedFrame(b.bits);
        std::vector<uint8_t> frame = body(b.bits);
        if (inside.repeats >= 2) { frame.resize((size_t)inside.bits); }
        if (frame.size() > MAX_FRAME || !carriesData(frame.data(), frame.size())) { return out; }

        const int64_t window = (int64_t)(0.5 * SAMPLE_RATE);
        recent.erase(std::remove_if(recent.begin(), recent.end(), [&](const Frame& f) { return b.endSample - f.end > window; }),
                     recent.end());

        const int count = std::max(1, inside.repeats);
        for (auto& f : recent) {
            if (std::fabs(f.freq - b.freqOffsetHz) > 20000 || std::abs(f.bitUs - b.bitUs) * 100 > f.bitUs * 15 ||
                std::fabs(f.dev - b.deviationHz) > f.dev * 0.35 || !sameFrame(f.body, frame)) {
                continue;
            }
            const bool first = f.repeats < 2;
            f.repeats += count;
            f.end = b.endSample;
            out = { (int)frame.size(), f.repeats, b.bitUs, (int)std::lround(b.deviationHz), first };
            return out;
        }
        recent.push_back({ frame, b.endSample, b.freqOffsetHz, b.deviationHz, b.bitUs, count });
        if (recent.size() > 32) { recent.erase(recent.begin()); }
        if (count >= 2) { out = { (int)frame.size(), count, b.bitUs, (int)std::lround(b.deviationHz), true }; }
        return out;
    }
}
