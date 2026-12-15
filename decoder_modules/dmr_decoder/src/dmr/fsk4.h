#pragma once
#include <complex>
#include <cstdint>
#include <deque>
#include <functional>
#include <vector>

namespace dmr {
    const double SAMPLE_RATE = 48000.0;

    // Root-raised-cosine taps (unit DC gain)
    std::vector<float> rrcTaps(int sps, double alpha, int spanSymbols);
    // Windowed-sinc complex low-pass taps
    std::vector<float> lowpassTaps(double cutoffHz, double fs, int n);

    // FM discriminator with channel filter and matched filter, for one symbol rate
    class Discriminator {
    public:
        Discriminator(double channelHz, int sps);
        float push(std::complex<float> x);

    private:
        std::vector<float> lp, rrc;
        std::vector<std::complex<float>> chist;
        std::vector<float> dhist;
        int cpos = 0, dpos = 0;
        std::complex<float> last { 1, 0 };
    };

    struct SyncHit {
        int pattern = -1;
        int64_t t0 = 0;      // sample index of the first sync symbol
        float gain = 1, dc = 0, corr = 0;
    };

    // Finds known symbol patterns in a filtered discriminator stream and lets the caller read symbols around them
    class SyncFinder {
    public:
        // before/after: how many symbols around the sync start the caller will read
        SyncFinder(int sps, int before, int after);
        // symbols are -3/-1/+1/+3; threshold is the normalised correlation needed
        void addPattern(int id, const std::vector<int>& symbols, float threshold);
        void push(float x);
        // Symbol value (normalised so outer levels are +-3) at symbol k from the hit's sync start
        float symbol(const SyncHit& h, int k) const;
        // 0..3 using the DMR/NXDN mapping: +3 -> 01, +1 -> 00, -1 -> 10, -3 -> 11
        int dibit(const SyncHit& h, int k) const;
        // Read without a sync: extract at an arbitrary start using the gain/dc of an earlier hit
        bool available(int64_t t) const;
        int64_t now() const { return n; }
        int sps;

        std::function<void(const SyncHit&)> onHit;

    private:
        struct Pattern {
            int id;
            std::vector<float> sym;
            float mean, norm, threshold;
        };
        float at(int64_t t) const;

        std::vector<Pattern> patterns;
        std::vector<float> ring;
        int64_t n = 0;
        int before, after, maxLen = 0;
        bool hasCand = false;
        SyncHit cand;
        std::deque<SyncHit> ready;
        int64_t lastFired = -1000000;
    };

    int sliceDibit(float v);
    std::vector<int> hexToSymbols(const char* hex);   // DMR-style: each pair of bits is a dibit
}
