#include "fsk4.h"
#include <cmath>
#include <cstring>

namespace dmr {
    static const double PI = 3.14159265358979323846;

    std::vector<float> rrcTaps(int sps, double a, int span) {
        int n = span * sps + 1;
        std::vector<float> h(n);
        double sum = 0;
        for (int i = 0; i < n; i++) {
            double t = (i - (n - 1) / 2.0) / sps;
            double v;
            if (std::abs(t) < 1e-9) { v = 1 - a + 4 * a / PI; }
            else if (std::abs(std::abs(4 * a * t) - 1) < 1e-9) {
                v = a / std::sqrt(2.0) * ((1 + 2 / PI) * std::sin(PI / (4 * a)) + (1 - 2 / PI) * std::cos(PI / (4 * a)));
            }
            else { v = (std::sin(PI * t * (1 - a)) + 4 * a * t * std::cos(PI * t * (1 + a))) / (PI * t * (1 - (4 * a * t) * (4 * a * t))); }
            h[i] = (float)v;
            sum += v;
        }
        for (auto& x : h) { x /= (float)sum; }
        return h;
    }

    std::vector<float> lowpassTaps(double fc, double fs, int n) {
        std::vector<float> h(n);
        double c = fc / fs, sum = 0;
        for (int i = 0; i < n; i++) {
            double m = i - (n - 1) / 2.0;
            double v = (m == 0) ? 2 * c : std::sin(2 * PI * c * m) / (PI * m);
            v *= 0.54 - 0.46 * std::cos(2 * PI * i / (n - 1));
            h[i] = (float)v;
            sum += v;
        }
        for (auto& x : h) { x /= (float)sum; }
        return h;
    }

    Discriminator::Discriminator(double channelHz, int sps) {
        lp = lowpassTaps(channelHz, SAMPLE_RATE, 41);
        rrc = rrcTaps(sps, 0.2, 8);
        chist.assign(lp.size() * 2, 0);
        dhist.assign(rrc.size() * 2, 0);
    }

    float Discriminator::push(std::complex<float> x) {
        const int N = (int)lp.size(), M = (int)rrc.size();
        chist[cpos] = x;
        chist[cpos + N] = x;
        cpos = (cpos + 1) % N;
        std::complex<float> y = 0;
        const std::complex<float>* h = &chist[cpos];
        for (int k = 0; k < N; k++) { y += h[k] * lp[k]; }
        float d = std::arg(y * std::conj(last));
        last = y;
        dhist[dpos] = d;
        dhist[dpos + M] = d;
        dpos = (dpos + 1) % M;
        float z = 0;
        const float* g = &dhist[dpos];
        for (int k = 0; k < M; k++) { z += g[k] * rrc[k]; }
        return z;
    }

    int sliceDibit(float v) {
        if (v > 2.0f) { return 1; }
        if (v > 0.0f) { return 0; }
        if (v > -2.0f) { return 2; }
        return 3;
    }

    std::vector<int> hexToSymbols(const char* hex) {
        std::vector<int> s;
        for (const char* p = hex; *p; p++) {
            int v = (*p >= 'A') ? (*p - 'A' + 10) : (*p - '0');
            for (int sh = 2; sh >= 0; sh -= 2) {
                int d = (v >> sh) & 3;
                s.push_back(d == 1 ? 3 : d == 0 ? 1 : d == 2 ? -1 : -3);
            }
        }
        return s;
    }

    SyncFinder::SyncFinder(int sps, int before, int after) : sps(sps), before(before), after(after) {}

    void SyncFinder::addPattern(int id, const std::vector<int>& symbols, float threshold) {
        Pattern p;
        p.id = id;
        p.threshold = threshold;
        double m = 0;
        for (int s : symbols) { m += s; }
        m /= symbols.size();
        double nn = 0;
        for (int s : symbols) {
            p.sym.push_back((float)(s - m));
            nn += (s - m) * (s - m);
        }
        p.mean = (float)m;
        p.norm = (float)std::sqrt(nn);
        patterns.push_back(p);
        maxLen = std::max(maxLen, (int)symbols.size());
        size_t need = (size_t)((before + after + maxLen + 8) * sps) * 2;
        size_t sz = 1;
        while (sz < need) { sz <<= 1; }
        ring.assign(sz, 0.0f);
    }

    float SyncFinder::at(int64_t t) const {
        if (t < 0 || t >= n || n - t >= (int64_t)ring.size()) { return 0.0f; }
        return ring[(size_t)t & (ring.size() - 1)];
    }

    bool SyncFinder::available(int64_t t) const { return t >= 0 && t < n && n - t < (int64_t)ring.size(); }

    float SyncFinder::symbol(const SyncHit& h, int k) const {
        return (at(h.t0 + (int64_t)k * sps) - h.dc) / h.gain;
    }

    int SyncFinder::dibit(const SyncHit& h, int k) const { return sliceDibit(symbol(h, k)); }

    void SyncFinder::push(float x) {
        ring[(size_t)n & (ring.size() - 1)] = x;
        n++;

        // Correlate each pattern ending at the newest sample
        for (const auto& p : patterns) {
            int L = (int)p.sym.size();
            int64_t s = n - 1 - (int64_t)(L - 1) * sps;
            if (s < 0) { continue; }
            float xm = 0;
            for (int k = 0; k < L; k++) { xm += at(s + (int64_t)k * sps); }
            xm /= L;
            float c = 0, xx = 0;
            for (int k = 0; k < L; k++) {
                float v = at(s + (int64_t)k * sps) - xm;
                c += p.sym[k] * v;
                xx += v * v;
            }
            if (xx <= 1e-12f) { continue; }
            float corr = c / (p.norm * std::sqrt(xx));
            if (corr < p.threshold) { continue; }
            if (s - lastFired < (int64_t)L * sps) { continue; }
            if (hasCand && s - cand.t0 < sps) {
                if (corr <= cand.corr) { continue; }
            }
            else if (hasCand) {
                ready.push_back(cand);   // an earlier, separate candidate
                lastFired = cand.t0;
            }
            // Least-squares gain and offset over the sync symbols
            float g = c / (p.norm * p.norm);
            if (g <= 0) { continue; }
            hasCand = true;
            cand.pattern = p.id;
            cand.t0 = s;
            cand.corr = corr;
            cand.gain = g;
            cand.dc = xm - g * p.mean;
        }
        if (hasCand && n - 1 - cand.t0 > (int64_t)(maxLen + 1) * sps) {
            ready.push_back(cand);
            lastFired = cand.t0;
            hasCand = false;
        }
        // Hand over once enough symbols after the sync have arrived
        while (!ready.empty() && n - 1 >= ready.front().t0 + (int64_t)after * sps + sps) {
            SyncHit h = ready.front();
            ready.pop_front();
            if (h.t0 - (int64_t)before * sps >= 0 && available(h.t0 - (int64_t)before * sps) && onHit) { onHit(h); }
        }
    }
}
