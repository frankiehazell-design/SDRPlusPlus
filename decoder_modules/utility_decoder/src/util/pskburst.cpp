#include "pskburst.h"
#include "ft8.h"

namespace util {
    PskBurstMode::PskBurstMode(const char* name, double rate, double baud, bool continuous, int expectOrder)
        : name(name), rate(rate), baud(baud), continuous(continuous), expectOrder(expectOrder) {
        reset();
    }

    void PskBurstMode::reset() {
        floorPow = -1;
        smooth = 0;
        warm = 0;
        burst.clear();
        quiet = 0;
    }

    static size_t pow2Below(size_t n) {
        size_t p = 1;
        while (p * 2 <= n) { p *= 2; }
        return p;
    }

    PskBurstMode::Result PskBurstMode::analyse(const std::vector<cf>& x, double rate, double baudGuess) {
        Result r;
        r.seconds = x.size() / rate;
        size_t N = std::min<size_t>(pow2Below(x.size()), 1 << 18);
        if (N < 256) { return r; }
        size_t off = (x.size() - N) / 2;
        // Symbol rate: |x|^2 has a line at the symbol rate (pulse shaping makes the envelope dip between symbols)
        std::vector<cf> v(N);
        double mean = 0;
        for (size_t i = 0; i < N; i++) { mean += std::norm(x[off + i]); }
        mean /= N;
        for (size_t i = 0; i < N; i++) { v[i] = cf((float)(std::norm(x[off + i]) - mean), 0.0f); }
        fft(v);
        double binHz = rate / N, best = 0, avg = 0;
        int lo = std::max(1, (int)(baudGuess * 0.9 / binHz)), hi = std::min((int)N / 2 - 1, (int)(baudGuess * 1.1 / binHz) + 1);
        int arg = -1;
        for (int k = 1; k < (int)N / 2; k++) { avg += std::norm(v[(size_t)k]); }
        avg /= (N / 2 - 1);
        for (int k = lo; k <= hi; k++) {
            double p = std::norm(v[(size_t)k]);
            if (p > best) {
                best = p;
                arg = k;
            }
        }
        if (arg > 0 && best > 12 * avg) { r.baud = arg * binHz; }
        // PSK order: raise to the M-th power; M-PSK gives a clean line at M x the offset. BPSK also shows lines at
        // 4 and 8, QPSK at 8, so take the lowest order whose line is at least half as strong as the best
        double strength[3] = { 0, 0, 0 }, freq[3] = { 0, 0, 0 };
        const int orders[3] = { 2, 4, 8 };
        for (int oi = 0; oi < 3; oi++) {
            int M = orders[oi];
            for (size_t i = 0; i < N; i++) {
                cf s = x[off + i];
                float a = std::abs(s);
                cf u = a > 0 ? s / a : cf(0, 0);
                cf p(1, 0);
                for (int k = 0; k < M; k++) { p *= u; }
                v[i] = p;
            }
            fft(v);
            double pk = 0, tot = 0;
            int pa = 0;
            for (size_t k = 0; k < N; k++) {
                double p = std::norm(v[k]);
                tot += p;
                if (p > pk) {
                    pk = p;
                    pa = (int)k;
                }
            }
            strength[oi] = pk / (tot / N);
            freq[oi] = (pa < (int)N / 2 ? pa : pa - (int)N) * binHz / M;
        }
        double top = std::max(strength[0], std::max(strength[1], strength[2]));
        if (top > 30.0) {   // noise: the biggest of N bins is about ln(N) times the average
            for (int oi = 0; oi < 3; oi++) {
                if (strength[oi] >= 0.5 * top) {
                    r.order = orders[oi];
                    r.offsetHz = freq[oi];
                    break;
                }
            }
        }
        return r;
    }

    void PskBurstMode::process(const cf* iq, int n) {
        for (int i = 0; i < n; i++) {
            t += 1.0 / rate;
            // Power smoothed over about 4 symbols, so single noise peaks don't count
            smooth += (std::norm(iq[i]) - smooth) * std::min(1.0, baud / (4.0 * rate));
            double p = smooth;
            if (++warm < (int64_t)(rate * 0.01)) {   // 10 ms to learn the noise floor
                floorPow = floorPow < 0 ? p : floorPow + (p - floorPow) * 0.01;
                continue;
            }
            if (continuous) {
                burst.push_back(iq[i]);
                if (burst.size() >= (size_t)rate) { burstDone(); }
                continue;
            }
            // Bursts: 8 dB over a floor that follows slowly and drops at once
            bool on = p > floorPow * 6.3;
            if (!on) { floorPow += (p - floorPow) * (p < floorPow ? 0.01 : 0.001); }
            else { floorPow += (p - floorPow) * 1e-5; }   // a carrier that never stops becomes the floor
            if (on) {
                burst.push_back(iq[i]);
                quiet = 0;
            }
            else if (!burst.empty()) {
                burst.push_back(iq[i]);
                if (++quiet > (int)(rate / baud * 20)) {
                    burst.resize(burst.size() - (size_t)quiet);
                    if (burst.size() > rate / baud * 64) { burstDone(); }
                    burst.clear();
                    quiet = 0;
                }
            }
        }
    }

    void PskBurstMode::burstDone() {
        Result r = analyse(burst, rate, baud);
        burst.clear();
        bursts++;
        bool match = r.baud > 0 && std::abs(r.baud - baud) < 0.03 * baud && (expectOrder == 0 || r.order == expectOrder || r.order == 0);
        if (match) { matching++; }
        const char* ord = r.order == 2 ? "BPSK" : r.order == 4 ? "QPSK" : r.order == 8 ? "8-PSK" : "PSK order unclear";
        last = fmt("%.0f Bd %s, %+.0f Hz", r.baud, ord, r.offsetHz);
        if (!match) { return; }
        // Continuous carriers report every 10 s; bursts at most twice a second
        double gap = continuous ? 10.0 : 0.5;
        if (t - lastEmit < gap) { return; }
        lastEmit = t;
        std::string len = continuous ? "carrier" : (r.seconds < 0.1 ? fmt("%.1f ms burst", r.seconds * 1000) : fmt("%.2f s burst", r.seconds));
        emit(name, len + ", " + last, fmt("%d of %d %s matched", matching, bursts, continuous ? "seconds" : "bursts"));
    }

    std::string PskBurstMode::status() {
        if (!bursts) { return continuous ? "Measuring" : "Waiting for bursts"; }
        return fmt("%d %s, %d matched; last %s", bursts, continuous ? "seconds" : "bursts", matching, last.c_str());
    }
}
