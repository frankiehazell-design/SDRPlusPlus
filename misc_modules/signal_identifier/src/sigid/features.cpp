#include <algorithm>
#include "sigid.h"
#include <map>

namespace sigid {
    namespace {
        // Strength of a spectral line near `freq`, as peak / local median, in dB (magnitude spectrum)
        float lineStrengthDb(const std::vector<float>& mag, double binHz, double freq, double tolHz, double* foundFreq = nullptr) {
            if (mag.empty()) { return 0.0f; }
            long c = (long)std::lround(freq / binHz);
            long tol = std::max<long>(1, (long)std::ceil(tolHz / binHz));
            long best = -1;
            for (long i = c - tol; i <= c + tol; i++) {
                if (i < 1 || i >= (long)mag.size()) { continue; }
                if (best < 0 || mag[i] > mag[best]) { best = i; }
            }
            if (best < 0) { return 0.0f; }
            long w = 25;
            std::vector<float> around;
            for (long i = best - w; i <= best + w; i++) {
                if (i < 1 || i >= (long)mag.size() || std::abs(i - best) <= 3) { continue; }
                around.push_back(mag[i]);
            }
            if (around.size() < 8) { return 0.0f; }
            float med = percentile(around, 0.5);
            if (foundFreq) {
                // Parabolic interpolation for a finer estimate
                double off = 0.0;
                if (best > 0 && best + 1 < (long)mag.size()) {
                    double a = std::log(mag[best - 1] + 1e-20), b = std::log(mag[best] + 1e-20), g = std::log(mag[best + 1] + 1e-20);
                    double den = a - 2 * b + g;
                    if (std::abs(den) > 1e-12) { off = std::clamp(0.5 * (a - g) / den, -0.5, 0.5); }
                }
                *foundFreq = (best + off) * binHz;
            }
            return 20.0f * std::log10((mag[best] + 1e-20f) / (med + 1e-20f));
        }

        // Strongest line between minF and maxF
        float strongestLine(const std::vector<float>& mag, double binHz, double minF, double maxF, double& freqOut) {
            freqOut = 0.0;
            if (mag.empty()) { return 0.0f; }
            long lo = std::max<long>(2, (long)(minF / binHz));
            long hi = std::min<long>((long)mag.size() - 2, (long)(maxF / binHz));
            float bestDb = 0.0f;
            for (long i = lo; i <= hi; i++) {
                // only local maxima
                if (mag[i] < mag[i - 1] || mag[i] < mag[i + 1]) { continue; }
                double f;
                float db = lineStrengthDb(mag, binHz, i * binHz, 0.0, &f);
                if (db > bestDb) {
                    bestDb = db;
                    freqOut = f;
                }
            }
            // Pulse-like discriminator outputs have strong harmonics: prefer the fundamental.
            // Check the lowest sub-multiple first.
            if (freqOut > 0.0) {
                double top = freqOut;
                float topDb = bestDb;
                for (int k = 4; k >= 2; k--) {
                    double fk = top / k;
                    if (fk < minF) { continue; }
                    double fh;
                    float db = lineStrengthDb(mag, binHz, fk, std::max(2.0 * binHz, 0.01 * fk), &fh);
                    if (db > 12.0f && db > topDb - 8.0f) {
                        freqOut = fh;
                        bestDb = db;
                        break;
                    }
                }
            }
            return bestDb;
        }

        cf interp(const std::vector<cf>& x, double t) {
            size_t i = (size_t)t;
            float fr = (float)(t - (double)i);
            if (i + 1 >= x.size()) { return x.back(); }
            return x[i] * (1.0f - fr) + x[i + 1] * fr;
        }

        float interpf(const std::vector<float>& x, double t) {
            size_t i = (size_t)t;
            float fr = (float)(t - (double)i);
            if (i + 1 >= x.size()) { return x.back(); }
            return x[i] * (1.0f - fr) + x[i + 1] * fr;
        }

        // Noise-only magnitude spectra peak ~10 dB over their median across ~1000 bins;
        // the tracker's voting across passes guards against the odd fluke above this.
        constexpr float LINE_THRESHOLD_DB = 15.0f;

        // 2 or 4 FSK levels from symbol-centre frequency samples.
        // Looks at |deviation| normalised to the outer level: 4FSK has a separate
        // inner peak near 1/3, while 2FSK/GMSK only has the outer peak plus an ISI tail.
        int countFskLevels(const std::vector<float>& v) {
            if (v.size() < 32) { return 0; }
            float med = percentile(v, 0.5);
            std::vector<float> dev(v.size());
            for (size_t i = 0; i < v.size(); i++) { dev[i] = std::abs(v[i] - med); }
            float scale = percentile(dev, 0.9);
            if (scale < 1e-6f) { return 0; }

            const int NB = 24; // bins of 0.05 over 0 .. 1.2
            std::vector<float> h(NB, 0.0f);
            for (float d : dev) {
                int b = (int)(d / scale / 0.05f);
                if (b >= 0 && b < NB) { h[b] += 1.0f; }
            }
            // light smoothing
            std::vector<float> s(NB);
            for (int i = 0; i < NB; i++) {
                float a = h[i] * 2.0f, w = 2.0f;
                if (i > 0) { a += h[i - 1]; w += 1.0f; }
                if (i + 1 < NB) { a += h[i + 1]; w += 1.0f; }
                s[i] = a / w;
            }
            // outer peak: around 1.0; inner candidate: 0.2 .. 0.5
            int outer = 14;
            for (int i = 14; i < NB; i++) { if (s[i] > s[outer]) { outer = i; } }
            int inner = 4;
            for (int i = 4; i <= 10; i++) { if (s[i] > s[inner]) { inner = i; } }
            float valley = s[inner];
            for (int i = inner; i <= outer; i++) { valley = std::min(valley, s[i]); }
            bool innerPeak = s[inner] > 0.35f * s[outer] && valley < 0.7f * s[inner];
            return innerPeak ? 4 : 2;
        }
    }

    // Bursty transmitters (DMR beacons, pagers, AIS, data bursts) are often on for only part of the window.
    // Measuring across the gaps makes a constant-envelope FSK signal look amplitude-modulated, so when the
    // signal is on for less than 80% of the window, keep only its longest stretch of being on.
    // Returns false (and leaves `seg` alone) when the whole window should be used.
    static bool longestBurst(const std::vector<cf>& x, double fs, std::vector<cf>& seg, double& snrOnDb, float& wholeBurstSec, bool& onThroughout) {
        size_t n = x.size();
        size_t w = std::max<size_t>(16, (size_t)(fs * 0.002));   // ~2 ms power smoothing
        if (n < 4 * w) { return false; }
        std::vector<float> ps(n);
        double run = 0.0;
        for (size_t k = 0; k < n; k++) {
            run += std::norm(x[k]);
            if (k >= w) { run -= std::norm(x[k - w]); }
            ps[k] = (float)(run / (double)std::min(k + 1, w));
        }
        float hi = percentile(ps, 0.95);
        float thr = hi * 0.25f;   // 6 dB below the burst level
        size_t on = 0, bestStart = 0, bestLen = 0, curStart = 0, curLen = 0;
        double offSum = 0.0;
        size_t offN = 0;
        for (size_t k = 0; k < n; k++) {
            bool v = ps[k] > thr;
            if (v) {
                on++;
                if (!curLen) { curStart = k; }
                curLen++;
                if (curLen > bestLen) {
                    bestLen = curLen;
                    bestStart = curStart;
                }
            }
            else {
                curLen = 0;
                if (ps[k] < hi * 0.05f) {   // clearly off: noise only
                    offSum += ps[k];
                    offN++;
                }
            }
        }
        double share = (double)on / n;
        onThroughout = share >= 0.9;
        // Continuous, or no clear off part, or the burst is too short to analyse
        if (share >= 0.8 || offN < 2 * w || bestLen < 512) { return false; }
        // The smoothed power trails the signal by up to w samples: trim that much at both ends
        // (also drops the transmitter's power ramps)
        size_t a = bestStart + w, b = bestStart + bestLen;
        b = b > w ? b - w : 0;
        if (b <= a + 512) { return false; }
        // Started and ended inside the window (with a margin): its whole length is known
        wholeBurstSec = (bestStart > 2 * w && bestStart + bestLen + 2 * w < n) ? (float)(bestLen / fs) : 0.0f;
        seg.assign(x.begin() + a, x.begin() + b);
        double onP = 0.0;
        for (const auto& v : seg) { onP += std::norm(v); }
        onP /= seg.size();
        double noise = offSum / offN;
        snrOnDb = 10.0 * std::log10(std::max(1e-3, (onP - noise) / std::max(noise, 1e-30)) + 1.0);
        return true;
    }

    // Chirp spread spectrum: LoRa sweeps its frequency linearly across its bandwidth BW in 2^SF / BW seconds,
    // wrapping from the top back to the bottom. Steps of 1/16 of the shortest symbol (SF7) then nearly all rise
    // by the same amount, which neither FSK (flat between jumps), FM voice nor noise does.
    static void chirpMetric(const std::vector<float>& fi, double fs, double bw, Features& f) {
        const size_t n = fi.size();
        if (n < 512 || bw < 5000.0) { return; }
        size_t D = (size_t)std::max(2.0, std::round(fs * (128.0 / bw) / 16.0));
        if (n < 24 * D) { return; }
        std::vector<float> sm(n - D + 1);
        double run = 0.0;
        for (size_t k = 0; k < n; k++) {
            run += fi[k];
            if (k >= D) { run -= fi[k - D]; }
            if (k + 1 >= D) { sm[k + 1 - D] = (float)(run / D); }
        }
        std::vector<float> d;
        for (size_t k = 0; k + D < sm.size(); k += D) { d.push_back(sm[k + D] - sm[k]); }
        if (d.size() < 16) { return; }
        float sgn = percentile(d, 0.5) >= 0.0f ? 1.0f : -1.0f;
        std::vector<float> pos;
        for (float v : d) {
            if (v * sgn > 0) { pos.push_back(v * sgn); }
        }
        if (pos.size() < 8) { return; }
        float med = percentile(pos, 0.5);
        size_t good = 0;
        for (float v : d) {
            float a = v * sgn;
            if (a > 0.6f * med && a < 1.5f * med) { good++; }
        }
        f.chirpLinearity = (float)good / d.size();
        f.chirpRateHzPerS = sgn * med * fs / D;
        f.chirpSpanHz = percentile(sm, 0.98) - percentile(sm, 0.02);
    }

    // Digital voice systems are told apart by their frame sync words, not their symbol rate: DMR, P25 Phase 1,
    // System Fusion and NXDN96 all send 4800 symbols/s, dPMR and NXDN48 2400. The words are dibits (01 +3, 00 +1,
    // 10 -1, 11 -3), the same mapping all of them use. DMR, NXDN and dPMR words are those of dmr_decoder.
    namespace {
        struct SyncPattern {
            const char* proto;
            const char* hex;
            double rate;
            int minHits;   // short words occur by chance more often: ask for two
        };
        const SyncPattern SYNCS[] = {
            { "DMR", "755FD7DF75F7", 4800, 1 }, { "DMR", "DFF57D75DF5D", 4800, 1 }, { "DMR", "7F7D5DD57DFD", 4800, 1 },
            { "DMR", "D5D7F77FD757", 4800, 1 }, { "DMR", "5D577F7757FF", 4800, 1 }, { "DMR", "F7FDD5DDFD55", 4800, 1 },
            { "DMR", "7DFFD5F55D5F", 4800, 1 }, { "DMR", "D7557F5FF7F5", 4800, 1 },
            { "P25 Phase 1", "5575F5FF77FF", 4800, 1 },
            { "System Fusion (YSF)", "D471C9634D", 4800, 1 },
            { "NXDN96", "CDF59", 4800, 2 },
            { "NXDN48", "CDF59", 2400, 2 },
            { "dPMR", "57FF5F75D577", 2400, 1 },
            { "dPMR", "5FF77D", 2400, 2 },
        };

        std::vector<int> syncSymbols(const char* hex) {
            std::vector<int> out;
            for (const char* p = hex; *p; p++) {
                int v = (*p >= '0' && *p <= '9') ? *p - '0' : (*p & ~0x20) - 'A' + 10;
                for (int sh = 2; sh >= 0; sh -= 2) {
                    int d = (v >> sh) & 3;
                    static const int lv[4] = { 1, 3, -1, -3 };
                    out.push_back(lv[d]);
                }
            }
            return out;
        }
    }

    static void voiceSync(const std::vector<float>& fi, double fs, double bw, Features& f) {
        if (bw < 3000.0 || bw > 16000.0) { return; }
        std::map<std::string, std::vector<double>> hits;   // protocol -> times of the hits (s)
        for (double rate : { 2400.0, 4800.0 }) {
            const double sps = fs / rate;
            if (sps < 3.0) { continue; }
            const size_t nsym = (size_t)((fi.size() - 1) / sps) - 1;
            if (nsym < 48) { continue; }
            std::vector<float> sym(nsym), mag(nsym);
            std::vector<int> hard(nsym);
            for (int phase = 0; phase < 8; phase++) {
                const double t0 = phase * sps / 8.0;
                for (size_t k = 0; k < nsym; k++) {
                    double c = t0 + (k + 0.5) * sps;
                    long a = (long)(c - sps / 4.0), b = (long)(c + sps / 4.0);
                    double acc = 0.0;
                    for (long i = a; i <= b; i++) { acc += fi[i]; }
                    sym[k] = (float)(acc / (b - a + 1));
                    mag[k] = std::abs(sym[k]);
                }
                float outer = percentile(mag, 0.9);
                if (outer <= 0.0f) { continue; }
                size_t inner = 0;
                for (size_t k = 0; k < nsym; k++) {
                    float v = sym[k] / outer * 3.0f;
                    hard[k] = v > 2.0f ? 3 : v > 0.0f ? 1 : v > -2.0f ? -1 : -3;
                    inner += hard[k] == 1 || hard[k] == -1;
                }
                // Only a real 4-level signal: many sync words use the outer levels alone, which a 2FSK signal
                // (nothing but outer levels) would match by chance. Random 4FSK data is half inner levels.
                double innerShare = (double)inner / nsym;
                if (rate == 4800.0 && bw < 9000.0) {
                    // D-STAR (GMSK, 4800 bit/s) sends 0x55 0x2D 0x16, least significant bit first, every 420 ms in its
                    // voice stream. Only the sign of each symbol is used (GMSK smoothing makes 2-level symbols look like
                    // inner levels), so this runs on any signal; exact match only (24 bits, ~1 in 16 million), and no
                    // other system's sync word contains the pattern.
                    static const char* DSTAR = "101010101011010001101000";
                    for (size_t k = 0; k + 24 <= nsym; k++) {
                        for (int pol = 1; pol >= -1; pol -= 2) {
                            bool ok = true;
                            for (int j = 0; j < 24 && ok; j++) { ok = ((sym[k + j] * pol > 0) == (DSTAR[j] == '1')); }
                            if (!ok) { continue; }
                            double when = (t0 + k * sps) / fs;
                            auto& h = hits["D-STAR"];
                            bool seen = false;
                            for (double w : h) { seen |= std::abs(w - when) < 2.0 / rate; }
                            if (!seen) { h.push_back(when); }
                        }
                    }
                }
                if (innerShare < 0.3 || innerShare > 0.7) { continue; }
                for (const auto& sp : SYNCS) {
                    if (sp.rate != rate) { continue; }
                    static std::map<const char*, std::vector<int>> cache;
                    auto it = cache.find(sp.hex);
                    if (it == cache.end()) { it = cache.emplace(sp.hex, syncSymbols(sp.hex)).first; }
                    const std::vector<int>& t = it->second;
                    const size_t L = t.size();
                    const int allowed = L >= 20 ? 1 : 0;
                    for (size_t k = 0; k + L <= nsym; k++) {
                        for (int pol = 1; pol >= -1; pol -= 2) {   // either polarity (inverted spectrum)
                            int err = 0;
                            for (size_t j = 0; j < L && err <= allowed; j++) { err += hard[k + j] != pol * t[j]; }
                            if (err > allowed) { continue; }
                            double when = (t0 + k * sps) / fs;
                            auto& h = hits[sp.proto];
                            bool seen = false;
                            for (double w : h) { seen |= std::abs(w - when) < 2.0 / rate; }   // same sync at another phase
                            if (!seen) { h.push_back(when); }
                        }
                    }
                }
            }
        }
        auto ds = hits.find("D-STAR");
        if (ds != hits.end()) {
            f.syncHits = (int)ds->second.size();
            f.syncProtocol = "D-STAR";
        }
        for (const auto& sp : SYNCS) {
            auto it = hits.find(sp.proto);
            if (it == hits.end() || (int)it->second.size() < sp.minHits) { continue; }
            if ((int)it->second.size() > f.syncHits) {
                f.syncHits = (int)it->second.size();
                f.syncProtocol = sp.proto;
            }
        }
    }

    // Every burst that starts and ends inside the window: how many, how long, how often. TDMA handsets repeat a
    // burst every frame (TETRA: one 14.2 ms slot every 56.67 ms), so the timing names them.
    static void burstTiming(const std::vector<cf>& x, double fs, Features& f) {
        size_t n = x.size();
        size_t w = std::max<size_t>(8, (size_t)(fs * 0.001));   // ~1 ms power smoothing
        if (n < 20 * w) { return; }
        std::vector<float> ps(n);
        double run = 0.0;
        for (size_t k = 0; k < n; k++) {
            run += std::norm(x[k]);
            if (k >= w) { run -= std::norm(x[k - w]); }
            ps[k] = (float)(run / (double)std::min(k + 1, w));
        }
        float hi = percentile(ps, 0.95);
        if (!(hi > 0.0f) || percentile(ps, 0.2) > hi * 0.1f) { return; }   // no clear off level: not bursty
        float thr = hi * 0.25f;
        // Runs above the threshold; dips shorter than 1 ms inside a burst (modulation) are bridged
        std::vector<std::pair<size_t, size_t>> runs;
        size_t start = 0, lastOn = 0;
        bool in = false;
        for (size_t k = 0; k < n; k++) {
            if (ps[k] > thr) {
                if (!in) {
                    if (!runs.empty() && k - runs.back().second < w) {
                        start = runs.back().first;
                        runs.pop_back();
                    }
                    else { start = k; }
                    in = true;
                }
                lastOn = k;
            }
            else if (in) {
                runs.push_back({ start, lastOn });
                in = false;
            }
        }
        // Keep whole bursts (not cut by the window edges) at least 2 ms long. The 1 ms average starts a quarter
        // window late and ends three quarters late, so the measured length is half a window too long.
        std::vector<double> starts, lens;
        for (const auto& [a, b] : runs) {
            double len = (double)(b - a + 1) - 0.5 * w;
            if (a < 2 * w || len < 0.002 * fs) { continue; }
            starts.push_back(a / fs);
            lens.push_back(len / fs);
        }
        f.burstCount = (int)lens.size();
        if (lens.empty()) { return; }
        std::vector<double> l = lens;
        std::nth_element(l.begin(), l.begin() + l.size() / 2, l.end());
        f.burstOnSec = (float)l[l.size() / 2];
        if (starts.size() >= 2) {
            std::vector<double> d;
            for (size_t i = 1; i < starts.size(); i++) { d.push_back(starts[i] - starts[i - 1]); }
            std::nth_element(d.begin(), d.begin() + d.size() / 2, d.end());
            f.burstPeriodSec = (float)d[d.size() / 2];
        }
    }

    // What the audio of an FM channel carries, from the discriminator's spectrum: data tones, a DTMF pair or one
    // selcall-type tone. Shares are of the audio energy between 300 and 3000 Hz.
    static void audioContent(const std::vector<float>& fi, double fs, Features& f) {
        auto spec = realSpectrum(fi);
        if (spec.size() < 256) { return; }
        double binHz = fs / (2.0 * spec.size());
        if (binHz > 25.0) { return; }
        auto band = [&](double lo, double hi) {
            double e = 0.0;
            for (size_t i = (size_t)std::max(1.0, lo / binHz); i <= (size_t)(hi / binHz) && i < spec.size(); i++) { e += (double)spec[i] * spec[i]; }
            return e;
        };
        double total = band(300, 3000);
        if (total <= 0) { return; }
        f.voiceBandShare = (float)(total / std::max(1e-30, band(100, 8000)));
        // The strongest lines (a line: a peak 3 bins wide holding its energy)
        struct Line {
            double hz, share;
        };
        std::vector<Line> lines;
        std::vector<char> used(spec.size(), 0);
        for (int k = 0; k < 3; k++) {
            size_t best = 0;
            float bv = 0;
            for (size_t i = (size_t)(300 / binHz); i < spec.size() && i * binHz <= 3000; i++) {
                if (!used[i] && spec[i] > bv) {
                    bv = spec[i];
                    best = i;
                }
            }
            if (!best) { break; }
            double e = 0, wsum = 0;
            for (size_t i = best - 2; i <= best + 2 && i < spec.size(); i++) {
                double p = (double)spec[i] * spec[i];
                e += p;
                wsum += p * i;
                used[i] = 1;
            }
            lines.push_back({ wsum / std::max(1e-30, e) * binHz, e / total });
        }
        if (!lines.empty()) { f.dominantToneShare = (float)lines.front().share; }
        static const double row[4] = { 697, 770, 852, 941 }, col[4] = { 1209, 1336, 1477, 1633 };
        auto nearAny = [](double hz, const double* t, int n, double tol) {
            for (int i = 0; i < n; i++) {
                if (std::abs(hz - t[i]) < t[i] * tol) { return true; }
            }
            return false;
        };
        if (lines.size() >= 2) {
            double a = std::min(lines[0].hz, lines[1].hz), b = std::max(lines[0].hz, lines[1].hz);
            if (lines[0].share + lines[1].share > 0.6 && nearAny(a, row, 4, 0.02) && nearAny(b, col, 4, 0.02)) {
                f.audioContent = "dtmf";
                return;
            }
        }
        if (!lines.empty() && lines[0].share > 0.6) {
            // Every tone of the ZVEI, CCIR and EEA tables
            static const double sel[] = { 680, 740, 810, 825, 885, 930, 970, 991, 1055, 1060, 1124, 1160, 1197, 1270, 1275, 1358,
                                          1400, 1446, 1530, 1540, 1640, 1670, 1747, 1750, 1830, 1860, 1981, 2000, 2110, 2200, 2247,
                                          2400, 2600, 2800 };
            if (nearAny(lines[0].hz, sel, (int)(sizeof(sel) / sizeof(sel[0])), 0.008)) {
                f.audioContent = "tone";
                f.audioToneHz = (float)lines[0].hz;
                return;
            }
        }
        // 1200 Bd AFSK: nearly all the audio between 1000 and 2000 Hz, with energy at both tones
        double mid = band(1000, 2000), m = band(1100, 1300), s = band(1700, 1900);
        if (mid > 0.75 * total && m > 0.12 * total && s > 0.12 * total) { f.audioContent = "afsk1200"; }
    }

    // On a weak FM station the measured occupied region can be narrower
    // than the stereo pilot sidebands. Check the original wideband IQ.
    bool broadcastPilot(const cf* x, size_t len, double fs, double offsetHz) {
        if (fs/2 - std::abs(offsetHz) < 75000 || len < fs * 0.08) { return false; }
        double rate = 0;
        auto ch = extractChannel(x, len, fs, offsetHz, 125000, rate);
        if (ch.size() < 2) { return false; }
        std::vector<float> fm(ch.size()-1);
        for (size_t i = 1; i < ch.size(); ++i) {
            fm[i-1] = (float)(std::arg(ch[i] * std::conj(ch[i-1])) * rate / (2 * PI));
        }
        const auto spec = realSpectrum(fm);
        if (spec.empty()) { return false; }
        const double bin = rate / (2 * spec.size());
        double peak = 0;
        if (bin > 20 || lineStrengthDb(spec, bin, 19000, 10, &peak) < 17 || std::abs(peak-19000) > 10) { return false; }
        // Reject very weak spurious lines on otherwise silent carriers.
        return spec[(size_t)std::lround(peak/bin)] / spec.size() > 250;
    }

    Features extractFeatures(const std::vector<cf>& chAll, double fs, const Detection& det) {
        Features f;
        f.bandwidthHz = det.bandwidthHz;
        f.snrDb = det.snrDb;
        if (chAll.size() < 512) { return f; }

        std::vector<cf> burst;
        double snrOnDb = det.snrDb;
        bool gated = longestBurst(chAll, fs, burst, snrOnDb, f.burstSeconds, f.onThroughout);
        if (!f.onThroughout) { burstTiming(chAll, fs, f); }
        const std::vector<cf>& chIn = gated ? burst : chAll;
        size_t n = chIn.size();

        // In-channel SNR after the channel filter (noise bandwidth ~1.2x the detected width).
        // For a burst, the SNR while it is on (measured against the gaps) is what shapes its envelope.
        double snrLin = std::pow(10.0, (gated ? snrOnDb : det.snrDb) / 10.0);
        double snrCh = std::max(0.05, (snrLin - 1.0) / (gated ? 1.0 : 1.2));
        f.envelopeCvNoise = (float)std::sqrt(1.0 / (2.0 * snrCh));

        // Remove the residual frequency offset (mean instantaneous frequency)
        double meanDphi = 0.0;
        {
            cf acc(0.0f, 0.0f);
            for (size_t k = 1; k < n; k++) { acc += chIn[k] * std::conj(chIn[k - 1]); }
            meanDphi = std::arg(acc);
        }
        std::vector<cf> x(n);
        {
            double ph = 0.0;
            for (size_t k = 0; k < n; k++) {
                x[k] = chIn[k] * cf((float)std::cos(ph), (float)-std::sin(ph));
                ph += meanDphi;
                if (ph > PI) { ph -= 2 * PI; }
            }
        }

        // Envelope statistics
        std::vector<float> env(n), pow2(n);
        double sum = 0.0, sum2 = 0.0;
        for (size_t k = 0; k < n; k++) {
            env[k] = std::abs(x[k]);
            pow2[k] = env[k] * env[k];
            sum += env[k];
            sum2 += (double)env[k] * env[k];
        }
        double mean = sum / n;
        double var = std::max(0.0, sum2 / n - mean * mean);
        f.envelopeCv = (float)(std::sqrt(var) / (mean + 1e-20));

        // Carrier: strongest narrow line near the centre vs total channel power
        {
            size_t nfft = prevPow2(std::min(n / 4, nextPow2((size_t)(fs / 20.0))));
            nfft = std::max<size_t>(nfft, 256);
            auto psd = welchPsd(x.data(), n, nfft);
            double binHz = fs / nfft;
            long c = (long)nfft / 2;
            long half = std::max<long>(2, (long)(0.5 * det.bandwidthHz / binHz));
            long search = std::max<long>(2, (long)(0.15 * det.bandwidthHz / binHz));
            double total = 0.0;
            for (long i = c - half; i <= c + half; i++) {
                if (i >= 0 && i < (long)nfft) { total += psd[i]; }
            }
            long peak = c;
            for (long i = c - search; i <= c + search; i++) {
                if (i >= 0 && i < (long)nfft && psd[i] > psd[peak]) { peak = i; }
            }
            double car = 0.0;
            for (long i = peak - 2; i <= peak + 2; i++) {
                if (i >= 0 && i < (long)nfft) { car += psd[i]; }
            }
            f.carrierRatio = (float)(car / (total + 1e-30));
            double lg = 0.0, ar = 0.0;
            int m = 0;
            for (long i = c - half; i <= c + half; i++) {
                if (i >= 0 && i < (long)nfft) {
                    lg += std::log(psd[i] + 1e-30);
                    ar += psd[i];
                    m++;
                }
            }
            if (m > 0 && ar > 0) { f.spectralFlatness = (float)(std::exp(lg / m) / (ar / m)); }
        }
        {
            double p1 = 0.0, p2 = 0.0;
            for (size_t k = 0; k < n; k++) {
                p1 += pow2[k];
                p2 += (double)pow2[k] * pow2[k];
            }
            p1 /= n;
            p2 /= n;
            f.envKurtosis = (float)(p2 / (p1 * p1 + 1e-30));
        }
        // Instantaneous frequency (Hz)
        std::vector<float> fi(n - 1);
        double fiSum2 = 0.0;
        for (size_t k = 1; k < n; k++) {
            fi[k - 1] = (float)(std::arg(x[k] * std::conj(x[k - 1])) * fs / (2.0 * PI));
            fiSum2 += (double)fi[k - 1] * fi[k - 1];
        }
        f.fmDeviationHz = (float)std::sqrt(fiSum2 / fi.size());
        chirpMetric(fi, fs, det.bandwidthHz, f);
        voiceSync(fi, fs, det.bandwidthHz, f);
        if (det.bandwidthHz >= 4000.0 && det.bandwidthHz <= 30000.0 && f.syncProtocol.empty()) { audioContent(fi, fs, f); }
        {
            double m2 = fiSum2 / fi.size(), m4 = 0.0;
            for (float v : fi) { m4 += (double)v * v * v * v; }
            m4 /= fi.size();
            f.freqKurtosis = (float)(m4 / (m2 * m2 + 1e-30));
        }
        // Symbol rate: spectral lines in |x|^2 (linear modulations) and in the
        // magnitude of the discriminator's derivative (FSK transitions)
        double maxRs = std::min(1.2 * det.bandwidthHz, 0.45 * fs);
        double minRs = 250.0;
        {
            auto specEnv = realSpectrum(pow2);
            // Smooth the discriminator over ~1/bandwidth first: removes noise far above
            // the symbol rate while keeping the symbol transitions sharp
            float clip = (float)(0.5 * fs);
            size_t L = (size_t)std::max(1.0, std::round(fs / std::max(det.bandwidthHz, 1.0)));
            std::vector<float> fis(fi.size());
            double run = 0.0;
            for (size_t k = 0; k < fi.size(); k++) {
                run += std::clamp(fi[k], -clip, clip);
                if (k >= L) { run -= std::clamp(fi[k - L], -clip, clip); }
                fis[k] = (float)(run / (double)std::min(k + 1, L));
            }
            std::vector<float> dfi(fis.size() - 1);
            for (size_t k = 1; k < fis.size(); k++) { dfi[k - 1] = std::abs(fis[k] - fis[k - 1]); }
            auto specFm = realSpectrum(dfi);

            double rsEnv = 0.0, rsFm = 0.0;
            float dbEnv = specEnv.empty() ? 0.0f : strongestLine(specEnv, fs / (2.0 * specEnv.size()), minRs, maxRs, rsEnv);
            float dbFm = specFm.empty() ? 0.0f : strongestLine(specFm, fs / (2.0 * specFm.size()), minRs, maxRs, rsFm);
            if (dbEnv >= dbFm && dbEnv > LINE_THRESHOLD_DB) {
                f.symbolRate = rsEnv;
                f.symbolLineDb = dbEnv;
                f.symbolLineFromEnvelope = true;
            }
            else if (dbFm > LINE_THRESHOLD_DB) {
                f.symbolRate = rsFm;
                f.symbolLineDb = dbFm;
            }
        }

        if (f.symbolRate > 0.0) {
            double sps = fs / f.symbolRate;

            // FSK levels: smooth the discriminator over ~half a symbol, sample at the
            // timing offset with the largest spread, then look at how the levels cluster.
            {
                size_t m = (size_t)std::max(1.0, std::round(sps * 0.5));
                std::vector<float> sm(fi.size(), 0.0f);
                double run = 0.0;
                for (size_t k = 0; k < fi.size(); k++) {
                    run += fi[k];
                    if (k >= m) { run -= fi[k - m]; }
                    sm[k] = (float)(run / m);
                }
                std::vector<float> best;
                double bestVar = -1.0;
                for (int o = 0; o < 8; o++) {
                    std::vector<float> v;
                    for (double t = m + o * sps / 8.0; t + 1 < sm.size(); t += sps) { v.push_back(interpf(sm, t)); }
                    if (v.size() < 32) { continue; }
                    double s = 0.0, s2 = 0.0;
                    for (float a : v) { s += a; s2 += (double)a * a; }
                    double vv = s2 / v.size() - (s / v.size()) * (s / v.size());
                    if (vv > bestVar) { bestVar = vv; best = v; }
                }
                f.fskLevels = countFskLevels(best);
            }

            // pi/4-DQPSK vs QPSK-like: 4th power of the symbol-spaced phase difference
            {
                cf bestM(0.0f, 0.0f);
                for (int o = 0; o < 16; o++) {
                    cf acc(0.0f, 0.0f);
                    int cnt = 0;
                    for (double t = sps + o * sps / 16.0; t + 1 < x.size(); t += sps) {
                        cf z = interp(x, t) * std::conj(interp(x, t - sps));
                        float a = std::abs(z);
                        if (a < 1e-20f) { continue; }
                        z /= a;
                        cf z2 = z * z;
                        acc += z2 * z2;
                        cnt++;
                    }
                    if (cnt) { acc /= (float)cnt; }
                    if (std::abs(acc) > std::abs(bestM)) { bestM = acc; }
                }
                f.pi4Metric = std::abs(bestM) * (bestM.real() < 0 ? -1.0f : 1.0f);
            }
        }

        // ACARS: AM audio carrying 2400 bps MSK on 1200/2400 Hz tones. Squaring the
        // audio turns the MSK into discrete lines at 2400 and 4800 Hz.
        if (f.carrierRatio > 0.15f && fs >= 11000.0) {
            std::vector<float> a2(n);
            for (size_t k = 0; k < n; k++) {
                float a = (float)(env[k] - mean);
                a2[k] = a * a;
            }
            auto spec = realSpectrum(a2);
            if (!spec.empty()) {
                double binHz = fs / (2.0 * spec.size());
                float l1 = lineStrengthDb(spec, binHz, 2400.0, 40.0);
                float l2 = lineStrengthDb(spec, binHz, 4800.0, 60.0);
                f.acarsTones = (l1 > 14.0f && l2 > 10.0f);
            }
        }

        // Broadcast FM stereo pilot at 19 kHz in the discriminator output
        if (det.bandwidthHz > 80000.0 && fs > 45000.0) {
            auto spec = realSpectrum(fi);
            if (!spec.empty()) {
                f.stereoPilot = lineStrengthDb(spec, fs / (2.0 * spec.size()), 19000.0, 50.0) > 15.0f;
            }
        }

        return f;
    }
}
