#include "img.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace img {
    static const double PI = 3.14159265358979323846;

    // ---- Front end ----------------------------------------------------------------------------------
    static const int FE_TAPS = 95;
    static const int FE_DECIM = 4;

    Frontend::Frontend() {
        // Blackman windowed-sinc low-pass, 1100 Hz cutoff at 48 kS/s: keeps 800..3000 Hz audio around 1900
        taps.resize(FE_TAPS);
        double fc = 1100.0 / IQ_RATE, sum = 0;
        for (int i = 0; i < FE_TAPS; i++) {
            double t = i - (FE_TAPS - 1) / 2.0;
            double s = t == 0 ? 2 * fc : sin(2 * PI * fc * t) / (PI * t);
            double w = 0.42 - 0.5 * cos(2 * PI * i / (FE_TAPS - 1)) + 0.08 * cos(4 * PI * i / (FE_TAPS - 1));
            taps[i] = (float)(s * w);
            sum += taps[i];
        }
        for (auto& t : taps) { t = (float)(t / sum); }
        hist.assign(FE_TAPS - 1, 0);
    }

    void Frontend::process(const cf* in, int n, bool fm, std::vector<cf>& out) {
        std::vector<cf> work(hist);
        work.reserve(hist.size() + n);
        double w = 2 * PI * CENTRE / IQ_RATE;
        for (int i = 0; i < n; i++) {
            cf v;
            if (fm) {
                // FM: the discriminator gives the audio; shift its 1900 Hz point to 0 Hz
                float a = std::arg(in[i] * std::conj(prevIq));
                prevIq = in[i];
                v = a * cf((float)cos(-mixPh), (float)sin(-mixPh));
                mixPh = std::remainder(mixPh + w, 2 * PI);
            }
            else { v = in[i]; }   // USB with the VFO on the 1900 Hz point: already there
            work.push_back(v);
        }
        for (size_t i = FE_TAPS - 1; i < work.size(); i++) {
            if (phaseIn++ % FE_DECIM) { continue; }
            cf acc = 0;
            const cf* p = &work[i - (FE_TAPS - 1)];
            for (int k = 0; k < FE_TAPS; k++) { acc += p[k] * taps[k]; }
            out.push_back(acc);
        }
        hist.assign(work.end() - (FE_TAPS - 1), work.end());
    }

    void FreqTracker::process(const cf* x, int n, std::vector<float>& f) {
        for (int i = 0; i < n; i++) {
            cf z = x[i] * std::conj(prev);
            prev = x[i];
            cf s = z + z1 + z2;   // 3-sample average of the phase step (about 4 kHz bandwidth)
            z2 = z1;
            z1 = z;
            f.push_back((float)(std::arg(s) * FS / (2 * PI) + CENTRE));
        }
    }

    // ---- SSTV modes ---------------------------------------------------------------------------------
    double SstvMode::lineMs() const {
        switch (family) {
        case FAM_MARTIN: return syncMs + porchMs + 3 * (scanMs + sepMs);
        case FAM_SCOTTIE: return 3 * scanMs + 3 * sepMs + syncMs;
        case FAM_ROBOT36: return syncMs + porchMs + scanMs + sepMs + 1.5 + scanMs / 2;
        case FAM_PD: return syncMs + porchMs + 4 * scanMs;
        }
        return 0;
    }

    double SstvMode::syncOffsetMs() const { return family == FAM_SCOTTIE ? 2 * (sepMs + scanMs) : 0.0; }

    const std::vector<SstvMode>& sstvModes() {
        // name, VIS, family, width, height, sync, porch, scan (per colour, PD/Robot: per component), separator
        static const std::vector<SstvMode> modes = {
            { "Martin 1", 44, FAM_MARTIN, 320, 256, 4.862, 0.572, 146.432, 0.572 },
            { "Martin 2", 40, FAM_MARTIN, 320, 256, 4.862, 0.572, 73.216, 0.572 },
            { "Scottie 1", 60, FAM_SCOTTIE, 320, 256, 9.0, 1.5, 138.240, 1.5 },
            { "Scottie 2", 56, FAM_SCOTTIE, 320, 256, 9.0, 1.5, 88.064, 1.5 },
            { "Scottie DX", 76, FAM_SCOTTIE, 320, 256, 9.0, 1.5, 345.6, 1.5 },
            { "Robot 36", 8, FAM_ROBOT36, 320, 240, 9.0, 3.0, 88.0, 4.5 },
            { "PD 50", 93, FAM_PD, 320, 256, 20.0, 2.08, 91.52, 0 },
            { "PD 90", 99, FAM_PD, 320, 256, 20.0, 2.08, 170.24, 0 },
            { "PD 120", 95, FAM_PD, 640, 496, 20.0, 2.08, 121.6, 0 },
            { "PD 160", 98, FAM_PD, 512, 400, 20.0, 2.08, 195.584, 0 },
            { "PD 180", 96, FAM_PD, 640, 496, 20.0, 2.08, 183.04, 0 },
            { "PD 240", 97, FAM_PD, 640, 496, 20.0, 2.08, 244.48, 0 },
        };
        return modes;
    }

    const SstvMode* sstvModeByVis(int vis) {
        for (const auto& m : sstvModes()) {
            if (m.vis == vis) { return &m; }
        }
        return nullptr;
    }

    static double ms2s(double ms) { return ms * FS / 1000.0; }

    static uint8_t toPixel(double f) { return (uint8_t)std::clamp((f - 1500.0) / 800.0 * 255.0, 0.0, 255.0); }

    void ycrcbToRgb(int y, int cr, int cb, uint8_t* rgb) {
        double r = y + 1.402 * (cr - 128), g = y - 0.344136 * (cb - 128) - 0.714136 * (cr - 128), b = y + 1.772 * (cb - 128);
        rgb[0] = (uint8_t)std::clamp(r, 0.0, 255.0);
        rgb[1] = (uint8_t)std::clamp(g, 0.0, 255.0);
        rgb[2] = (uint8_t)std::clamp(b, 0.0, 255.0);
    }

    // ---- SSTV decoder -------------------------------------------------------------------------------
    void Sstv::reset() {
        cumF.assign(1, 0.0);
        cumLow.assign(1, 0);
        base = total = 0;
        rx = false;
        md = nullptr;
        lineK = lineDone = misses = 0;
        syncs.clear();
        sinceVisCheck = 0;
        visChecked = 0;
        ppm = 0;
    }

    double Sstv::meanF(long long a, long long b) const {
        a = std::max(a, base);
        b = std::min(b, total);
        if (b <= a) { return 0; }
        return (cumF[b - base] - cumF[a - base]) / (double)(b - a);
    }

    double Sstv::belowSync(long long a, long long b) const {
        a = std::max(a, base);
        b = std::min(b, total);
        if (b <= a) { return 0; }
        return (cumLow[b - base] - cumLow[a - base]) / (double)(b - a);
    }

    void Sstv::process(const float* f, int n) {
        if (cumF.empty()) { reset(); }
        for (int i = 0; i < n; i++) {
            cumF.push_back(cumF.back() + f[i]);
            cumLow.push_back(cumLow.back() + (f[i] < 1350.0f ? 1 : 0));
        }
        total += n;
        if (!rx) {
            tryVis();
            // Idle: keep the last 2 s
            if (!rx && total - base > (long long)(4 * FS)) {
                long long keep = (long long)(2 * FS), drop = (total - keep) - base;
                double f0 = cumF[drop];
                int l0 = cumLow[drop];
                cumF.erase(cumF.begin(), cumF.begin() + drop);
                cumLow.erase(cumLow.begin(), cumLow.begin() + drop);
                for (auto& v : cumF) { v -= f0; }
                for (auto& v : cumLow) { v -= l0; }
                base += drop;
            }
        }
        if (rx) { decodeLines(); }
    }

    // VIS header: 1900 Hz leader, 1200 Hz start bit, 8 bits of 30 ms (1100 Hz = 1, 1300 Hz = 0, 7 bits of mode
    // number LSB first then even parity), 1200 Hz stop bit. Checked at every millisecond, 20 ms behind live.
    void Sstv::tryVis() {
        const long long bit = (long long)ms2s(30), lag = (long long)ms2s(20), step = (long long)ms2s(1);
        long long e0 = std::max(base + (long long)ms2s(600), visChecked);
        for (long long e = e0; e <= total - lag; e += step) {
            visChecked = e + step;
            long long s0 = e - 10 * bit;
            double lead = meanF(s0 - (long long)ms2s(250), s0 - (long long)ms2s(5));
            if (std::abs(lead - 1900) > 60) { continue; }
            if (std::abs(meanF(s0, s0 + bit) - 1200) > 70 || std::abs(meanF(e - bit, e) - 1200) > 70) { continue; }
            int code = 0, ones = 0;
            bool ok = true;
            for (int i = 0; i < 8 && ok; i++) {
                double m = meanF(s0 + bit * (1 + i), s0 + bit * (2 + i));
                if (std::abs(m - 1200) < 35 || std::abs(m - 1200) > 170) { ok = false; }
                if (m < 1200) {
                    code |= 1 << i;
                    ones++;
                }
            }
            if (!ok || (ones & 1)) { continue; }
            // Refine the alignment: best fit to the ideal tones over the next 20 ms of positions
            long long best = e;
            double bestErr = 1e30;
            for (long long c = e; c <= std::min(e + lag, total); c++) {
                long long s = c - 10 * bit;
                double err = pow(meanF(s, s + bit) - 1200, 2) + pow(meanF(c - bit, c) - 1200, 2);
                for (int i = 0; i < 8; i++) { err += pow(meanF(s + bit * (1 + i), s + bit * (2 + i)) - ((code >> i) & 1 ? 1100 : 1300), 2); }
                if (err < bestErr) {
                    bestErr = err;
                    best = c;
                }
            }
            const SstvMode* m = sstvModeByVis(code & 0x7F);
            if (m) {
                startImage(m, best);
                return;
            }
        }
    }

    void Sstv::forceStart(int modeIndex) {
        const auto& ms = sstvModes();
        if (modeIndex < 0 || modeIndex >= (int)ms.size()) { return; }
        if (cumF.empty()) { reset(); }
        startImage(&ms[modeIndex], total);
        syncs.clear();
        t0 = -1;   // unknown: search the first line's sync over a whole line
    }

    void Sstv::startImage(const SstvMode* m, long long start) {
        md = m;
        width = m->width;
        height = m->height;
        image.assign((size_t)width * height * 3, 0);
        chromaR.clear();
        long long lineStart0 = start + (m->family == FAM_SCOTTIE ? (long long)ms2s(m->syncMs) : 0);   // Scottie: extra first sync
        t0 = lineStart0 + (long long)ms2s(m->syncOffsetMs());
        lineK = lineDone = misses = 0;
        syncs.clear();
        ppm = 0;
        rx = true;
        if (onStart) { onStart(*m); }
    }

    bool Sstv::findSync(long long expect, long long win, long long& at) {
        // Score the falling edge: 1200 Hz for the sync's length, then picture or porch (never below 1500 Hz).
        // The leading edge is useless on the first line, where the VIS stop bit runs straight into the sync.
        long long len = (long long)ms2s(md->syncMs), q = (long long)ms2s(2.0);
        double best = -1;
        long long bestAt = expect;
        std::vector<std::pair<long long, double>> sc;
        for (long long s = expect - win; s <= expect + win; s++) {
            double v = belowSync(s, s + len) - belowSync(s + len, s + len + q);
            sc.push_back({ s, v });
            if (v > best) {
                best = v;
                bestAt = s;
            }
        }
        if (best < 0.6) { return false; }
        // Middle of the positions that score almost as well (noise makes single samples unreliable)
        long long lo = bestAt, hi = bestAt;
        for (auto& [s, v] : sc) {
            if (v >= best - 0.02 && std::abs(s - bestAt) < len / 2) {
                lo = std::min(lo, s);
                hi = std::max(hi, s);
            }
        }
        at = (lo + hi) / 2;
        return true;
    }

    void Sstv::decodeLines() {
        const double T = ms2s(md->lineMs());
        const int count = md->family == FAM_PD ? md->height / 2 : md->height;
        const long long len = (long long)ms2s(md->syncMs);
        while (rx && lineK < count) {
            int k = lineK;
            double expect;
            if (syncs.size() >= 2) { expect = fitA + fitB * k; }
            else if (syncs.size() == 1) { expect = syncs[0].second + (k - syncs[0].first) * T; }
            else if (t0 >= 0) { expect = t0 + k * T; }
            else { expect = -1; }
            long long win = (long long)ms2s(syncs.empty() ? 30.0 : (misses > 3 ? 20.0 : 8.0));
            if (expect < 0) {
                // Forced start: once a line and a bit has arrived, find the first sync anywhere in it
                if (total - base < (long long)(T * 1.3)) { return; }
                long long at;
                long long mid = base + (long long)(T / 2);
                t0 = findSync(mid, (long long)(T / 2), at) ? at : mid;
                expect = (double)t0;
            }
            double lineStartEst = expect - ms2s(md->syncOffsetMs());
            if ((double)total < std::max(expect + win + len, lineStartEst + T + win) + 2) { return; }

            long long at;
            bool found = findSync((long long)std::lround(expect), win, at);
            if (found) {
                bool fits = syncs.size() < 3 || std::abs(at - (fitA + fitB * k)) < ms2s(2.0);
                if (fits) {
                    syncs.push_back({ k, (double)at });
                    misses = 0;
                    // Least-squares line through the sync positions (rejecting outliers): straightens slant
                    if (syncs.size() >= 2) {
                        for (int pass = 0; pass < 2; pass++) {
                            double n = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
                            for (auto& [kk, p] : syncs) {
                                if (pass && std::abs(p - (fitA + fitB * kk)) > ms2s(1.5)) { continue; }
                                n++;
                                sx += kk;
                                sy += p;
                                sxx += (double)kk * kk;
                                sxy += kk * p;
                            }
                            double den = n * sxx - sx * sx;
                            if (n >= 2 && den != 0) {
                                fitB = (n * sxy - sx * sy) / den;
                                fitA = (sy - fitB * sx) / n;
                            }
                        }
                        ppm = (fitB / T - 1.0) * 1e6;
                    }
                }
                else { misses++; }
            }
            else { misses++; }
            if (misses >= 20) {
                finish(false);
                return;
            }
            double syncAt = syncs.size() >= 6 ? fitA + fitB * k : (found ? (double)at : expect);
            decodeLine(k, (long long)std::lround(syncAt - ms2s(md->syncOffsetMs())));
            lineK++;
            lineDone = lineK;
            if (onLine) { onLine(); }

            // Forget samples more than a line behind
            long long keepFrom = (long long)(syncAt - ms2s(md->syncOffsetMs()) - T);
            if (keepFrom - base > (long long)(2 * FS)) {
                long long drop = keepFrom - base;
                double f0 = cumF[drop];
                int l0 = cumLow[drop];
                cumF.erase(cumF.begin(), cumF.begin() + drop);
                cumLow.erase(cumLow.begin(), cumLow.begin() + drop);
                for (auto& v : cumF) { v -= f0; }
                for (auto& v : cumLow) { v -= l0; }
                base += drop;
            }
        }
        if (rx && lineK >= count) { finish(true); }
    }

    void Sstv::pixelRow(long long start, double durMs, int w, std::vector<uint8_t>& out) const {
        out.resize(w);
        double d = ms2s(durMs) / w;
        for (int i = 0; i < w; i++) {
            long long a = start + (long long)std::floor(i * d), b = start + (long long)std::floor((i + 1) * d);
            if (b <= a) { b = a + 1; }
            out[i] = toPixel(meanF(a, b));
        }
    }

    void Sstv::decodeLine(int k, long long ls) {
        const SstvMode& m = *md;
        int W = m.width;
        auto put = [&](int y, const std::vector<uint8_t>& r, const std::vector<uint8_t>& g, const std::vector<uint8_t>& b) {
            if (y < 0 || y >= height) { return; }
            uint8_t* p = &image[(size_t)y * W * 3];
            for (int x = 0; x < W; x++) {
                p[x * 3] = r[x];
                p[x * 3 + 1] = g[x];
                p[x * 3 + 2] = b[x];
            }
        };
        std::vector<uint8_t> r, g, b;
        auto at = [&](double ms) { return ls + (long long)std::lround(ms2s(ms)); };
        switch (m.family) {
        case FAM_MARTIN: {
            double g0 = m.syncMs + m.porchMs, step = m.scanMs + m.sepMs;
            pixelRow(at(g0), m.scanMs, W, g);
            pixelRow(at(g0 + step), m.scanMs, W, b);
            pixelRow(at(g0 + 2 * step), m.scanMs, W, r);
            put(k, r, g, b);
            break;
        }
        case FAM_SCOTTIE: {
            pixelRow(at(m.sepMs), m.scanMs, W, g);
            pixelRow(at(2 * m.sepMs + m.scanMs), m.scanMs, W, b);
            pixelRow(at(2 * (m.sepMs + m.scanMs) + m.syncMs + m.porchMs), m.scanMs, W, r);
            put(k, r, g, b);
            break;
        }
        case FAM_ROBOT36: {
            std::vector<uint8_t> y, c;
            double y0 = m.syncMs + m.porchMs;
            pixelRow(at(y0), m.scanMs, W, y);
            double sep = meanF(at(y0 + m.scanMs), at(y0 + m.scanMs + m.sepMs));
            pixelRow(at(y0 + m.scanMs + m.sepMs + 1.5), m.scanMs / 2, W / 2, c);
            bool isCr = sep < 1900;   // 1500 Hz separator: R-Y line; 2300 Hz: B-Y line
            std::vector<uint8_t> row(W * 3);
            auto render = [&](int line, const std::vector<uint8_t>& yy, const std::vector<uint8_t>& cr, const std::vector<uint8_t>& cb) {
                if (line < 0 || line >= height) { return; }
                uint8_t* p = &image[(size_t)line * W * 3];
                for (int x = 0; x < W; x++) {
                    int crv = cr.empty() ? 128 : cr[std::min(x / 2, (int)cr.size() - 1)];
                    int cbv = cb.empty() ? 128 : cb[std::min(x / 2, (int)cb.size() - 1)];
                    ycrcbToRgb(yy[x], crv, cbv, p + x * 3);
                }
            };
            if (isCr) {
                chromaR = c;
                prevY = y;
                render(k, y, c, {});
            }
            else {
                render(k - 1, prevY.empty() ? y : prevY, chromaR, c);
                render(k, y, chromaR, c);
            }
            break;
        }
        case FAM_PD: {
            std::vector<uint8_t> y0, cr, cb, y1;
            double s = m.syncMs + m.porchMs;
            pixelRow(at(s), m.scanMs, W, y0);
            pixelRow(at(s + m.scanMs), m.scanMs, W, cr);
            pixelRow(at(s + 2 * m.scanMs), m.scanMs, W, cb);
            pixelRow(at(s + 3 * m.scanMs), m.scanMs, W, y1);
            for (int half = 0; half < 2; half++) {
                int line = 2 * k + half;
                if (line >= height) { break; }
                uint8_t* p = &image[(size_t)line * W * 3];
                for (int x = 0; x < W; x++) { ycrcbToRgb(half ? y1[x] : y0[x], cr[x], cb[x], p + x * 3); }
            }
            break;
        }
        }
    }

    void Sstv::finish(bool complete) {
        rx = false;
        if (onEnd) { onEnd(complete); }
    }

    // ---- WEFAX --------------------------------------------------------------------------------------
    static const int WF_BLOCK = 3000;   // 0.25 s

    void Wefax::reset() {
        buf.clear();
        blk.clear();
        st = IDLE;
        startBlocks = stopBlocks = quietBlocks = 0;
        linePos = 0;
        offset = 0;
        phasing.clear();
        image.clear();
    }

    void Wefax::process(const float* f, int n) {
        for (int i = 0; i < n; i++) {
            blk.push_back(f[i]);
            if (st == PHASING || st == IMAGE) { buf.push_back(f[i]); }
            if ((int)blk.size() >= WF_BLOCK) {
                block();
                blk.clear();
            }
        }
        if (st == PHASING || st == IMAGE) { takeLines(); }
    }

    // Start (300 Hz black/white alternation) and stop (450 Hz) tones
    void Wefax::block() {
        double sxx = 0, sabs = 0;
        std::vector<double> x(blk.size());
        for (size_t i = 0; i < blk.size(); i++) {
            x[i] = std::clamp((blk[i] - 1900.0) / 400.0, -2.0, 2.0);
            sxx += x[i] * x[i];
            sabs += std::abs(x[i]);
        }
        auto tone = [&](double hz) {
            double w = 2 * PI * hz / FS, c = 0, s = 0;
            for (size_t i = 0; i < x.size(); i++) {
                c += x[i] * cos(w * i);
                s += x[i] * sin(w * i);
            }
            return 2 * (c * c + s * s) / (x.size() * std::max(sxx, 1e-9));
        };
        bool strong = sabs / x.size() > 0.5;
        bool start = strong && tone(300) > 0.4, stopT = strong && tone(450) > 0.4;

        switch (st) {
        case IDLE:
            startBlocks = start ? startBlocks + 1 : 0;
            if (startBlocks >= 6) { st = START_TONE; }
            break;
        case START_TONE:
            if (!start) {
                st = PHASING;
                buf.assign(blk.begin(), blk.end());
                linePos = 0;
                phasing.clear();
                image.clear();
                if (onStart) { onStart(); }
            }
            break;
        case PHASING:
        case IMAGE:
            stopBlocks = stopT ? stopBlocks + 1 : 0;
            if (stopBlocks >= 6) {
                // Drop the lines that were really the stop tone
                int drop = std::min(lines(), (int)(stopBlocks * 0.25 * lpm / 60.0));
                image.resize((size_t)(lines() - drop) * WIDTH);
                st = IDLE;
                startBlocks = stopBlocks = 0;
                if (onEnd) { onEnd(true); }
            }
            break;
        }
    }

    void Wefax::takeLines() {
        double L = FS * 60.0 / lpm * (1.0 + ppm * 1e-6);
        while (linePos + L <= (double)buf.size() && (st == PHASING || st == IMAGE)) {
            std::vector<uint8_t> row(WIDTH);
            for (int i = 0; i < WIDTH; i++) {
                size_t a = (size_t)(linePos + i * L / WIDTH), b = (size_t)(linePos + (i + 1) * L / WIDTH);
                if (b <= a) { b = a + 1; }
                double s = 0;
                for (size_t j = a; j < b; j++) { s += buf[j]; }
                row[i] = toPixel(s / (b - a));
            }
            linePos += L;
            if (st == PHASING) {
                phasing.push_back(row);
                if (phasing.size() >= 16) {
                    // The phasing pulse marks the line start: the short stretch that differs from the rest
                    std::vector<double> prof(WIDTH, 0), sm(WIDTH);
                    for (auto& r : phasing) {
                        for (int i = 0; i < WIDTH; i++) { prof[i] += r[i]; }
                    }
                    int h = WIDTH / 100;
                    for (int i = 0; i < WIDTH; i++) {
                        double s = 0;
                        for (int j = -h; j <= h; j++) { s += prof[(i + j + WIDTH) % WIDTH]; }
                        sm[i] = s;
                    }
                    std::vector<double> srt(sm);
                    std::nth_element(srt.begin(), srt.begin() + WIDTH / 2, srt.end());
                    double med = srt[WIDTH / 2];
                    int pk = 0;
                    for (int i = 0; i < WIDTH; i++) {
                        if (std::abs(sm[i] - med) > std::abs(sm[pk] - med)) { pk = i; }
                    }
                    double thr = med + 0.5 * (sm[pk] - med);
                    auto in = [&](int i) { return (sm[pk] > med) ? sm[(i + WIDTH) % WIDTH] > thr : sm[(i + WIDTH) % WIDTH] < thr; };
                    int left = pk;
                    for (int s = 0; s < WIDTH && in(left - 1); s++) { left--; }
                    offset = ((left % WIDTH) + WIDTH) % WIDTH;
                    linePos += offset * L / WIDTH;   // from now on lines start at the pulse
                    phasing.clear();
                    phasingDone = true;
                    st = IMAGE;
                }
            }
            else {
                // Phasing lasts 30 s; skip what is left of it: one level, apart from the pulse at the start
                if (image.empty() && phasingDone) {
                    std::vector<int> sm(WIDTH);   // smoothed over 15 px, so noise doesn't hide a phasing line
                    for (int i = 0; i < WIDTH; i++) {
                        int s = 0, n = 0;
                        for (int j = std::max(0, i - 7); j <= std::min(WIDTH - 1, i + 7); j++, n++) { s += row[j]; }
                        sm[i] = s / n;
                    }
                    std::vector<int> srt(sm);
                    std::nth_element(srt.begin(), srt.begin() + WIDTH / 2, srt.end());
                    int med = srt[WIDTH / 2], odd = 0;
                    for (int i = WIDTH * 8 / 100; i < WIDTH; i++) { odd += std::abs(sm[i] - med) > 50; }
                    if (odd < WIDTH / 200) { continue; }
                }
                image.insert(image.end(), row.begin(), row.end());
                if (onLine) { onLine(); }
                if (lines() >= 2400) {   // 20 minutes at 120 LPM: no chart is longer
                    st = IDLE;
                    if (onEnd) { onEnd(false); }
                }
            }
        }
        // Keep the unread tail
        if (linePos > 2 * L) {
            size_t drop = (size_t)(linePos - L);
            buf.erase(buf.begin(), buf.begin() + drop);
            linePos -= drop;
        }
    }

    void Wefax::forceStart() {
        buf.clear();
        linePos = 0;
        offset = 0;
        phasing.clear();
        phasingDone = false;
        image.clear();
        st = IMAGE;
        stopBlocks = 0;
        if (onStart) { onStart(); }
    }

    void Wefax::stop() {
        if (st == IDLE) { return; }
        st = IDLE;
        startBlocks = stopBlocks = 0;
        if (onEnd) { onEnd(false); }
    }

    // ---- PNG ----------------------------------------------------------------------------------------
    static uint32_t crcTable[256];
    static bool crcInit = false;
    static uint32_t crc32(const uint8_t* d, size_t n, uint32_t c = 0xFFFFFFFFu) {
        if (!crcInit) {
            for (uint32_t i = 0; i < 256; i++) {
                uint32_t v = i;
                for (int k = 0; k < 8; k++) { v = (v & 1) ? 0xEDB88320u ^ (v >> 1) : v >> 1; }
                crcTable[i] = v;
            }
            crcInit = true;
        }
        for (size_t i = 0; i < n; i++) { c = crcTable[(c ^ d[i]) & 0xFF] ^ (c >> 8); }
        return c;
    }

    bool writePng(const std::string& path, const std::vector<uint8_t>& px, int w, int h, int ch) {
        if (w <= 0 || h <= 0 || px.size() < (size_t)w * h * ch) { return false; }
        std::vector<uint8_t> raw;
        raw.reserve((size_t)(w * ch + 1) * h);
        for (int y = 0; y < h; y++) {
            raw.push_back(0);
            raw.insert(raw.end(), px.begin() + (size_t)y * w * ch, px.begin() + (size_t)(y + 1) * w * ch);
        }
        std::vector<uint8_t> z = { 0x78, 0x01 };
        size_t off = 0;
        do {
            size_t n = std::min<size_t>(65535, raw.size() - off);
            z.push_back(off + n == raw.size() ? 1 : 0);
            z.push_back((uint8_t)(n & 0xFF));
            z.push_back((uint8_t)(n >> 8));
            z.push_back((uint8_t)(~n & 0xFF));
            z.push_back((uint8_t)((~n >> 8) & 0xFF));
            z.insert(z.end(), raw.begin() + off, raw.begin() + off + n);
            off += n;
        } while (off < raw.size());
        uint32_t a = 1, b = 0;
        for (uint8_t v : raw) {
            a = (a + v) % 65521;
            b = (b + a) % 65521;
        }
        uint32_t adler = (b << 16) | a;
        for (int s = 24; s >= 0; s -= 8) { z.push_back((uint8_t)(adler >> s)); }
        FILE* f = fopen(path.c_str(), "wb");
        if (!f) { return false; }
        auto be32 = [&](uint32_t v) {
            uint8_t b4[4] = { (uint8_t)(v >> 24), (uint8_t)(v >> 16), (uint8_t)(v >> 8), (uint8_t)v };
            fwrite(b4, 1, 4, f);
        };
        auto chunk = [&](const char* type, const std::vector<uint8_t>& d) {
            be32((uint32_t)d.size());
            fwrite(type, 1, 4, f);
            if (!d.empty()) { fwrite(d.data(), 1, d.size(), f); }
            uint32_t c = crc32((const uint8_t*)type, 4);
            c = crc32(d.data(), d.size(), c);
            be32(c ^ 0xFFFFFFFFu);
        };
        const uint8_t sig[8] = { 0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n' };
        fwrite(sig, 1, 8, f);
        std::vector<uint8_t> ihdr = { (uint8_t)(w >> 24), (uint8_t)(w >> 16), (uint8_t)(w >> 8), (uint8_t)w,
                                      (uint8_t)(h >> 24), (uint8_t)(h >> 16), (uint8_t)(h >> 8), (uint8_t)h, 8, (uint8_t)(ch == 3 ? 2 : 0), 0, 0, 0 };
        chunk("IHDR", ihdr);
        chunk("IDAT", z);
        chunk("IEND", {});
        bool ok = ferror(f) == 0;
        fclose(f);
        return ok;
    }

    // ---- Generators ---------------------------------------------------------------------------------
    namespace {
        struct Gen {
            std::vector<float> f;
            double t = 0;
            void seg(double hz, double ms) {
                double end = t + ms2s(ms);
                long long a = std::llround(t), b = std::llround(end);
                for (long long i = a; i < b; i++) { f.push_back((float)hz); }
                t = end;
            }
            void row(const std::vector<uint8_t>& v, double ms) {
                for (size_t i = 0; i < v.size(); i++) { seg(1500.0 + v[i] / 255.0 * 800.0, ms / v.size()); }
            }
        };
    }

    std::vector<float> makeSstv(const SstvMode& m, const std::vector<uint8_t>& rgb, bool vis) {
        Gen g;
        g.seg(0, 300);   // silence
        if (vis) {
            g.seg(1900, 300);
            g.seg(1200, 10);
            g.seg(1900, 300);
            g.seg(1200, 30);
            int code = m.vis, ones = 0;
            for (int i = 0; i < 7; i++) {
                int b = (code >> i) & 1;
                ones += b;
                g.seg(b ? 1100 : 1300, 30);
            }
            g.seg(ones & 1 ? 1100 : 1300, 30);
            g.seg(1200, 30);
        }
        int W = m.width, H = m.height;
        auto chan = [&](int y, int c) {
            std::vector<uint8_t> v(W);
            for (int x = 0; x < W; x++) { v[x] = rgb[((size_t)y * W + x) * 3 + c]; }
            return v;
        };
        auto ycc = [&](int y, int which) {   // 0 Y, 1 Cr, 2 Cb
            std::vector<uint8_t> v(W);
            for (int x = 0; x < W; x++) {
                const uint8_t* p = &rgb[((size_t)y * W + x) * 3];
                double Y = 0.299 * p[0] + 0.587 * p[1] + 0.114 * p[2];
                double val = which == 0 ? Y : (which == 1 ? 128 + 0.713 * (p[0] - Y) : 128 + 0.564 * (p[2] - Y));
                v[x] = (uint8_t)std::clamp(val, 0.0, 255.0);
            }
            return v;
        };
        if (m.family == FAM_SCOTTIE) { g.seg(1200, m.syncMs); }
        int count = m.family == FAM_PD ? H / 2 : H;
        for (int k = 0; k < count; k++) {
            switch (m.family) {
            case FAM_MARTIN:
                g.seg(1200, m.syncMs);
                g.seg(1500, m.porchMs);
                g.row(chan(k, 1), m.scanMs);
                g.seg(1500, m.sepMs);
                g.row(chan(k, 2), m.scanMs);
                g.seg(1500, m.sepMs);
                g.row(chan(k, 0), m.scanMs);
                g.seg(1500, m.sepMs);
                break;
            case FAM_SCOTTIE:
                g.seg(1500, m.sepMs);
                g.row(chan(k, 1), m.scanMs);
                g.seg(1500, m.sepMs);
                g.row(chan(k, 2), m.scanMs);
                g.seg(1200, m.syncMs);
                g.seg(1500, m.porchMs);
                g.row(chan(k, 0), m.scanMs);
                break;
            case FAM_ROBOT36: {
                bool even = (k % 2) == 0;
                g.seg(1200, m.syncMs);
                g.seg(1500, m.porchMs);
                g.row(ycc(k, 0), m.scanMs);
                g.seg(even ? 1500 : 2300, m.sepMs);
                g.seg(1900, 1.5);
                // Chroma from both lines of the pair, at half the horizontal resolution
                int other = even ? std::min(k + 1, H - 1) : k - 1;
                auto c1 = ycc(k, even ? 1 : 2), c2 = ycc(other, even ? 1 : 2);
                std::vector<uint8_t> c(W / 2);
                for (int x = 0; x < W / 2; x++) { c[x] = (uint8_t)((c1[2 * x] + c1[2 * x + 1] + c2[2 * x] + c2[2 * x + 1]) / 4); }
                g.row(c, m.scanMs / 2);
                break;
            }
            case FAM_PD: {
                auto y0 = ycc(2 * k, 0), y1 = ycc(2 * k + 1, 0);
                auto r0 = ycc(2 * k, 1), r1 = ycc(2 * k + 1, 1), b0 = ycc(2 * k, 2), b1 = ycc(2 * k + 1, 2);
                std::vector<uint8_t> cr(W), cb(W);
                for (int x = 0; x < W; x++) {
                    cr[x] = (uint8_t)((r0[x] + r1[x]) / 2);
                    cb[x] = (uint8_t)((b0[x] + b1[x]) / 2);
                }
                g.seg(1200, m.syncMs);
                g.seg(1500, m.porchMs);
                g.row(y0, m.scanMs);
                g.row(cr, m.scanMs);
                g.row(cb, m.scanMs);
                g.row(y1, m.scanMs);
                break;
            }
            }
        }
        g.seg(0, 500);
        return g.f;
    }

    std::vector<float> makeWefax(const std::vector<uint8_t>& grey, int lines, double lpm, double phasingS) {
        Gen g;
        g.seg(0, 500);
        double lineMs = 60000.0 / lpm;
        for (int i = 0; i < (int)(5000 / (1000.0 / 600)); i++) { g.seg(i & 1 ? 2300 : 1500, 1000.0 / 600); }   // 300 Hz
        int ph = (int)(phasingS * 1000 / lineMs);
        for (int k = 0; k < ph; k++) {
            g.seg(2300, lineMs * 0.05);   // white pulse at the line start
            g.seg(1500, lineMs * 0.95);
        }
        int W = (int)(grey.size() / std::max(lines, 1));
        for (int k = 0; k < lines; k++) {
            std::vector<uint8_t> row(grey.begin() + (size_t)k * W, grey.begin() + (size_t)(k + 1) * W);
            g.row(row, lineMs);
        }
        for (int i = 0; i < (int)(5000 / (1000.0 / 900)); i++) { g.seg(i & 1 ? 2300 : 1500, 1000.0 / 900); }   // 450 Hz
        g.seg(1500, 2000);
        g.seg(0, 500);
        return g.f;
    }

    std::vector<cf> toBaseband(const std::vector<float>& freqHz) {
        std::vector<cf> out(freqHz.size());
        double ph = 0;
        for (size_t i = 0; i < freqHz.size(); i++) {
            if (freqHz[i] <= 0) {
                out[i] = 0;
                continue;
            }
            ph = std::remainder(ph + 2 * PI * (freqHz[i] - CENTRE) / FS, 2 * PI);
            out[i] = cf((float)cos(ph), (float)sin(ph));
        }
        return out;
    }

    std::vector<cf> toIq(const std::vector<float>& freqHz, bool fm, double clockPpm) {
        size_t n = (size_t)(freqHz.size() * 4 / (1.0 + clockPpm * 1e-6));
        std::vector<cf> out(n);
        double ph = 0, aph = 0;
        for (size_t i = 0; i < n; i++) {
            size_t src = std::min(freqHz.size() - 1, (size_t)(i * (1.0 + clockPpm * 1e-6) / 4));
            double f = freqHz[src];
            if (fm) {
                double a = 0;
                if (f > 0) {
                    aph = std::remainder(aph + 2 * PI * f / IQ_RATE, 2 * PI);
                    a = cos(aph);
                }
                ph = std::remainder(ph + 2 * PI * 3000.0 * a / IQ_RATE, 2 * PI);   // 3 kHz deviation
                out[i] = cf((float)cos(ph), (float)sin(ph));
            }
            else {
                if (f <= 0) {
                    out[i] = 0;
                    continue;
                }
                ph = std::remainder(ph + 2 * PI * (f - CENTRE) / IQ_RATE, 2 * PI);
                out[i] = cf((float)cos(ph), (float)sin(ph));
            }
        }
        return out;
    }
}
