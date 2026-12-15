#include "apt.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace apt {
    static const double PI = 3.14159265358979323846;

    const std::vector<int>& syncA() {
        // 4 low, 7 cycles of 1040 Hz (2 high, 2 low), 7 low
        static std::vector<int> p = [] {
            std::vector<int> v(4, 0);
            for (int c = 0; c < 7; c++) { v.insert(v.end(), { 1, 1, 0, 0 }); }
            v.resize(39, 0);
            return v;
        }();
        return p;
    }

    const std::vector<int>& syncB() {
        // 4 low, 7 cycles of 832 Hz (3 high, 2 low), then low
        static std::vector<int> p = [] {
            std::vector<int> v(4, 0);
            for (int c = 0; c < 7; c++) { v.insert(v.end(), { 1, 1, 1, 0, 0 }); }
            v.resize(39, 0);
            return v;
        }();
        return p;
    }

    Envelope::Envelope(double audioRate) : rate(audioRate) {
        phStep = 2 * PI * SUBCARRIER / rate;
        rsStep = PIXEL_RATE / rate;
        // Low-pass after mixing the subcarrier to 0 Hz: keeps the +-2080 Hz picture content
        int n = (int)(rate / 700.0) * 2 + 1;
        taps.resize(n);
        double fc = 2100.0 / rate, sum = 0;
        for (int i = 0; i < n; i++) {
            double m = i - (n - 1) / 2.0;
            double v = (m == 0) ? 2 * fc : std::sin(2 * PI * fc * m) / (PI * m);
            v *= 0.42 - 0.5 * std::cos(2 * PI * i / (n - 1)) + 0.08 * std::cos(4 * PI * i / (n - 1));
            taps[i] = (float)v;
            sum += v;
        }
        for (auto& t : taps) { t /= (float)sum; }
        hist.assign(n * 2, 0);
    }

    void Envelope::push(float a, std::vector<float>& pixels) {
        const int n = (int)taps.size();
        std::complex<float> m(a * (float)std::cos(ph), -a * (float)std::sin(ph));
        ph += phStep;
        if (ph > 2 * PI) { ph -= 2 * PI; }
        hist[pos] = m;
        hist[pos + n] = m;
        pos = (pos + 1) % n;
        std::complex<float> y = 0;
        const std::complex<float>* h = &hist[pos];
        for (int k = 0; k < n; k++) { y += h[k] * taps[k]; }
        float e = 2.0f * std::abs(y);
        // Resample to the pixel rate (linear interpolation; the envelope is already band-limited)
        rs += rsStep;
        if (rs >= 1.0) {
            rs -= 1.0;
            float frac = (float)(rs / rsStep);   // how far back the pixel instant lies
            pixels.push_back(e + (prev - e) * frac);
        }
        prev = e;
    }

    void LineSync::reset() {
        buf.clear();
        lock = false;
        misses = 0;
    }

    // Normalised correlation of the buffer at `at` with a sync pattern
    static float corrPattern(const std::vector<float>& buf, size_t at, const std::vector<int>& p) {
        const int L = (int)p.size();
        float pm = 0, m = 0;
        for (int k = 0; k < L; k++) {
            pm += p[k];
            m += buf[at + k];
        }
        pm /= L;
        m /= L;
        float c = 0, xx = 0, pp = 0;
        for (int k = 0; k < L; k++) {
            float x = buf[at + k] - m, q = p[k] - pm;
            c += x * q;
            xx += x * x;
            pp += q * q;
        }
        return xx > 0 ? c / std::sqrt(pp * xx) : 0.0f;
    }

    float LineSync::corrAt(size_t at) const { return corrPattern(buf, at, syncA()); }

    void LineSync::push(const std::vector<float>& px) {
        buf.insert(buf.end(), px.begin(), px.end());
        const int L = 39, W = 12;
        while (true) {
            if (!lock) {
                // Look for the strongest sync A over a whole line
                if (buf.size() < (size_t)(LINE_PX + L)) { return; }
                float best = -1;
                size_t at = 0;
                for (size_t i = 0; i < (size_t)LINE_PX; i++) {
                    float c = corrAt(i);
                    if (c > best) {
                        best = c;
                        at = i;
                    }
                }
                if (best > 0.6f) {
                    buf.erase(buf.begin(), buf.begin() + at);
                    lock = true;
                    confirmed = false;
                    misses = 0;
                }
                else { buf.erase(buf.begin(), buf.begin() + LINE_PX / 2); }
                continue;
            }
            // Locked: the buffer starts at a sync; find the next one near 2080 pixels on
            if (buf.size() < (size_t)(LINE_PX + W + L + 1)) { return; }
            float best = -1;
            int len = LINE_PX;
            for (int d = -W; d <= W; d++) {
                float c = corrAt(LINE_PX + d);
                if (c > best) {
                    best = c;
                    len = LINE_PX + d;
                }
            }
            // A new lock is believed only when sync A repeats a line later and sync B sits half a line after it
            if (!confirmed && best >= 0.45f && (best < 0.6f || corrPattern(buf, LINE_PX / 2, syncB()) < 0.5f)) { best = 0; }
            if (best < 0.45f) {
                // An unconfirmed lock was noise; a confirmed one flywheels through a few noisy lines
                if (!confirmed || ++misses > 8) {
                    lock = false;
                    buf.erase(buf.begin(), buf.begin() + LINE_PX);
                    continue;
                }
                len = LINE_PX;
            }
            else {
                misses = 0;
                confirmed = true;
            }
            // Stretch the measured line to exactly 2080 pixels
            std::vector<float> line(LINE_PX);
            for (int i = 0; i < LINE_PX; i++) {
                double x = (double)i * len / LINE_PX;
                int i0 = (int)x;
                double f = x - i0;
                line[i] = (float)(buf[i0] * (1 - f) + buf[std::min(i0 + 1, (int)buf.size() - 1)] * f);
            }
            if (onLine) { onLine(line, best); }
            buf.erase(buf.begin(), buf.begin() + len);
        }
    }

    Receiver::Receiver() : env(IQ_RATE) {}

    void Receiver::reset() {
        sync.reset();
        env = Envelope(IQ_RATE);
        lines = 0;
    }

    void Receiver::process(const std::complex<float>* in, int count) {
        px.clear();
        for (int i = 0; i < count; i++) {
            float d = std::arg(in[i] * std::conj(last));
            last = in[i];
            env.push(d, px);
        }
        sync.push(px);
    }

    bool decodeAudioWav(const std::string& path, std::function<void(const std::vector<float>&, float)> onLine, std::string& error) {
        FILE* f = fopen(path.c_str(), "rb");
        if (!f) {
            error = "cannot open file";
            return false;
        }
        char id[4];
        uint32_t sz;
        if (fread(id, 1, 4, f) != 4 || memcmp(id, "RIFF", 4) || fread(&sz, 4, 1, f) != 1 || fread(id, 1, 4, f) != 4 || memcmp(id, "WAVE", 4)) {
            fclose(f);
            error = "not a WAV file";
            return false;
        }
        uint16_t fmt = 0, ch = 0, bits = 0;
        uint32_t rate = 0;
        bool haveFmt = false;
        while (fread(id, 1, 4, f) == 4 && fread(&sz, 4, 1, f) == 1) {
            if (!memcmp(id, "fmt ", 4)) {
                std::vector<uint8_t> b(sz);
                if (fread(b.data(), 1, sz, f) != sz) { break; }
                memcpy(&fmt, &b[0], 2);
                memcpy(&ch, &b[2], 2);
                memcpy(&rate, &b[4], 4);
                memcpy(&bits, &b[14], 2);
                haveFmt = true;
            }
            else if (!memcmp(id, "data", 4)) {
                if (!haveFmt || fmt != 1 || bits != 16 || ch < 1 || ch > 2 || rate < 8000) {
                    fclose(f);
                    error = "need 16-bit PCM, mono or stereo, at least 8 kHz";
                    return false;
                }
                Envelope env((double)rate);
                LineSync sync;
                sync.onLine = onLine;
                std::vector<int16_t> s(4096 * ch);
                std::vector<float> px;
                uint32_t left = sz / (2 * ch);
                while (left > 0) {
                    uint32_t n = std::min<uint32_t>(left, 4096);
                    if (fread(s.data(), 2 * ch, n, f) != n) { break; }
                    left -= n;
                    px.clear();
                    for (uint32_t i = 0; i < n; i++) { env.push(s[i * ch] / 32768.0f, px); }
                    sync.push(px);
                }
                fclose(f);
                return true;
            }
            else { fseek(f, (sz + 1) & ~1u, SEEK_CUR); }
        }
        fclose(f);
        error = "no audio data found";
        return false;
    }

    // ---- PNG ----
    static uint32_t crcTable[256];
    static void initCrc() {
        for (uint32_t n = 0; n < 256; n++) {
            uint32_t c = n;
            for (int k = 0; k < 8; k++) { c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1; }
            crcTable[n] = c;
        }
    }
    static uint32_t crc32(const uint8_t* d, size_t n, uint32_t c = 0xFFFFFFFFu) {
        for (size_t i = 0; i < n; i++) { c = crcTable[(c ^ d[i]) & 0xFF] ^ (c >> 8); }
        return c;
    }

    static bool writePng(const std::string& path, const std::vector<uint8_t>& px, int w, int h, int ch) {
        initCrc();
        // Raw scanlines with filter byte 0
        std::vector<uint8_t> raw;
        raw.reserve((size_t)(w * ch + 1) * h);
        for (int y = 0; y < h; y++) {
            raw.push_back(0);
            raw.insert(raw.end(), px.begin() + (size_t)y * w * ch, px.begin() + (size_t)(y + 1) * w * ch);
        }
        // zlib stream of stored deflate blocks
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

    bool writePngGrey(const std::string& path, const std::vector<uint8_t>& px, int w, int h) { return writePng(path, px, w, h, 1); }
    bool writePngRgb(const std::string& path, const std::vector<uint8_t>& rgb, int w, int h) { return writePng(path, rgb, w, h, 3); }

    // ---- Telemetry and calibration ----
    static float telemetryValue(const std::vector<float>& l, int ch) {
        int x0 = (ch ? TELEMETRY_START_B : TELEMETRY_START_A) + 8;
        double s = 0;
        for (int x = 0; x < TELEMETRY_WIDTH - 16; x++) { s += l[x0 + x]; }
        return (float)(s / (TELEMETRY_WIDTH - 16));
    }

    Telemetry analyseTelemetry(const std::vector<std::vector<float>>& lines) {
        Telemetry best;
        int n = (int)lines.size();
        if (n < 128) { return best; }
        std::vector<float> tv[2];
        for (int ch = 0; ch < 2; ch++) {
            for (const auto& l : lines) { tv[ch].push_back(telemetryValue(l, ch)); }
        }
        const float tmpl[9] = { 1, 2, 3, 4, 5, 6, 7, 8, 0 };
        for (int phase = 0; phase < 128; phase++) {
            Telemetry t;
            t.phase = phase;
            // Wedge 16 comes just before wedge 1, so a frame starting 8 lines before the phase is the first complete one
            for (int start = phase; start + 128 <= n; start += 128) { t.frames++; }
            if (t.frames == 0) { continue; }
            float meanW[2][16];
            for (int ch = 0; ch < 2; ch++) {
                for (int w = 0; w < 16; w++) {
                    // Median over the middle 6 lines of the wedge in every frame (robust to noise bursts and slips)
                    std::vector<float> v;
                    double mean = 0;
                    int mn = 0;
                    for (int start = phase; start + 128 <= n; start += 128) {
                        for (int k = 0; k < 8; k++) {
                            float x = tv[ch][start + 8 * w + k];
                            mean += x;
                            mn++;
                            if (k >= 1 && k < 7) { v.push_back(x); }
                        }
                    }
                    meanW[ch][w] = (float)(mean / mn);   // all 8 lines: only the exact phase gives clean steps
                    std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
                    t.wedge[ch][w] = v[v.size() / 2];
                }
            }
            // Pearson correlation of wedges 1-9 (both channels) with the staircase
            double sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0;
            int m = 0;
            for (int ch = 0; ch < 2; ch++) {
                for (int w = 0; w < 9; w++) {
                    double x = tmpl[w], y = meanW[ch][w];   // the mean drops when the phase is a line or two out
                    sx += x; sy += y; sxx += x * x; syy += y * y; sxy += x * y;
                    m++;
                }
            }
            double cov = sxy - sx * sy / m, vx = sxx - sx * sx / m, vy = syy - sy * sy / m;
            t.score = (vx > 0 && vy > 0) ? (float)(cov / std::sqrt(vx * vy)) : 0;
            if (t.score > best.score) { best = t; }
        }
        // The staircase must rise monotonically in both channels
        best.valid = best.score > 0.95f;
        for (int ch = 0; ch < 2 && best.valid; ch++) {
            for (int w = 1; w < 8; w++) {
                if (best.wedge[ch][w] <= best.wedge[ch][w - 1]) { best.valid = false; }
            }
            if (best.wedge[ch][8] >= best.wedge[ch][0]) { best.valid = false; }
        }
        if (!best.valid) { return best; }
        // Channel ID: wedge 16 matches one of wedges 1-6
        for (int ch = 0; ch < 2; ch++) {
            float id = best.wedge[ch][15], step = (best.wedge[ch][7] - best.wedge[ch][8]) / 8.0f;
            int bestW = 0;
            float bestD = 1e9f;
            for (int w = 0; w < 6; w++) {
                float d = std::fabs(id - best.wedge[ch][w]);
                if (d < bestD) { bestD = d; bestW = w + 1; }
            }
            best.channelId[ch] = bestD < step * 0.4f ? bestW : 0;
        }
        return best;
    }

    float calibrated(const Telemetry& t, int ch, float raw) {
        if (!t.valid) { return raw; }
        // Points (raw, true): wedge 9 = 0, wedges 1-8 = k/8
        float xs[9], ys[9];
        xs[0] = t.wedge[ch][8];
        ys[0] = 0;
        for (int w = 0; w < 8; w++) {
            xs[w + 1] = t.wedge[ch][w];
            ys[w + 1] = (w + 1) / 8.0f;
        }
        int i = 0;
        if (raw <= xs[1]) { i = 0; }
        else if (raw >= xs[7]) { i = 7; }
        else {
            while (i < 7 && raw > xs[i + 1]) { i++; }
        }
        float v = ys[i] + (raw - xs[i]) * (ys[i + 1] - ys[i]) / (xs[i + 1] - xs[i]);
        return std::clamp(v, 0.0f, 1.0f);
    }

    const char* channelName(int id) {
        switch (id) {
        case 1: return "1 (visible)";
        case 2: return "2 (near infrared)";
        case 3: return "3A (infrared 1.6 um)";
        case 4: return "4 (thermal infrared)";
        case 5: return "5 (thermal infrared)";
        case 6: return "3B (infrared 3.7 um)";
        default: return "unknown";
        }
    }

    static float smooth(float e0, float e1, float x) {
        float t = std::clamp((x - e0) / (e1 - e0), 0.0f, 1.0f);
        return t * t * (3 - 2 * t);
    }

    void falseColour(float vis, float ir, uint8_t rgb[3]) {
        // Surface from the visible channel: dark = sea (blue), brighter = vegetation (green) then bare land (tan)
        float r, g, b;
        float sea = 1.0f - smooth(0.10f, 0.20f, vis);
        float land = smooth(0.35f, 0.6f, vis);
        float sr = 0.05f + 0.15f * vis, sg = 0.12f + 0.35f * vis, sb = 0.30f + 0.5f * vis;   // sea
        float gr = 0.20f + 0.5f * vis, gg = 0.35f + 0.4f * vis, gb = 0.12f + 0.2f * vis;    // vegetation
        float lr = 0.55f + 0.35f * vis, lg = 0.45f + 0.3f * vis, lb = 0.30f + 0.2f * vis;   // bare land
        r = gr + (lr - gr) * land;
        g = gg + (lg - gg) * land;
        b = gb + (lb - gb) * land;
        r += (sr - r) * sea;
        g += (sg - g) * sea;
        b += (sb - b) * sea;
        // Cloud: cold (bright in the infrared) and bright in the visible; the coldest tops get a blue tint
        float cloud = smooth(0.45f, 0.75f, ir) * smooth(0.25f, 0.55f, vis);
        float white = 0.6f + 0.4f * vis;
        float tint = smooth(0.8f, 0.95f, ir) * 0.12f;
        r += (white - tint - r) * cloud;
        g += (white - g) * cloud;
        b += (std::min(1.0f, white + tint) - b) * cloud;
        rgb[0] = (uint8_t)std::clamp(r * 255.0f, 0.0f, 255.0f);
        rgb[1] = (uint8_t)std::clamp(g * 255.0f, 0.0f, 255.0f);
        rgb[2] = (uint8_t)std::clamp(b * 255.0f, 0.0f, 255.0f);
    }
}