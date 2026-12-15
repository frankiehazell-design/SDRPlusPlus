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

    bool writePngGrey(const std::string& path, const std::vector<uint8_t>& px, int w, int h) {
        initCrc();
        // Raw scanlines with filter byte 0
        std::vector<uint8_t> raw;
        raw.reserve((size_t)(w + 1) * h);
        for (int y = 0; y < h; y++) {
            raw.push_back(0);
            raw.insert(raw.end(), px.begin() + (size_t)y * w, px.begin() + (size_t)(y + 1) * w);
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
                                      (uint8_t)(h >> 24), (uint8_t)(h >> 16), (uint8_t)(h >> 8), (uint8_t)h, 8, 0, 0, 0, 0 };
        chunk("IHDR", ihdr);
        chunk("IDAT", z);
        chunk("IEND", {});
        bool ok = ferror(f) == 0;
        fclose(f);
        return ok;
    }
}
