#include "hell.h"
#include <algorithm>
#include <ctime>

namespace util {
    const double HellMode::IQ_RATE = 2450.0;   // 10 samples a pixel

    HellMode::HellMode() { reset(); }

    void HellMode::reset() {
        for (int k = 0; k < 2; k++) {
            lpI[k].lowpass(150.0, IQ_RATE, k ? 1.31 : 0.54);
            lpQ[k].lowpass(150.0, IQ_RATE, k ? 1.31 : 0.54);
            lpI[k].reset();
            lpQ[k].reset();
        }
        peak = 1;
        floor = 0;
        recentPos = recentN = 0;
        acc = 0;
        accN = row = 0;
        cols.clear();
        quietCols = activeCols = 0;
    }

    void HellMode::process(const cf* iq, int n) {
        for (int i = 0; i < n; i++) {
            double e = std::hypot(lpI[1].step(lpI[0].step(iq[i].real())), lpQ[1].step(lpQ[0].step(iq[i].imag())));
            acc += e;
            if (++accN < 10) { continue; }
            double v = acc / accN;
            acc = 0;
            accN = 0;
            recent[recentPos] = (float)v;
            recentPos = (recentPos + 1) % 245;
            if (recentN < 245) { recentN++; }
            double span = std::max(1e-12, peak - floor);
            col[13 - row] = (uint8_t)std::clamp((v - floor) / span * 255.0, 0.0, 255.0);   // painted bottom to top
            if (++row < 14) { continue; }
            row = 0;
            // Levels over the last second: a keyed carrier has its loud pixels far above its quiet ones, noise does not
            bool keyed = false;
            if (recentN == 245) {
                std::vector<float> r(recent, recent + 245);
                std::nth_element(r.begin(), r.begin() + 232, r.end());
                double p95 = r[232];
                std::nth_element(r.begin(), r.begin() + 37, r.end());
                double p15 = r[37];
                keyed = p95 > (activeCols > 0 ? 3.0 : 5.0) * p15;
                if (keyed) {
                    peak = p95;
                    floor = p15;
                }
            }
            int lit = 0;
            for (int k = 0; k < 14; k++) { lit += col[k] > 128; }
            if (keyed && (lit > 0 || activeCols > 0)) {
                cols.insert(cols.end(), col, col + 14);
                activeCols++;
                quietCols = lit ? 0 : quietCols + 1;
            }
            // Blank for 3 s (or no keying), or a long line: save what there is
            if (activeCols > 0 && (!keyed || quietCols > 52 || activeCols >= 1050)) { finish(); }
        }
    }

    void HellMode::finish() {
        int n = (int)(cols.size() / 14) - quietCols;
        int lastCols = activeCols;
        cols.resize((size_t)std::max(0, n) * 14);
        activeCols = quietCols = 0;
        if (n < 10) {
            cols.clear();
            return;
        }
        (void)lastCols;
        // Picture: two copies of each column stacked, each pixel 2 x 2, dark text on white
        stripCols = n;
        strip = cols;
        cols.clear();
        int W = n * 2, H = 28 * 2 + 4;
        std::vector<uint8_t> px((size_t)W * H, 255);
        for (int c = 0; c < n; c++) {
            for (int copy = 0; copy < 2; copy++) {
                for (int r = 0; r < 14; r++) {
                    uint8_t v = (uint8_t)(255 - strip[(size_t)c * 14 + r]);
                    int y = 2 + (copy * 14 + r) * 2;
                    for (int dy = 0; dy < 2; dy++) {
                        for (int dx = 0; dx < 2; dx++) { px[(size_t)(y + dy) * W + c * 2 + dx] = v; }
                    }
                }
            }
        }
        strips++;
        double secs = n / 17.5;
        std::string saved = "not saved";
        if (!outDir.empty()) {
            std::time_t t = std::time(nullptr);
            std::tm tmv;
#ifdef _WIN32
            gmtime_s(&tmv, &t);
#else
            gmtime_r(&t, &tmv);
#endif
            char name[64];
            std::strftime(name, sizeof(name), "hell_%Y%m%d_%H%M%S.png", &tmv);
            if (writePngGrey(outDir + "/" + name, px, W, H)) {
                lastFile = name;
                saved = std::string("saved as utility/") + name;
            }
            else { saved = "could not save the picture"; }
        }
        emit("Feld Hell", fmt("%.0f s of text", secs), saved);
    }

    std::string HellMode::status() {
        if (activeCols > 0) { return fmt("Receiving: %d columns", activeCols); }
        return lastFile.empty() ? "Listening for a keyed carrier" : "Last picture: utility/" + lastFile;
    }

    // ---- PNG (uncompressed deflate), as in the APT decoder ----------------------------------------------

    static uint32_t crcT[256];
    static uint32_t crc32(const uint8_t* d, size_t n, uint32_t c = 0xFFFFFFFFu) {
        if (!crcT[1]) {
            for (uint32_t k = 0; k < 256; k++) {
                uint32_t v = k;
                for (int j = 0; j < 8; j++) { v = (v & 1) ? 0xEDB88320u ^ (v >> 1) : v >> 1; }
                crcT[k] = v;
            }
        }
        for (size_t i = 0; i < n; i++) { c = crcT[(c ^ d[i]) & 0xFF] ^ (c >> 8); }
        return c;
    }

    bool writePngGrey(const std::string& path, const std::vector<uint8_t>& px, int w, int h) {
        std::vector<uint8_t> raw;
        for (int y = 0; y < h; y++) {
            raw.push_back(0);
            raw.insert(raw.end(), px.begin() + (size_t)y * w, px.begin() + (size_t)(y + 1) * w);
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
                                      (uint8_t)(h >> 24), (uint8_t)(h >> 16), (uint8_t)(h >> 8), (uint8_t)h, 8, 0, 0, 0, 0 };
        chunk("IHDR", ihdr);
        chunk("IDAT", z);
        chunk("IEND", {});
        bool ok = ferror(f) == 0;
        fclose(f);
        return ok;
    }
}
