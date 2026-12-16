// Tests for the Meteor-M LRPT decoder: each layer, then a whole synthetic pass from soft symbols to images.
// Build (MSVC): cl /std:c++17 /O2 /EHsc /Isrc test\lrpt_test.cpp src\lrpt\lrpt.cpp
// Run with a .s file (Meteor demodulator recording) to decode it: lrpt_test file.s [out_prefix]
#include "lrpt/lrpt.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <string>
#include <vector>

using namespace lrpt;

static int failures = 0;
static std::mt19937 rng(7);

static void check(bool ok, const std::string& what) {
    printf("  %s %s\n", ok ? "ok  " : "FAIL", what.c_str());
    if (!ok) { failures++; }
}

// The demodulator's 8 phase/mirror cases, as the decoder applies them
static void transform(int t, int i, int q, int& oi, int& oq) {
    if (t & 4) { std::swap(i, q); }
    switch (t & 3) {
    case 0: oi = i; oq = q; break;
    case 1: oi = q; oq = -i; break;
    case 2: oi = -i; oq = -q; break;
    default: oi = -q; oq = i; break;
    }
}

static double psnr(const uint8_t* a, const uint8_t* b, size_t n) {
    double e = 0;
    for (size_t i = 0; i < n; i++) { e += (double)(a[i] - b[i]) * (a[i] - b[i]); }
    e /= n;
    return e > 0 ? 10 * std::log10(255.0 * 255.0 / e) : 99.0;
}

// A test picture for each channel: smooth shapes that differ per channel
static uint8_t testPixel(int apid, int x, int y) {
    double v = 128 + 70 * std::sin(x / (30.0 + apid)) * std::cos(y / 21.0) + 40 * std::sin((x + 2 * y) / 97.0);
    if ((x - 700) * (x - 700) + (y - 40) * (y - 40) < 900) { v = 240 - 3 * (apid - 64); }
    return (uint8_t)std::clamp((int)v, 0, 255);
}

// Builds a pass: S strips of three channels -> packets -> VCDUs -> frames -> coded soft symbols
static bool buildNrzm = false;   // send the bits differentially coded, as Meteor-M2-3 and M2-4 do

static std::vector<int8_t> buildPass(int strips, const std::vector<int>& apids, int q, double sigma, int channelT, int leadIn,
                                     bool timestamps = true, int jitterMs = 0, uint32_t startMs = 36000000u) {
    // Packets
    std::vector<uint8_t> stream;
    std::map<int, int> seq;
    for (int s = 0; s < strips; s++) {
        for (int apid : apids) {
            for (int mcu = 0; mcu < IMAGE_WIDTH / 8; mcu += MCUS_PER_PACKET) {
                uint8_t blocks[MCUS_PER_PACKET][64];
                for (int b = 0; b < MCUS_PER_PACKET; b++) {
                    for (int y = 0; y < 8; y++) {
                        for (int x = 0; x < 8; x++) { blocks[b][y * 8 + x] = testPixel(apid, (mcu + b) * 8 + x, s * 8 + y); }
                    }
                }
                auto data = encodeMcus(blocks, MCUS_PER_PACKET, q);
                std::vector<uint8_t> p(20);
                int len = (int)(13 + data.size());   // data field after the primary header (14 + data), minus 1
                p[0] = (uint8_t)(0x08 | (apid >> 8));
                p[1] = (uint8_t)apid;
                p[2] = (uint8_t)(0xC0 | ((seq[apid] >> 8) & 0x3F));
                p[3] = (uint8_t)seq[apid];
                seq[apid]++;
                p[4] = (uint8_t)(len >> 8);
                p[5] = (uint8_t)len;
                // Scan time: one strip every 1.333 s from 10:00 UTC, a few ms apart per channel
                // jitterMs: every other strip step is that much longer (a clock that does not step evenly)
                uint32_t ms = timestamps ? startMs + (uint32_t)(s * 1333 + (s / 2) * jitterMs + (apid - 64) * 3) : 0xFFFFFFFFu;
                p[8] = (uint8_t)(ms >> 24);
                p[9] = (uint8_t)(ms >> 16);
                p[10] = (uint8_t)(ms >> 8);
                p[11] = (uint8_t)ms;
                p[14] = (uint8_t)mcu;
                p[19] = (uint8_t)q;
                p.insert(p.end(), data.begin(), data.end());
                // record where this packet starts
                stream.insert(stream.end(), p.begin(), p.end());
            }
        }
    }
    // Packet starts, to set each VCDU's first header pointer
    std::vector<size_t> starts;
    for (size_t off = 0; off + 6 <= stream.size();) {
        starts.push_back(off);
        off += ((size_t)stream[off + 4] << 8 | stream[off + 5]) + 7;
    }
    // Idle packet to fill the last VCDU
    {
        size_t fill = 882 * 2;
        std::vector<uint8_t> idle(fill, 0);
        idle[0] = 0x07;
        idle[1] = 0xFF;
        idle[4] = (uint8_t)((fill - 7) >> 8);
        idle[5] = (uint8_t)(fill - 7);
        starts.push_back(stream.size());
        stream.insert(stream.end(), idle.begin(), idle.end());
    }
    // VCDUs and frames
    std::vector<uint8_t> bits;
    auto pushBytes = [&](const uint8_t* b, size_t n) {
        for (size_t i = 0; i < n; i++) {
            for (int j = 7; j >= 0; j--) { bits.push_back((b[i] >> j) & 1); }
        }
    };
    const uint8_t* pn = pnSequence();
    uint32_t count = 0;
    size_t si = 0;
    for (size_t off = 0; off + 882 <= stream.size(); off += 882) {
        uint8_t v[892] = { 0 };
        const int scid = 0x9B;
        v[0] = (uint8_t)(0x40 | (scid >> 2));
        v[1] = (uint8_t)(((scid & 3) << 6) | 5);
        v[2] = (uint8_t)(count >> 16);
        v[3] = (uint8_t)(count >> 8);
        v[4] = (uint8_t)count;
        count++;
        while (si < starts.size() && starts[si] < off) { si++; }
        int fhp = (si < starts.size() && starts[si] < off + 882) ? (int)(starts[si] - off) : 0x7FF;
        v[8] = (uint8_t)(fhp >> 8);
        v[9] = (uint8_t)fhp;
        memcpy(v + 10, &stream[off], 882);
        uint8_t cw[4][255];
        for (int j = 0; j < 223; j++) {
            for (int k = 0; k < 4; k++) { cw[k][j] = v[4 * j + k]; }
        }
        for (int k = 0; k < 4; k++) { rsEncode(cw[k], cw[k] + 223); }
        uint8_t f[1024] = { 0x1A, 0xCF, 0xFC, 0x1D };
        for (int i = 0; i < 1020; i++) { f[4 + i] = cw[i % 4][i / 4] ^ pn[i]; }
        pushBytes(f, 1024);
    }
    if (buildNrzm) {
        uint8_t prev = 1;   // either start works
        for (auto& b : bits) { b = prev = (uint8_t)(b ^ prev); }
    }
    std::vector<uint8_t> coded;
    uint8_t st = 0;
    convEncode(bits.data(), bits.size(), coded, st);
    // Soft symbols: noise lead-in, then the pass, rotated/mirrored as a demodulator might deliver it
    std::normal_distribution<double> g(0.0, sigma);
    std::vector<int8_t> out;
    auto clip = [](double v) { return (int8_t)std::clamp((int)std::lround(v), -127, 127); };
    for (int k = 0; k < leadIn; k++) {
        out.push_back(clip(g(rng) + (rng() & 1 ? 60 : -60)));
        out.push_back(clip(g(rng) + (rng() & 1 ? 60 : -60)));
    }
    for (size_t k = 0; k + 1 < coded.size(); k += 2) {
        int i = coded[k] ? 60 : -60, qv = coded[k + 1] ? 60 : -60, oi, oq;
        transform(channelT, i, qv, oi, oq);
        out.push_back(clip(oi + g(rng)));
        out.push_back(clip(oq + g(rng)));
    }
    return out;
}

static int decodeFile(const char* path, const char* prefix) {
    FILE* f = fopen(path, "rb");
    if (!f) {
        printf("cannot open %s\n", path);
        return 1;
    }
    Decoder d;
    std::vector<int8_t> b(2 * 65536);
    size_t got;
    while ((got = fread(b.data(), 1, b.size(), f)) >= 2) { d.push(b.data(), got / 2); }
    fclose(f);
    Stats s = d.stats();
    printf("%llu symbols, transform %d, %llu frames (%llu without sync), RS %llu ok / %llu failed (%llu symbols fixed), "
           "%llu VCDUs, %llu packets (%llu bad), spacecraft %u\n",
           (unsigned long long)s.symbols, s.transform, (unsigned long long)s.frames, (unsigned long long)s.framesBadSync,
           (unsigned long long)s.rsOk, (unsigned long long)s.rsFailed, (unsigned long long)s.rsCorrected,
           (unsigned long long)s.vcdus, (unsigned long long)s.packets, (unsigned long long)s.packetsBad, s.spacecraft);
    for (auto& [a, l] : d.channelLines()) { printf("  channel %d (APID %d): %d lines\n", a - FIRST_APID + 1, a, l); }
    for (auto& p : d.saveAll(prefix)) { printf("  wrote %s\n", p.c_str()); }
    return 0;
}

// A modulated pass for SDR++'s File Source: QPSK at 72 kBd, RRC 0.6, 4 samples per symbol, 1.2 kHz off, with noise.
// m23: as Meteor-M2-3 and M2-4 send it, differentially coded and OQPSK (Q half a symbol behind I).
static int writeWav(const char* path, int strips, bool m23 = false) {
    buildNrzm = m23;
    auto soft = buildPass(strips, { 64, 65, 68 }, 80, 0.0, 0, 2000);
    buildNrzm = false;
    const int sps = 4;
    const double fs = 72000.0 * sps, beta = 0.6, PI = 3.14159265358979;
    std::vector<double> h;
    for (int i = -8 * sps; i <= 8 * sps; i++) {
        double t = (double)i / sps, v;
        if (std::abs(t) < 1e-9) { v = 1 - beta + 4 * beta / PI; }
        else if (std::abs(std::abs(4 * beta * t) - 1) < 1e-9) {
            v = beta / std::sqrt(2) * ((1 + 2 / PI) * std::sin(PI / (4 * beta)) + (1 - 2 / PI) * std::cos(PI / (4 * beta)));
        }
        else { v = (std::sin(PI * t * (1 - beta)) + 4 * beta * t * std::cos(PI * t * (1 + beta))) / (PI * t * (1 - 16 * beta * beta * t * t)); }
        h.push_back(v);
    }
    size_t nsym = soft.size() / 2, n = nsym * sps + h.size() + sps;
    size_t qDelay = m23 ? sps / 2 : 0;
    std::vector<double> re(n, 0.0), im(n, 0.0);
    for (size_t k = 0; k < nsym; k++) {
        double si = soft[2 * k] > 0 ? 1.0 : -1.0, sq = soft[2 * k + 1] > 0 ? 1.0 : -1.0;
        for (size_t j = 0; j < h.size(); j++) {
            re[k * sps + j] += si * h[j];
            im[k * sps + j + qDelay] += sq * h[j];
        }
    }
    std::normal_distribution<double> g(0.0, 0.08);
    FILE* f = fopen(path, "wb");
    if (!f) { return 1; }
    uint32_t sr = (uint32_t)fs, bytes = (uint32_t)(n * 4);
    auto u32 = [&](uint32_t v) { fwrite(&v, 4, 1, f); };
    auto u16 = [&](uint16_t v) { fwrite(&v, 2, 1, f); };
    fwrite("RIFF", 1, 4, f); u32(36 + bytes); fwrite("WAVE", 1, 4, f);
    fwrite("fmt ", 1, 4, f); u32(16); u16(1); u16(2); u32(sr); u32(sr * 4); u16(4); u16(16);
    fwrite("data", 1, 4, f); u32(bytes);
    double ph = 0;
    std::vector<int16_t> out;
    for (size_t i = 0; i < n; i++) {
        double c = std::cos(ph), s = std::sin(ph);
        ph += 2 * PI * 1200.0 / fs;
        double a = 0.2 * (re[i] * c - im[i] * s) + g(rng), b = 0.2 * (re[i] * s + im[i] * c) + g(rng);
        out.push_back((int16_t)std::clamp((int)(a * 32767), -32767, 32767));
        out.push_back((int16_t)std::clamp((int)(b * 32767), -32767, 32767));
    }
    fwrite(out.data(), 2, out.size(), f);
    fclose(f);
    printf("wrote %s: %.1f s at %u S/s\n", path, n / fs, sr);
    return 0;
}

int main(int argc, char** argv) {
    if (argc > 2 && std::string(argv[1]) == "--wav") {
        return writeWav(argv[2], argc > 3 ? atoi(argv[3]) : 24, argc > 4 && std::string(argv[4]) == "m23");
    }
    if (argc > 1) { return decodeFile(argv[1], argc > 2 ? argv[2] : "lrpt"); }

    printf("Randomiser\n");
    {
        const uint8_t want[8] = { 0xFF, 0x48, 0x0E, 0xC0, 0x9A, 0x0D, 0x70, 0xBC };
        check(memcmp(pnSequence(), want, 8) == 0, "starts FF 48 0E C0 9A 0D 70 BC (CCSDS)");
    }

    printf("Convolutional code\n");
    {
        std::vector<uint8_t> bits(20000), coded, dec(20000);
        for (auto& b : bits) { b = rng() & 1; }
        uint8_t st = 0;
        convEncode(bits.data(), bits.size(), coded, st);
        for (double sigma : { 0.0, 35.0 }) {
            std::normal_distribution<double> g(0.0, sigma > 0 ? sigma : 1e-9);
            std::vector<int8_t> soft(coded.size());
            for (size_t i = 0; i < coded.size(); i++) {
                soft[i] = (int8_t)std::clamp((int)std::lround((coded[i] ? 60 : -60) + g(rng)), -127, 127);
            }
            viterbiDecode(soft.data(), bits.size(), dec.data());
            int errs = 0, raw = 0;
            for (size_t i = 0; i < bits.size(); i++) { errs += dec[i] != bits[i]; }
            for (size_t i = 0; i < coded.size(); i++) { raw += (soft[i] > 0) != (coded[i] != 0); }
            char m[128];
            snprintf(m, sizeof(m), "noise %.0f: %d of %d coded bits wrong before, %d of %d bits wrong after Viterbi", sigma, raw,
                     (int)coded.size(), errs, (int)bits.size());
            check(sigma == 0 ? errs == 0 : errs < (int)bits.size() / 500, m);
        }
    }

    printf("Reed-Solomon (255,223)\n");
    {
        int okFix = 0, okFail = 0;
        for (int trial = 0; trial < 20; trial++) {
            uint8_t cw[255], orig[255];
            for (int i = 0; i < 223; i++) { cw[i] = (uint8_t)rng(); }
            rsEncode(cw, cw + 223);
            memcpy(orig, cw, 255);
            int nerr = trial < 10 ? 16 : 17;
            std::vector<int> pos(255);
            for (int i = 0; i < 255; i++) { pos[i] = i; }
            std::shuffle(pos.begin(), pos.end(), rng);
            for (int i = 0; i < nerr; i++) { cw[pos[i]] ^= (uint8_t)(1 + rng() % 255); }
            int r = rsDecode(cw);
            if (nerr == 16) { okFix += r == 16 && memcmp(cw, orig, 255) == 0; }
            else { okFail += r < 0 || memcmp(cw, orig, 255) != 0; }
        }
        uint8_t clean[255];
        for (int i = 0; i < 223; i++) { clean[i] = (uint8_t)rng(); }
        rsEncode(clean, clean + 223);
        check(rsDecode(clean) == 0, "a clean codeword needs nothing fixed");
        check(okFix == 10, std::to_string(okFix) + "/10 codewords with 16 wrong symbols corrected");
        check(okFail == 10, std::to_string(okFail) + "/10 codewords with 17 wrong symbols reported uncorrectable");
    }

    printf("Image blocks\n");
    {
        uint8_t in[MCUS_PER_PACKET][64], out[MCUS_PER_PACKET][64];
        for (int b = 0; b < MCUS_PER_PACKET; b++) {
            for (int i = 0; i < 64; i++) { in[b][i] = testPixel(64, b * 8 + i % 8, i / 8); }
        }
        auto data = encodeMcus(in, MCUS_PER_PACKET, 80);
        int got = decodeMcus(data.data(), data.size(), 80, out);
        double p = psnr(&in[0][0], &out[0][0], sizeof(in));
        char m[96];
        snprintf(m, sizeof(m), "14 blocks at quality 80 in %d bytes: %d decoded, %.1f dB PSNR", (int)data.size(), got, p);
        check(got == MCUS_PER_PACKET && p > 35, m);
    }

    printf("Whole pass\n");
    for (int t : { 0, 3, 5 }) {
        const int strips = 8;
        std::vector<int> apids = { 64, 65, 68 };
        auto soft = buildPass(strips, apids, 80, 45.0, t, 5000);
        Decoder d;
        // Arbitrary chunk sizes, as the demodulator delivers them
        for (size_t off = 0; off < soft.size() / 2;) {
            size_t n = std::min<size_t>(soft.size() / 2 - off, 1000 + rng() % 9000);
            d.push(&soft[2 * off], n);
            off += n;
        }
        Stats s = d.stats();
        bool all = true;
        double worst = 99;
        for (int a : apids) {
            int lines;
            auto px = d.channel(a, lines);
            if (lines != strips * 8) {
                all = false;
                continue;
            }
            std::vector<uint8_t> ref((size_t)lines * IMAGE_WIDTH);
            for (int y = 0; y < lines; y++) {
                for (int x = 0; x < IMAGE_WIDTH; x++) { ref[(size_t)y * IMAGE_WIDTH + x] = testPixel(a, x, y); }
            }
            worst = std::min(worst, psnr(ref.data(), px.data(), ref.size()));
        }
        char m[200];
        snprintf(m, sizeof(m), "rotation/mirror %d: %llu frames (%llu no sync), RS %llu ok %llu failed (%llu fixed), %llu packets; 3 channels x %d lines, worst %.1f dB",
                 t, (unsigned long long)s.frames, (unsigned long long)s.framesBadSync, (unsigned long long)s.rsOk, (unsigned long long)s.rsFailed,
                 (unsigned long long)s.rsCorrected, (unsigned long long)s.packets, strips * 8, worst);
        check(all && s.rsFailed == 0 && worst > 33 && s.spacecraft == 0x9B, m);
    }

    printf("Differentially coded (Meteor-M2-3, M2-4)\n");
    for (int t : { 0, 2, 6 }) {
        buildNrzm = true;
        auto soft = buildPass(8, { 64, 65, 67 }, 80, 40.0, t, 5000);
        buildNrzm = false;
        Decoder d;
        for (size_t off = 0; off < soft.size() / 2;) {
            size_t n = std::min<size_t>(soft.size() / 2 - off, 1000 + rng() % 9000);
            d.push(&soft[2 * off], n);
            off += n;
        }
        Stats s = d.stats();
        int lines = 0;
        auto px = d.channel(67, lines);
        double q = 0;
        if (lines == 64) {
            std::vector<uint8_t> ref((size_t)lines * IMAGE_WIDTH);
            for (int y = 0; y < lines; y++) {
                for (int x = 0; x < IMAGE_WIDTH; x++) { ref[(size_t)y * IMAGE_WIDTH + x] = testPixel(67, x, y); }
            }
            q = psnr(ref.data(), px.data(), ref.size());
        }
        char m[200];
        snprintf(m, sizeof(m), "transform %d: differential %d, %llu frames, RS %llu ok %llu failed, channel 4: %d lines, %.1f dB",
                 t, (int)s.differential, (unsigned long long)s.frames, (unsigned long long)s.rsOk, (unsigned long long)s.rsFailed, lines, q);
        check(s.differential && s.rsFailed == 0 && lines == 64 && q > 33, m);
    }

    printf("Timing slip\n");
    {
        auto soft = buildPass(6, { 64, 65, 68 }, 80, 30.0, 2, 3000);
        // Lose one symbol half way through, as a clock recovery slip would
        size_t mid = (soft.size() / 4) * 2;
        soft.erase(soft.begin() + mid, soft.begin() + mid + 2);
        Decoder d;
        d.push(soft.data(), soft.size() / 2);
        Stats s = d.stats();
        int lines;
        d.channel(64, lines);
        char m[160];
        snprintf(m, sizeof(m), "one symbol dropped mid-pass: %llu frames, %llu without sync, RS failed %llu, %d of 48 lines",
                 (unsigned long long)s.frames, (unsigned long long)s.framesBadSync, (unsigned long long)s.rsFailed, lines);
        check(s.rsFailed <= 4 && lines >= 40, m);
    }

    printf("Lost frames\n");
    for (bool ts : { true, false }) {
        const int strips = 10;
        auto soft = buildPass(strips, { 64, 65, 68 }, 80, 30.0, 1, 3000, ts);
        // A fade: wipe out 1.5 frames' worth of symbols part way through (replace with noise)
        std::normal_distribution<double> g(0.0, 60.0);
        size_t a = 2 * (3000 + 12 * FRAME_BITS + 1000), b = a + 2 * (FRAME_BITS * 3 / 2);
        for (size_t i = a; i < b && i < soft.size(); i++) { soft[i] = (int8_t)std::clamp((int)std::lround(g(rng)), -127, 127); }
        Decoder d;
        d.push(soft.data(), soft.size() / 2);
        // Blocks that came through must match the source picture on every channel (same rows for all of them)
        int lines = 0, blocksOk = 0, blocksBad = 0;
        for (int a2 : { 64, 65, 68 }) {
            int l;
            auto px = d.channel(a2, l);
            lines = l;
            for (int by = 0; by < l / 8; by++) {
                for (int bx = 0; bx < IMAGE_WIDTH / 8; bx++) {
                    uint8_t got[64], ref[64];
                    bool blank = true;
                    for (int i = 0; i < 64; i++) {
                        int x = bx * 8 + i % 8, y = by * 8 + i / 8;
                        got[i] = px[(size_t)y * IMAGE_WIDTH + x];
                        ref[i] = testPixel(a2, x, y);
                        blank = blank && got[i] == 0;
                    }
                    if (blank) { continue; }
                    (psnr(ref, got, 64) > 22 ? blocksOk : blocksBad)++;
                }
            }
        }
        const int all = 3 * strips * (IMAGE_WIDTH / 8);
        Stats s2 = d.stats();
        char m[200];
        snprintf(m, sizeof(m), "%s: RS failed %llu, picture %d lines, %d of %d blocks received and in place, %d misplaced",
                 ts ? "with scan times" : "without scan times (counting)", (unsigned long long)s2.rsFailed, lines, blocksOk, all, blocksBad);
        check(s2.rsFailed > 0 && blocksBad == 0 && blocksOk > all * 7 / 10 && (!ts || lines == strips * 8), m);
    }

    printf("Same pass twice (a looping recording)\n");
    {
        auto soft = buildPass(6, { 64, 65, 68 }, 80, 20.0, 0, 2000);
        Decoder d;
        d.push(soft.data(), soft.size() / 2);
        d.push(soft.data(), soft.size() / 2);
        int lines;
        d.channel(64, lines);
        char m[120];
        snprintf(m, sizeof(m), "picture %d lines (the second copy lands on the same rows)", lines);
        check(lines == 48, m);
    }

    printf("Two passes 100 minutes apart, without Clear\n");
    {
        auto p1 = buildPass(6, { 64, 65, 68 }, 80, 20.0, 0, 2000);
        auto p2 = buildPass(6, { 64, 65, 68 }, 80, 20.0, 0, 2000, true, 0, 36000000u + 6000000u);
        Decoder d;
        d.push(p1.data(), p1.size() / 2);
        d.push(p2.data(), p2.size() / 2);
        int lines;
        auto px = d.channel(64, lines);
        // The second pass starts 2 blank strips below the first. Either pass may lose its first strip while locking,
        // so check the last 4 strips (rows of pass 2 ending at row 47) and count the blank rows.
        double worst = 99;
        int blankRows = 0;
        for (int y = 0; y < lines; y++) {
            bool blank = true;
            for (int x = 0; x < IMAGE_WIDTH && blank; x++) { blank = px[(size_t)y * IMAGE_WIDTH + x] == 0; }
            blankRows += blank;
        }
        for (int j = 0; j < 32 && lines >= 32; j++) {
            std::vector<uint8_t> ref(IMAGE_WIDTH);
            for (int x = 0; x < IMAGE_WIDTH; x++) { ref[x] = testPixel(64, x, 47 - j); }
            worst = std::min(worst, psnr(ref.data(), &px[(size_t)(lines - 1 - j) * IMAGE_WIDTH], IMAGE_WIDTH));
        }
        char m[160];
        snprintf(m, sizeof(m), "picture %d lines (two passes and a gap), %d blank rows, second pass rows %.1f dB", lines, blankRows, worst);
        // 16 for the gap, plus up to one strip lost where the first pass breaks off mid-frame
        check(lines >= 96 && lines <= 112 && blankRows >= 16 && blankRows <= 24 && worst > 30, m);
    }

    printf("Uneven scan clock\n");
    {
        // Every other strip step is 1433 ms instead of 1333 ms: placing from the first packet's time drifts
        const int strips = 40;
        auto soft = buildPass(strips, { 64, 65, 68 }, 80, 20.0, 0, 2000, true, 100);
        Decoder d;
        d.push(soft.data(), soft.size() / 2);
        int lines;
        auto px = d.channel(65, lines);
        int bad = 0;
        for (int y = 0; y < lines && lines == strips * 8; y++) {
            std::vector<uint8_t> ref(IMAGE_WIDTH);
            for (int x = 0; x < IMAGE_WIDTH; x++) { ref[x] = testPixel(65, x, y); }
            bad += psnr(ref.data(), &px[(size_t)y * IMAGE_WIDTH], IMAGE_WIDTH) < 30;
        }
        char m[120];
        snprintf(m, sizeof(m), "picture %d lines for %d strips, %d rows wrong", lines, strips, bad);
        check(lines == strips * 8 && bad == 0, m);
    }

    printf("Losing the signal\n");
    {
        auto soft = buildPass(4, { 64 }, 80, 20.0, 0, 2000);
        std::normal_distribution<double> g(0.0, 40.0);
        for (int i = 0; i < 2 * 60 * FRAME_BITS; i++) { soft.push_back((int8_t)std::clamp((int)std::lround(g(rng)), -127, 127)); }
        Decoder d;
        d.push(soft.data(), soft.size() / 2);
        Stats s = d.stats();
        char m[120];
        snprintf(m, sizeof(m), "after 60 frames of noise: %s, %llu VCDUs", s.locked ? "still locked" : "searching", (unsigned long long)s.vcdus);
        check(!s.locked && s.vcdus > 0, m);
    }

    printf("Long fade without scan times\n");
    {
        // About 10 strips' worth of frames lost (more than the 8 that used to turn the sequence counts off)
        const int strips = 24;
        auto soft = buildPass(strips, { 64, 65, 68 }, 80, 20.0, 0, 2000, false);
        std::normal_distribution<double> g(0.0, 60.0);
        size_t a = 2 * (2000 + 15 * (size_t)FRAME_BITS), b = a + 2 * 30 * (size_t)FRAME_BITS;
        for (size_t i = a; i < b && i < soft.size(); i++) { soft[i] = (int8_t)std::clamp((int)std::lround(g(rng)), -127, 127); }
        Decoder d;
        d.push(soft.data(), soft.size() / 2);
        int ok = 0, bad = 0, lines = 0;
        for (int a2 : { 64, 65, 68 }) {
            auto px = d.channel(a2, lines);
            for (int by = 0; by < lines / 8; by++) {
                for (int bx = 0; bx < IMAGE_WIDTH / 8; bx++) {
                    uint8_t got[64], ref[64];
                    bool blank = true;
                    for (int i = 0; i < 64; i++) {
                        int x = bx * 8 + i % 8, y = by * 8 + i / 8;
                        got[i] = px[(size_t)y * IMAGE_WIDTH + x];
                        ref[i] = testPixel(a2, x, y);
                        blank = blank && got[i] == 0;
                    }
                    if (!blank) { (psnr(ref, got, 64) > 22 ? ok : bad)++; }
                }
            }
        }
        char m[160];
        Stats st = d.stats();
        snprintf(m, sizeof(m), "picture %d lines for %d strips, %d blocks in place, %d misplaced (%llu frames, %llu packets)", lines, strips,
                 ok, bad, (unsigned long long)st.frames, (unsigned long long)st.packets);
        check(lines == strips * 8 && bad == 0 && ok > 3 * (strips - 12) * (IMAGE_WIDTH / 8), m);
    }

    printf("Two minutes of noise\n");
    {
        // 72 kBd for 120 s: no false locks (with two-frame sync search there were several a minute)
        Decoder d;
        std::normal_distribution<double> g(0.0, 40.0);
        std::vector<int8_t> blk(2 * 72000);
        for (int s2 = 0; s2 < 120; s2++) {
            for (auto& v : blk) { v = (int8_t)std::clamp((int)std::lround(g(rng)), -127, 127); }
            d.push(blk.data(), blk.size() / 2);
        }
        Stats st = d.stats();
        char m[120];
        snprintf(m, sizeof(m), "%llu false locks, %llu good codewords", (unsigned long long)st.locks, (unsigned long long)st.rsOk);
        check(st.locks == 0 && st.rsOk == 0, m);
    }

    printf("Noise only\n");
    {
        std::normal_distribution<double> g(0.0, 50.0);
        std::vector<int8_t> soft(2 * 400000);
        for (auto& v : soft) { v = (int8_t)std::clamp((int)std::lround(g(rng)), -127, 127); }
        Decoder d;
        d.push(soft.data(), soft.size() / 2);
        Stats s = d.stats();
        check(s.vcdus == 0 && s.packets == 0, "400k symbols of noise: " + std::to_string(s.vcdus) + " VCDUs, " +
                                                   std::to_string(s.packets) + " packets");
    }

    printf(failures ? "%d FAILED\n" : "All checks passed\n", failures);
    return failures ? 1 : 0;
}
