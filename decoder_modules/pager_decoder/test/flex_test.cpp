// Tests for the FLEX receiver core.
//   flex_test                 synthetic checks
//   flex_test file.cf32 [fs]  decode a recording (complex float, channel at 0 Hz; default 32000 S/s). Prints frame
//                             headers and page metadata counts only.
#include "flex/flex.h"
#include <cmath>
#include <cstdio>
#include <map>
#include <random>
#include <string>
#include <vector>

using namespace flex;
static int failures = 0;
static std::mt19937 rng(7);

static void check(bool ok, const std::string& what) {
    printf("  %s %s\n", ok ? "ok  " : "FAIL", what.c_str());
    if (!ok) { failures++; }
}

struct TxPage {
    uint32_t capcode;
    int type, len;
};

// The true bits of one frame (sync 1, FIW, sync 2) and its data symbols. Data words come per phase.
struct Frame {
    std::vector<int> levels;   // one entry per symbol at its own rate: -3..3 in odd steps (2-level uses +-3)
    std::vector<double> rates; // symbol rate of each entry
};

static void pushBits(Frame& f, const std::vector<uint8_t>& bits, double rate) {
    for (auto b : bits) {
        f.levels.push_back(b ? 3 : -3);
        f.rates.push_back(rate);
    }
}

static std::vector<uint8_t> wordBits(uint32_t d) {
    uint8_t b[32];
    encodeWord(d, b);
    return std::vector<uint8_t>(b, b + 32);
}

// Phase contents: BIW, addresses, vectors, message words, then filler
static std::vector<uint32_t> phaseWords(const std::vector<TxPage>& pages) {
    std::vector<uint32_t> w(88);
    std::uniform_int_distribution<uint32_t> any(0, 0x1FFFFF);
    int n = (int)pages.size();
    int aoff = 1, voff = aoff + n;
    if (n == 0) { voff = 2; }   // no addresses: vector field just past the address field
    uint32_t biw = ((uint32_t)(aoff - 1) << 8) | ((uint32_t)voff << 10);
    w[0] = withChecksum(biw);
    int msg = voff + n;
    for (int i = 0; i < n; i++) {
        w[aoff + i] = pages[i].capcode + 0x8000;
        int lenField = pages[i].type == MSG_NUMERIC ? pages[i].len - 1 : pages[i].len;
        w[voff + i] = withChecksum(((uint32_t)pages[i].type << 4) | ((uint32_t)msg << 7) | ((uint32_t)lenField << 14));
        msg += pages[i].len;
    }
    for (int i = voff + n; i < 88; i++) { w[i] = any(rng); }
    if (n == 0) { w[1] = 0x1FFFFF; }
    return w;
}

static Frame buildFrame(const Mode& m, int cycle, int frameNo, const std::vector<std::vector<TxPage>>& pagesPerPhase) {
    Frame f;
    std::vector<uint8_t> bits;
    for (int i = 0; i < 32; i++) { bits.push_back(i & 1); }   // bit sync
    // Raw receiver sense: A = code, A6C6; B = AAAA; inverted A. On air (true sense) each bit is inverted.
    uint64_t rawA = ((uint64_t)m.code << 16) | 0xA6C6, rawB = 0xAAAA, rawAi = (~rawA) & 0xFFFFFFFFull;
    for (int i = 31; i >= 0; i--) { bits.push_back(!((rawA >> i) & 1)); }
    for (int i = 15; i >= 0; i--) { bits.push_back(!((rawB >> i) & 1)); }
    for (int i = 31; i >= 0; i--) { bits.push_back(!((rawAi >> i) & 1)); }
    auto fiw = wordBits(withChecksum(((uint32_t)cycle << 4) | ((uint32_t)frameNo << 8)));
    bits.insert(bits.end(), fiw.begin(), fiw.end());
    pushBits(f, bits, 1600);
    // Sync 2: 25 ms at the data rate
    int s2 = m.baud * 25 / 1000;
    for (int i = 0; i < s2; i++) {
        f.levels.push_back((i & 1) ? 3 : -3);
        f.rates.push_back(m.baud);
    }
    // Data: phases, each 88 words interleaved per block
    int nph = m.phases();
    std::vector<std::vector<uint8_t>> pbits(nph, std::vector<uint8_t>(2816));
    for (int ph = 0; ph < nph; ph++) {
        auto words = phaseWords(ph < (int)pagesPerPhase.size() ? pagesPerPhase[ph] : std::vector<TxPage>());
        for (int q = 0; q < 88; q++) {
            auto wb = wordBits(words[q]);
            for (int i = 0; i < 32; i++) { pbits[ph][(q / 8) * 256 + i * 8 + (q % 8)] = wb[i]; }
        }
    }
    int nsym = m.baud * 1760 / 1000;
    std::vector<size_t> pos(nph, 0);
    for (int s = 0; s < nsym; s++) {
        int ph0 = (m.baud == 3200 && (s & 1)) ? (m.levels == 4 ? 2 : 1) : 0;
        uint8_t a = pbits[ph0][pos[ph0]++];
        int lev;
        if (m.levels == 2) { lev = a ? 3 : -3; }
        else {
            uint8_t b = pbits[ph0 + 1][pos[ph0 + 1]++];
            lev = a ? (b ? 1 : 3) : (b ? -1 : -3);   // Gray: 10 +outer, 11 +inner, 01 -inner, 00 -outer
        }
        f.levels.push_back(lev);
        f.rates.push_back(m.baud);
    }
    return f;
}

// FSK modulate frames at fs: outer deviation devHz, smoothed transitions; offHz carrier offset. Frames listed in
// txOn are sent in full; others stop after the first data block (as real idle frames do). Noise for SNR snrDb in
// the 16 kHz channel.
static std::vector<std::complex<float>> modulate(const std::vector<Frame>& frames, double fs, double devHz, double offHz, double snrDb,
                                                 const std::vector<bool>& full, double leadSec = 0.3) {
    std::vector<std::complex<float>> x;
    std::normal_distribution<float> g(0, 1);
    double sigma = std::sqrt(std::pow(10.0, -snrDb / 10.0) / 2.0);
    double ph = 0, f = 0;
    auto emit = [&](double inst, bool on) {
        f += (inst - f) * 0.35;   // a little premodulation smoothing
        ph += 2 * 3.14159265358979 * (f + offHz) / fs;
        std::complex<float> s = on ? std::complex<float>((float)std::cos(ph), (float)std::sin(ph)) : std::complex<float>(0, 0);
        x.push_back(s + std::complex<float>(g(rng) * (float)sigma, g(rng) * (float)sigma));
    };
    for (int i = 0; i < (int)(leadSec * fs); i++) { emit(0, false); }
    double t = 0;   // time within the frame
    for (size_t k = 0; k < frames.size(); k++) {
        const Frame& fr = frames[k];
        double frameLen = 1.875, tStart = x.size() / fs;
        double headerSec = 0, onUntil = frameLen;
        if (!full[k]) {
            // Sync 1 + FIW (144 bits at 1600) + sync 2 (25 ms) + one block (160 ms)
            onUntil = 144 / 1600.0 + 0.025 + 0.160;
        }
        t = 0;
        for (size_t s = 0; s < fr.levels.size(); s++) {
            double T = 1.0 / fr.rates[s];
            double inst = fr.levels[s] / 3.0 * devHz;
            while (x.size() / fs < tStart + t + T) { emit(inst, x.size() / fs - tStart < onUntil); }
            t += T;
            (void)headerSec;
        }
        while (x.size() / fs < tStart + frameLen) { emit(0, false); }
    }
    for (int i = 0; i < (int)(0.3 * fs); i++) { emit(0, false); }
    return x;
}

static int runFile(const char* path, double fs) {
    FILE* f = fopen(path, "rb");
    if (!f) {
        printf("cannot open %s\n", path);
        return 1;
    }
    Receiver rx(fs);
    int frames = 0, pages = 0;
    rx.onFrame = [&](const FrameInfo& fi) {
        frames++;
        int mm = (int)(fi.secondsPastHour() / 60);
        printf("frame cycle %2d frame %3d (%02d:%05.2f past the hour) %d bps %d-level, FIW fixed %d, BIW phases %d, words ok %d/%d, eye %.1f dB\n",
               fi.cycle, fi.frame, mm, fi.secondsPastHour() - mm * 60, fi.mode.bps(), fi.mode.levels, fi.fiwCorrected, fi.phasesWithBiw,
               fi.wordsOk, fi.words, fi.levelDb);
    };
    std::map<std::string, int> kinds;   // type and length only: no capcodes or contents
    rx.onPage = [&](const Page& p) {
        pages++;
        kinds[std::string(messageTypeName(p.type)) + (p.longAddress ? " (long address)" : "") + ", " + std::to_string(p.lengthWords) + " words" +
              (p.vectorChecksumOk ? "" : ", vector check failed")]++;
    };
    std::vector<std::complex<float>> buf(8192);
    size_t n;
    while ((n = fread(buf.data(), sizeof(buf[0]), buf.size(), f)) > 0) { rx.process(buf.data(), n); }
    fclose(f);
    printf("%d frames, %d syncs, %d FIW failures, %d pages\n", frames, (int)rx.stats().syncs, (int)rx.stats().fiwFailed, pages);
    for (auto& [k, v] : kinds) { printf("  %-48s %d\n", k.c_str(), v); }
    return 0;
}

int main(int argc, char** argv) {
    if (argc > 1) { return runFile(argv[1], argc > 2 ? atof(argv[2]) : 32000.0); }

    printf("Words\n");
    {
        std::uniform_int_distribution<uint32_t> any(0, 0x1FFFFF);
        std::uniform_int_distribution<int> pos(0, 31);
        int ok0 = 0, ok1 = 0, ok2 = 0, bad3 = 0, wrong3 = 0;
        const int N = 2000;
        for (int k = 0; k < N; k++) {
            uint32_t d = any(rng);
            uint8_t b[32];
            encodeWord(d, b);
            ok0 += decodeWord(b) == (int32_t)d;
            int p1 = pos(rng), p2, p3;
            do { p2 = pos(rng); } while (p2 == p1);
            do { p3 = pos(rng); } while (p3 == p1 || p3 == p2);
            b[p1] ^= 1;
            ok1 += decodeWord(b) == (int32_t)d;
            b[p2] ^= 1;
            ok2 += decodeWord(b) == (int32_t)d;
            b[p3] ^= 1;
            int32_t r = decodeWord(b);
            bad3 += r < 0;
            wrong3 += r >= 0 && r != (int32_t)d;
        }
        check(ok0 == N && ok1 == N && ok2 == N, "BCH(31,21) + parity: clean, 1 and 2 errors all corrected");
        check(bad3 == N && wrong3 == 0, "3 errors detected, never miscorrected (" + std::to_string(bad3) + "/" + std::to_string(N) + ")");
        check(checksumOk(withChecksum(0x12345 << 4)) && !checksumOk(0x123456 & 0x1FFFFF ^ 1), "4-bit checksum");
        // The real frame header from the 153.025 MHz recording (cycle 7 frame 13)
        check(checksumOk(withChecksum((7 << 4) | (13 << 8))), "frame header checksum");
    }

    printf("Synthetic frames\n");
    const double fs = 32000;
    for (const auto& m : modes()) {
        if (m.code == 0x4C7C) { continue; }   // same layout as 0xDEA0
        std::vector<Frame> frames;
        std::vector<bool> full;
        std::vector<std::vector<std::vector<TxPage>>> sent;
        for (int k = 0; k < 6; k++) {
            std::vector<std::vector<TxPage>> pp(m.phases());
            if (k % 2 == 1) {
                pp[0] = { { 1234567u, MSG_ALPHA, 12 }, { 200001u, MSG_NUMERIC, 3 } };
                if (m.phases() > 1) { pp[m.phases() - 1] = { { 777u + k, MSG_SHORT, 0 } }; }
            }
            sent.push_back(pp);
            frames.push_back(buildFrame(m, 7, 10 + k, pp));
            full.push_back(k % 2 == 1);   // idle frames stop after block 0, like the real network
        }
        auto x = modulate(frames, fs, 4800.0, -875.0, 20.0, full);
        Receiver rx(fs);
        std::vector<FrameInfo> got;
        std::vector<Page> pages;
        rx.onFrame = [&](const FrameInfo& f) { got.push_back(f); };
        rx.onPage = [&](const Page& p) { pages.push_back(p); };
        for (size_t i = 0; i < x.size(); i += 1000) { rx.process(x.data() + i, std::min<size_t>(1000, x.size() - i)); }
        bool framesOk = got.size() == 6;
        for (size_t k = 0; framesOk && k < got.size(); k++) {
            framesOk = got[k].cycle == 7 && got[k].frame == 10 + (int)k && got[k].mode.code == m.code;
        }
        size_t want = 0;
        for (auto& pp : sent) {
            for (auto& v : pp) { want += v.size(); }
        }
        bool pagesOk = pages.size() == want;
        size_t pi = 0;
        for (size_t k = 0; k < sent.size() && pagesOk; k++) {
            for (int ph = 0; ph < (int)sent[k].size() && pagesOk; ph++) {
                for (auto& tp : sent[k][ph]) {
                    const Page& p = pages[pi++];
                    pagesOk = p.capcode == tp.capcode && p.type == tp.type && p.lengthWords == tp.len && p.vectorChecksumOk && p.frame == 10 + (int)k;
                }
            }
        }
        char what[128];
        snprintf(what, sizeof(what), "%d bps %d-level: %zu/6 frames, %zu/%zu pages with capcode, type and length", m.bps(), m.levels, got.size(),
                 pages.size(), want);
        check(framesOk && pagesOk, what);
    }

    printf("Real-network conditions (1600 bps, +-3.2 kHz, transmitter off after block 0)\n");
    {
        const Mode m = modes()[0];
        for (double snr : { 12.0, 9.0, 7.0, 5.0 }) {
            int framesGot = 0, pagesGot = 0, pagesWrong = 0, pagesSent = 0;
            for (int rep = 0; rep < 4; rep++) {
                std::vector<Frame> frames;
                std::vector<bool> full;
                for (int k = 0; k < 8; k++) {
                    std::vector<std::vector<TxPage>> pp(1);
                    if (k == 3) { pp[0] = { { 1900000u, MSG_ALPHA, 20 }, { 98765u, MSG_SHORT, 0 }, { 3333u, MSG_NUMERIC, 2 } }; }
                    pagesSent += (int)pp[0].size();
                    frames.push_back(buildFrame(m, 3, 40 + k, pp));
                    full.push_back(k == 3);
                }
                auto x = modulate(frames, fs, 3200.0, -875.0, snr, full);
                Receiver rx(fs);
                rx.onFrame = [&](const FrameInfo&) { framesGot++; };
                rx.onPage = [&](const Page& p) {
                    bool known = p.capcode == 1900000u || p.capcode == 98765u || p.capcode == 3333u;
                    if (known && p.frame == 43) { pagesGot++; }
                    else { pagesWrong++; }
                };
                rx.process(x.data(), x.size());
            }
            printf("       SNR %4.1f dB: %d/32 frame headers, %d/%d pages, %d false pages\n", snr, framesGot, pagesGot, pagesSent, pagesWrong);
            if (snr >= 9.0) {
                check(framesGot == 32 && pagesGot == pagesSent && pagesWrong == 0, "all frames and pages at " + std::to_string((int)snr) + " dB, no false pages");
            }
            else { check(pagesWrong == 0, "no false pages at " + std::to_string((int)snr) + " dB"); }
        }
    }

    printf("Noise only\n");
    {
        std::normal_distribution<float> g(0, 1);
        std::vector<std::complex<float>> x((size_t)(fs * 60));
        for (auto& v : x) { v = std::complex<float>(g(rng), g(rng)); }
        Receiver rx(fs);
        int frames = 0, pages = 0;
        rx.onFrame = [&](const FrameInfo&) { frames++; };
        rx.onPage = [&](const Page&) { pages++; };
        rx.process(x.data(), x.size());
        check(frames == 0 && pages == 0, "60 s of noise: no frames, no pages");
    }

    printf(failures ? "%d FAILED\n" : "All checks passed\n", failures);
    return failures ? 1 : 0;
}
