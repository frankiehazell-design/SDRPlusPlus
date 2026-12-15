// Tests for the POCSAG receiver core.
//   pocsag_test                 synthetic checks
//   pocsag_test file.cf32 [fs]  decode a recording (complex float, channel at 0 Hz; default 38400 S/s). Prints page
//                               counts by speed and type only.
#include "pocsag/pocsag.h"
#include <cmath>
#include <cstdio>
#include <map>
#include <random>
#include <string>
#include <vector>

using namespace pocsag;
static int failures = 0;
static std::mt19937 rng(11);

static void check(bool ok, const std::string& what) {
    printf("  %s %s\n", ok ? "ok  " : "FAIL", what.c_str());
    if (!ok) { failures++; }
}

struct TxPage {
    uint32_t capcode;
    int function, words;
};

// Preamble, then batches (sync + 16 codewords); each address goes in its capcode's frame
static std::vector<uint8_t> transmission(const std::vector<TxPage>& pages) {
    std::vector<uint32_t> cws;
    std::uniform_int_distribution<uint32_t> any(0, 0xFFFFF);
    for (const auto& p : pages) {
        int frame = p.capcode & 7;
        while ((int)(cws.size() % 16) / 2 != frame) { cws.push_back(IDLE); }
        cws.push_back(encodeCodeword(((p.capcode >> 3) << 2) | (uint32_t)p.function));
        for (int w = 0; w < p.words; w++) { cws.push_back(encodeCodeword((1u << 20) | any(rng))); }
    }
    cws.push_back(IDLE);
    while (cws.size() % 16) { cws.push_back(IDLE); }
    std::vector<uint8_t> bits;
    for (int i = 0; i < 576; i++) { bits.push_back((i & 1) ? 0 : 1); }
    for (size_t k = 0; k < cws.size(); k++) {
        if (k % 16 == 0) {
            for (int j = 31; j >= 0; j--) { bits.push_back((SYNC >> j) & 1); }
        }
        for (int j = 31; j >= 0; j--) { bits.push_back((cws[k] >> j) & 1); }
    }
    return bits;
}

// 2FSK, bit 1 = lower tone, +-devHz around offHz; noise for snrDb in the channel; silence either side
static std::vector<std::complex<float>> modulate(const std::vector<std::vector<uint8_t>>& txs, double baud, double fs, double devHz,
                                                 double offHz, double snrDb, bool invert = false) {
    std::vector<std::complex<float>> x;
    std::normal_distribution<float> g(0, 1);
    double sigma = std::sqrt(std::pow(10.0, -snrDb / 10.0) / 2.0);
    double ph = 0, f = 0;
    auto emit = [&](double inst, bool on) {
        f += (inst - f) * 0.3;
        ph += 2 * 3.14159265358979 * (f + offHz) / fs;
        std::complex<float> s = on ? std::complex<float>((float)std::cos(ph), (float)std::sin(ph)) : std::complex<float>(0, 0);
        x.push_back(s + std::complex<float>(g(rng) * (float)sigma, g(rng) * (float)sigma));
    };
    for (const auto& bits : txs) {
        for (int i = 0; i < (int)(0.5 * fs); i++) { emit(0, false); }
        double t0 = x.size() / fs;
        for (size_t i = 0; i < bits.size(); i++) {
            double inst = ((bits[i] != 0) != invert) ? -devHz : devHz;
            while (x.size() / fs < t0 + (i + 1) / baud) { emit(inst, true); }
        }
    }
    for (int i = 0; i < (int)(0.5 * fs); i++) { emit(0, false); }
    return x;
}

static int runFile(const char* path, double fs) {
    FILE* f = fopen(path, "rb");
    if (!f) {
        printf("cannot open %s\n", path);
        return 1;
    }
    Receiver rx(fs);
    std::map<std::string, int> kinds;
    int pages = 0, incomplete = 0, corrected = 0;
    rx.onPage = [&](const Page& p) {
        static const char* fn[] = { "numeric", "tone1", "tone2", "alpha" };
        kinds[std::to_string(p.baud) + " Bd " + (p.messageWords ? fn[p.function & 3] : "tone only")]++;
        pages++;
        incomplete += !p.complete;
        corrected += p.corrected;
    };
    std::vector<std::complex<float>> buf(8192);
    size_t n;
    while ((n = fread(buf.data(), sizeof(buf[0]), buf.size(), f)) > 0) { rx.process(buf.data(), n); }
    fclose(f);
    const Stats& s = rx.stats();
    printf("%llu transmissions, %llu batches (%llu too garbled for pages), codewords ok %llu/%llu, %d pages (%d cut off), %d bits corrected\n",
           (unsigned long long)s.transmissions, (unsigned long long)s.batches, (unsigned long long)s.badBatches, (unsigned long long)s.codewordsOk,
           (unsigned long long)s.codewords,
           pages, incomplete, corrected);
    for (auto& [k, v] : kinds) { printf("  %-24s %d\n", k.c_str(), v); }
    return 0;
}

int main(int argc, char** argv) {
    if (argc > 1) { return runFile(argv[1], argc > 2 ? atof(argv[2]) : 38400.0); }

    printf("Codewords\n");
    {
        check(decodeCodeword(SYNC) >= 0 && decodeCodeword(IDLE) >= 0, "the standard sync and idle words are valid codewords");
        check(encodeCodeword((uint32_t)decodeCodeword(IDLE)) == IDLE, "idle word round trip");
        std::uniform_int_distribution<uint32_t> any(0, 0x1FFFFF);
        std::uniform_int_distribution<int> pos(0, 31);
        int ok = 0;
        const int N = 2000;
        for (int k = 0; k < N; k++) {
            uint32_t d = any(rng);
            uint32_t cw = encodeCodeword(d);
            int a = pos(rng), b;
            do { b = pos(rng); } while (b == a);
            ok += decodeCodeword(cw) == (int32_t)d && decodeCodeword(cw ^ (1u << a)) == (int32_t)d &&
                  decodeCodeword(cw ^ (1u << a) ^ (1u << b)) == (int32_t)d;
        }
        check(ok == N, "0, 1 and 2 bit errors corrected");
    }

    const double fs = 38400;
    printf("Synthetic transmissions\n");
    for (int baud : { 512, 1200, 2400 }) {
        std::vector<TxPage> pages = { { 1234567, 3, 9 }, { 200016, 0, 2 }, { 7, 1, 0 }, { 1500003, 3, 25 } };
        auto x = modulate({ transmission(pages), transmission({ { 42, 0, 1 } }) }, baud, fs, 4500, -700, 20);
        Receiver rx(fs);
        std::vector<Page> got;
        rx.onPage = [&](const Page& p) { got.push_back(p); };
        for (size_t i = 0; i < x.size(); i += 777) { rx.process(x.data() + i, std::min<size_t>(777, x.size() - i)); }
        bool ok = got.size() == 5;
        pages.push_back({ 42, 0, 1 });
        for (size_t i = 0; ok && i < got.size(); i++) {
            ok = got[i].capcode == pages[i].capcode && got[i].function == pages[i].function && got[i].messageWords == pages[i].words &&
                 got[i].baud == baud && got[i].complete;
        }
        check(ok, std::to_string(baud) + " Bd: " + std::to_string(got.size()) + "/5 pages with capcode, function and length");
    }
    {
        auto x = modulate({ transmission({ { 1000001, 3, 4 } }) }, 1200, fs, 4500, 300, 20, true);
        Receiver rx(fs);
        int n = 0;
        rx.onPage = [&](const Page& p) { n += p.capcode == 1000001 && p.messageWords == 4; };
        rx.process(x.data(), x.size());
        check(n == 1, "inverted tones (receiver on the other sideband)");
    }

    printf("Weak signals (1200 Bd, 20 pages)\n");
    for (double snr : { 12.0, 9.0, 7.0, 5.0 }) {
        std::vector<TxPage> pages;
        std::uniform_int_distribution<uint32_t> cap(8, 2000000);
        for (int i = 0; i < 20; i++) { pages.push_back({ cap(rng), (int)(i % 4), (int)(i % 7) }); }
        std::vector<std::vector<uint8_t>> txs;
        for (int i = 0; i < 20; i += 4) { txs.push_back(transmission({ pages.begin() + i, pages.begin() + i + 4 })); }
        auto x = modulate(txs, 1200, fs, 4500, 0, snr);
        Receiver rx(fs);
        int right = 0, wrong = 0;
        rx.onPage = [&](const Page& p) {
            bool known = false;
            for (auto& t : pages) { known = known || (t.capcode == p.capcode && t.words == p.messageWords); }
            (known ? right : wrong)++;
        };
        rx.process(x.data(), x.size());
        printf("       SNR %4.1f dB: %d/20 pages right, %d wrong\n", snr, right, wrong);
        if (snr >= 9.0) { check(right == 20 && wrong == 0, "every page at " + std::to_string((int)snr) + " dB"); }
        else { check(wrong <= 1, "at most one wrong page at " + std::to_string((int)snr) + " dB"); }
    }

    printf("Garbled batches\n");
    {
        // 10 transmissions: one good batch with a page, then a batch of random words (heavy fading) between two good
        // sync words, then idle. Correcting 2 errors accepts ~26% of random words, half of them "addresses".
        std::vector<std::vector<uint8_t>> txs;
        std::uniform_int_distribution<uint32_t> any32;
        for (int t = 0; t < 10; t++) {
            auto bits = transmission({ { (uint32_t)(5000 + t * 8), 0, 2 } });
            for (int b = 0; b < 2; b++) {
                for (int j = 31; j >= 0; j--) { bits.push_back((SYNC >> j) & 1); }
                for (int k = 0; k < 16; k++) {
                    uint32_t w = b == 0 ? any32(rng) : IDLE;
                    for (int j = 31; j >= 0; j--) { bits.push_back((w >> j) & 1); }
                }
            }
            txs.push_back(bits);
        }
        auto x = modulate(txs, 1200, fs, 4500, 0, 20);
        Receiver rx(fs);
        int right = 0, junk = 0;
        rx.onPage = [&](const Page& p) { (p.capcode >= 5000 && p.capcode < 5080 && p.messageWords == 2 ? right : junk)++; };
        rx.process(x.data(), x.size());
        check(right == 10 && junk == 0, "10 real pages, " + std::to_string(junk) + " junk pages from the garbled batches (" +
                                            std::to_string(rx.stats().badBatches) + " batches skipped)");
    }

    printf("Noise only\n");
    {
        std::normal_distribution<float> g(0, 1);
        std::vector<std::complex<float>> x((size_t)(fs * 120));
        for (auto& v : x) { v = std::complex<float>(g(rng), g(rng)); }
        Receiver rx(fs);
        int pages = 0;
        rx.onPage = [&](const Page&) { pages++; };
        rx.process(x.data(), x.size());
        check(pages == 0, "120 s of noise: no pages (" + std::to_string(rx.stats().transmissions) + " false syncs survived the preamble check)");
    }

    printf(failures ? "%d FAILED\n" : "All checks passed\n", failures);
    return failures ? 1 : 0;
}
