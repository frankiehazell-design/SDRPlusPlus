// Standalone tests for the VDL Mode 2 decoder (no SDR++ needed).
// Build (VS x64 prompt, in decoder_modules/vdl2_decoder):
//   cl /std:c++17 /O2 /EHsc /Isrc /I..\acars_decoder\src test\vdl2_test.cpp src\vdl2\vdl2.cpp ..\acars_decoder\src\acars\message.cpp
// vdl2_test --wav <folder> writes a 105 kS/s IQ recording of 136.975 MHz with some bursts.
#include "vdl2/vdl2.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <string>

using namespace vdl2;
static int failures = 0;
static std::mt19937 rng(11);

static void check(bool ok, const std::string& what) {
    printf("  %s %s\n", ok ? "ok  " : "FAIL", what.c_str());
    if (!ok) { failures++; }
}

// Es/N0 in dB, signal normalised to unit power
static void addNoise(std::vector<cf>& x, double esn0) {
    double p = 0;
    size_t cnt = 0;
    for (auto& v : x) {
        if (std::norm(v) > 1e-6) {
            p += std::norm(v);
            cnt++;
        }
    }
    float g = (float)(1.0 / sqrt(p / std::max<size_t>(cnt, 1)));
    for (auto& v : x) { v *= g; }
    double var = SPS / pow(10.0, esn0 / 10.0);
    std::normal_distribution<float> n(0.0f, (float)sqrt(var / 2));
    for (auto& v : x) { v += cf(n(rng), n(rng)); }
}

static std::vector<Frame> run(const std::vector<cf>& iq, Receiver* stats = nullptr) {
    Receiver r;
    std::vector<Frame> got;
    r.onFrame = [&](const Frame& f) { got.push_back(f); };
    for (size_t i = 0; i < iq.size(); i += 4096) { r.process(&iq[i], (int)std::min<size_t>(4096, iq.size() - i)); }
    if (stats) { *stats = r; }
    return got;
}

// A downlink ACARS position report, an uplink reply, and a ground station's XID with a longer body
static std::vector<std::vector<uint8_t>> sampleBurst(int n) {
    std::vector<std::vector<uint8_t>> f;
    f.push_back(makeAvlc(0x4CA9F2, ADDR_AIRCRAFT, 0x10A3C1, ADDR_GS_DEL, false, false, 0x22,
                         makeAcarsInfo('2', "EI-DVM", "H1", '3', "M25ARYR4ZT#DFBA320,EIDVM,LSZH,EIDW,512,1032,FL370")));
    if (n > 1) {
        f.push_back(makeAvlc(0x10A3C1, ADDR_GS_DEL, 0x4CA9F2, ADDR_AIRCRAFT, false, true, 0x44,
                             makeAcarsInfo('2', "EI-DVM", "_d", 'A', "")));
    }
    if (n > 2) {
        std::vector<uint8_t> xid(300);
        for (size_t i = 0; i < xid.size(); i++) { xid[i] = (uint8_t)(i * 37 + 11); }
        f.push_back(makeAvlc(0x10A3C1, ADDR_GS_DEL, 0xFFFFFF, ADDR_ALL, false, false, 0xAF, xid));
    }
    return f;
}

int main(int argc, char** argv) {
    if (argc == 3 && strcmp(argv[1], "--wav") == 0) {
        std::vector<cf> all((size_t)(0.2 * FS), 0);
        for (int k = 0; k < 6; k++) {
            auto b = modulate(sampleBurst(1 + k % 3), 700.0 - 300.0 * k, 20.0);
            all.insert(all.end(), b.begin(), b.end());
            all.insert(all.end(), (size_t)(0.4 * FS), cf(0, 0));
        }
        // Scale the bursts to unit power and add noise at 22 dB Es/N0
        addNoise(all, 22);
        std::string path = std::string(argv[2]) + "/vdl2_test_136975000Hz.wav";
        FILE* f = fopen(path.c_str(), "wb");
        if (!f) { return 1; }
        uint32_t sr = (uint32_t)FS, dataBytes = (uint32_t)(all.size() * 4);
        auto u32 = [&](uint32_t v) { fwrite(&v, 4, 1, f); };
        auto u16 = [&](uint16_t v) { fwrite(&v, 2, 1, f); };
        fwrite("RIFF", 1, 4, f); u32(36 + dataBytes); fwrite("WAVE", 1, 4, f);
        fwrite("fmt ", 1, 4, f); u32(16); u16(1); u16(2); u32(sr); u32(sr * 4); u16(4); u16(16);
        fwrite("data", 1, 4, f); u32(dataBytes);
        for (const auto& v : all) {
            int16_t s[2] = { (int16_t)std::clamp(v.real() * 6000.0f, -32767.0f, 32767.0f), (int16_t)std::clamp(v.imag() * 6000.0f, -32767.0f, 32767.0f) };
            fwrite(s, 2, 2, f);
        }
        fclose(f);
        printf("wrote %s (%.1f s)\n", path.c_str(), all.size() / FS);
        return 0;
    }

    printf("Building blocks\n");
    check(rs::fieldOk(), "GF(256) polynomial 0x187 is primitive");
    {
        std::uniform_int_distribution<int> byte(0, 255), posD(0, 254);
        int good = 0, trials = 200;
        for (int t = 0; t < trials; t++) {
            uint8_t blk[255];
            for (int i = 0; i < 249; i++) { blk[i] = (uint8_t)byte(rng); }
            rs::encode(blk, blk + 249);
            uint8_t ref[255];
            memcpy(ref, blk, 255);
            int nerr = t % 4;   // 0..3 errors
            for (int e = 0; e < nerr; e++) { blk[posD(rng)] ^= (uint8_t)(1 + byte(rng) % 255); }
            int r = rs::decode(blk);
            if (r >= 0 && memcmp(blk, ref, 255) == 0) { good++; }
        }
        check(good == trials, "RS(255,249): up to 3 byte errors corrected (" + std::to_string(good) + "/" + std::to_string(trials) + ")");
        // Short block, 4 parity bytes sent: 2 erasures + 1 error
        good = 0;
        for (int t = 0; t < 100; t++) {
            uint8_t blk[255] = { 0 };
            for (int i = 0; i < 50; i++) { blk[i] = (uint8_t)byte(rng); }
            rs::encode(blk, blk + 249);
            uint8_t ref[255];
            memcpy(ref, blk, 255);
            blk[253] = blk[254] = 0;   // not sent
            blk[t % 50] ^= 0x5A;
            int r = rs::decode(blk, { 253, 254 });
            if (r >= 0 && memcmp(blk, ref, 255) == 0) { good++; }
        }
        check(good == 100, "Shortened block (4 of 6 parity sent): erasures + 1 error fixed (" + std::to_string(good) + "/100)");
    }
    {
        bool ok = true;
        for (uint32_t len : { 104u, 777u, 4000u, 8000u }) {   // over 8191 bits is refused once a bit was corrected
            uint32_t w = headerEncode(len), got = 0;
            int c = 0;
            ok = ok && headerDecode(w, got, c) && got == len && c == 0;
            for (int b = 0; b < 22; b++) {   // every single-bit error outside the reserved bits
                ok = ok && headerDecode(w ^ (1u << b), got, c) && got == len && c == 1;
            }
        }
        check(ok, "Header: length round trip and every single-bit error corrected");
    }
    {
        auto fr = makeAvlc(0xABCDEF, ADDR_AIRCRAFT, 0x123456, ADDR_GS_DEL, true, false, 0x03, { 1, 2, 3 });
        Frame f;
        bool ok = parseAvlc(fr, f) && f.src == 0xABCDEF && f.srcType == ADDR_AIRCRAFT && f.dst == 0x123456 && f.dstType == ADDR_GS_DEL && f.onGround &&
                  f.control == "UI" && f.info.size() == 3;
        fr[5] ^= 0x10;
        check(ok && !parseAvlc(fr, f), "AVLC addresses, control and FCS (corrupted frame rejected)");
    }

    printf("Bursts\n");
    {
        auto got = run(modulate(sampleBurst(1)));
        bool ok = got.size() == 1 && got[0].isAcars && got[0].acarsCrcOk && got[0].src == 0x4CA9F2 && got[0].acars.registration == "EI-DVM" &&
                  got[0].acars.label == "H1" && got[0].acars.msgNo == "M25A" && got[0].acars.flightId == "RYR4ZT" && got[0].acars.text == "#DFBA320,EIDVM,LSZH,EIDW,512,1032,FL370";
        check(ok, "Clean ACARS downlink: " + (got.empty() ? std::string("(nothing)") : describe(got[0])));
        if (!got.empty()) { printf("       msgNo '%s' flight '%s'\n", got[0].acars.msgNo.c_str(), got[0].acars.flightId.c_str()); }
    }
    {
        auto iq = modulate(sampleBurst(3), 1200.0, 60.0);
        addNoise(iq, 22);
        auto got = run(iq);
        bool ok = got.size() == 3 && got[0].isAcars && !got[1].acars.downlink && got[2].control == "XID" && got[2].info.size() == 300;
        check(ok, "3 frames in one burst (2 RS blocks), +1200 Hz, +60 ppm, 22 dB: " + std::to_string(got.size()) + " frames" +
                      (got.empty() ? "" : ", offset " + std::to_string((int)got[0].freqOffsetHz) + " Hz, RS fixed " + std::to_string(got[0].rsFixed)));
        for (auto& f : got) { printf("       %s\n", describe(f).c_str()); }
    }
    {
        auto iq = modulate(sampleBurst(3), -2500.0, -100.0);
        addNoise(iq, 22);
        auto got = run(iq);
        check(got.size() == 3, "-2500 Hz, -100 ppm: " + std::to_string(got.size()) + " of 3 frames");
    }

    printf("Sensitivity (bursts of 3 frames, 30 bursts, frequency and clock offsets)\n");
    for (double esn0 : { 24.0, 22.0, 20.0, 18.0, 16.0 }) {
        int got = 0, junk = 0;
        for (int k = 0; k < 30; k++) {
            auto iq = modulate(sampleBurst(3), (k % 7 - 3) * 400.0, (k % 5 - 2) * 30.0);
            addNoise(iq, esn0);
            for (auto& f : run(iq)) {
                if (f.src == 0x4CA9F2 || f.src == 0x10A3C1) { got++; }
                else { junk++; }
            }
        }
        printf("    Es/N0 %4.0f dB: %3d/90 frames (%.0f%%), %d junk\n", esn0, got, got * 100.0 / 90, junk);
        if (esn0 >= 22.0 && got < 88) { failures++; }   // differential 8PSK needs about 20 dB for clean bursts
        if (junk) { failures++; }
    }

    printf("Noise only\n");
    {
        std::vector<cf> iq((size_t)(20 * FS), cf(0, 0));
        std::normal_distribution<float> n(0.0f, 0.1f);
        for (auto& v : iq) { v = cf(n(rng), n(rng)); }
        Receiver st;
        auto got = run(iq, &st);
        check(got.empty(), "20 s of noise: no frames (sync attempts " + std::to_string(st.bursts) + ", bad headers " + std::to_string(st.badHeaders) + ")");
    }

    if (failures) {
        printf("\n%d check(s) FAILED\n", failures);
        return 1;
    }
    printf("\nAll checks passed\n");
    return 0;
}
