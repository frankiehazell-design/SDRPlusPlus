// Standalone tests for the VHF DSC decoder (no SDR++ needed).
// Build (VS x64 prompt, in decoder_modules/dsc_decoder):
//   cl /std:c++17 /O2 /EHsc /Isrc test\dsc_test.cpp src\dsc\dsc.cpp
// dsc_test --wav <folder> writes a 24 kS/s IQ recording of channel 70 with several calls.
#include "dsc/dsc.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <string>

using namespace dsc;
static int failures = 0;
static std::mt19937 rng(7);

static void check(bool ok, const std::string& what) {
    printf("  %s %s\n", ok ? "ok  " : "FAIL", what.c_str());
    if (!ok) { failures++; }
}

static void addNoise(std::vector<cf>& x, double cnrDb) {
    double nPow = 1.0 / pow(10.0, cnrDb / 10.0) * (IQ_RATE / 16000.0);   // CNR in a 16 kHz channel
    std::normal_distribution<float> g(0.0f, (float)sqrt(nPow / 2));
    for (auto& v : x) { v += cf(g(rng), g(rng)); }
}

struct TestCall {
    const char* name;
    std::vector<int> msg;
    Call want;
};

static std::vector<TestCall> calls() {
    std::vector<TestCall> t;
    {
        TestCall c{ "Individual routine, ch 72" };
        c.msg = buildCall(120, "235012345", 100, "232001234", { 100, 126, 90, 0, 72, 126, 126, 126 }, 117);
        c.want.format = 120; c.want.to = "235012345"; c.want.from = "232001234"; c.want.category = 100; c.want.tc1 = 100; c.want.tc2 = 126;
        c.want.channel = "ch 72"; c.want.eos = 117;
        t.push_back(c);
    }
    {
        TestCall c{ "All ships safety from a coast station, ch 16" };
        c.msg = buildCall(116, "", 108, "002320014", { 100, 126, 90, 0, 16, 126, 126, 126 }, 127);
        c.want.format = 116; c.want.to = "all ships"; c.want.from = "002320014"; c.want.category = 108; c.want.tc1 = 100; c.want.tc2 = 126;
        c.want.channel = "ch 16"; c.want.eos = 127;
        t.push_back(c);
    }
    {
        TestCall c{ "Distress: sinking at 51 23N 001 05W, 14:32 UTC" };
        c.msg = buildCall(112, "", 0, "235099999", { 105, 15, 12, 30, 1, 5, 14, 32, 100 }, 127);
        c.want.format = 112; c.want.from = "235099999"; c.want.nature = 105; c.want.position = "51 23N 001 05W"; c.want.utc = "1432";
        c.want.tc1 = 100; c.want.eos = 127;
        t.push_back(c);
    }
    {
        TestCall c{ "Distress acknowledgement (coast to all ships)" };
        c.msg = buildCall(116, "", 112, "002320014", { 110, 23, 50, 99, 99, 90, 105, 15, 12, 30, 1, 5, 14, 32, 100 }, 127);
        c.want.format = 116; c.want.from = "002320014"; c.want.category = 112; c.want.tc1 = 110; c.want.distressId = "235099999";
        c.want.nature = 105; c.want.position = "51 23N 001 05W"; c.want.utc = "1432"; c.want.eos = 127;
        t.push_back(c);
    }
    {
        TestCall c{ "Group call, urgency" };
        c.msg = buildCall(114, "023200000", 110, "232001234", { 100, 126, 126, 126, 126, 126, 126, 126 }, 127);
        c.want.format = 114; c.want.to = "023200000"; c.want.from = "232001234"; c.want.category = 110; c.want.tc1 = 100; c.want.tc2 = 126;
        c.want.eos = 127;
        t.push_back(c);
    }
    return t;
}

static bool same(const Call& a, const Call& w) {
    return a.format == w.format && (w.to.empty() || a.to == w.to) && a.from == w.from && (w.category < 0 || a.category == w.category) &&
           a.tc1 == w.tc1 && (w.tc2 < 0 || a.tc2 == w.tc2) && a.channel == w.channel && a.nature == w.nature && a.position == w.position &&
           a.utc == w.utc && a.distressId == w.distressId && a.eos == w.eos && a.eccOk;
}

static std::string describe(const Call& c) {
    std::string s = formatName(c.format) + " " + categoryName(c.category) + " from " + c.from + " to " + c.to;
    if (!c.distressId.empty()) { s += ", in distress " + c.distressId; }
    if (c.nature >= 0) { s += ", " + natureName(c.nature); }
    if (!c.position.empty()) { s += ", " + c.position; }
    if (!c.utc.empty()) { s += " at " + c.utc; }
    if (c.tc1 >= 0) { s += ", " + telecommandName(c.tc1); }
    if (!c.channel.empty()) { s += ", " + c.channel; }
    s += ", " + eosName(c.eos) + (c.eccOk ? ", ECC ok" : ", ECC BAD");
    return s;
}

static std::vector<Call> run(const std::vector<cf>& iq) {
    Receiver r;
    std::vector<Call> got;
    r.onCall = [&](const Call& c) { got.push_back(c); };
    for (size_t i = 0; i < iq.size(); i += 1000) { r.process(&iq[i], (int)std::min<size_t>(1000, iq.size() - i)); }
    return got;
}

int main(int argc, char** argv) {
    auto tc = calls();
    if (argc == 3 && strcmp(argv[1], "--wav") == 0) {
        std::vector<cf> all;
        for (auto& c : tc) {
            auto x = modulate(c.msg);
            all.insert(all.end(), x.begin(), x.end());
            all.insert(all.end(), (size_t)(1.5 * IQ_RATE), cf(1, 0));
        }
        addNoise(all, 18);
        std::string path = std::string(argv[2]) + "/dsc_test_156525000Hz.wav";
        FILE* f = fopen(path.c_str(), "wb");
        if (!f) { return 1; }
        uint32_t sr = (uint32_t)IQ_RATE, dataBytes = (uint32_t)(all.size() * 4);
        auto u32 = [&](uint32_t v) { fwrite(&v, 4, 1, f); };
        auto u16 = [&](uint16_t v) { fwrite(&v, 2, 1, f); };
        fwrite("RIFF", 1, 4, f); u32(36 + dataBytes); fwrite("WAVE", 1, 4, f);
        fwrite("fmt ", 1, 4, f); u32(16); u16(1); u16(2); u32(sr); u32(sr * 4); u16(4); u16(16);
        fwrite("data", 1, 4, f); u32(dataBytes);
        for (const auto& v : all) {
            int16_t s[2] = { (int16_t)std::clamp(v.real() * 12000.0f, -32767.0f, 32767.0f), (int16_t)std::clamp(v.imag() * 12000.0f, -32767.0f, 32767.0f) };
            fwrite(s, 2, 2, f);
        }
        fclose(f);
        printf("wrote %s (%.0f s)\n", path.c_str(), all.size() / IQ_RATE);
        return 0;
    }

    printf("Character code\n");
    bool ok = true;
    int valid = 0;
    for (int s = 0; s < 128; s++) { ok = ok && decodeChar(encodeChar(s)) == s; }
    for (int w = 0; w < 1024; w++) { valid += decodeChar(w) >= 0; }
    // Spot checks against ITU-R M.493 Table A1-1 (B = 0, Y = 1, bit 1 first): 0 = BBBBBBBYYY, 125 = YBYYYYYBBY
    auto bitsOf = [](int w) {
        std::string s;
        for (int i = 0; i < 10; i++) { s += ((w >> i) & 1) ? 'Y' : 'B'; }
        return s;
    };
    ok = ok && bitsOf(encodeChar(0)) == "BBBBBBBYYY" && bitsOf(encodeChar(125)) == "YBYYYYYBBY" && bitsOf(encodeChar(127)) == "YYYYYYYBBB";
    check(ok && valid == 128, "128 valid words, round trip, matches the ITU table (" + bitsOf(encodeChar(125)) + " for 125)");

    printf("Calls (clean, 20 dB)\n");
    for (auto& c : tc) {
        auto iq = modulate(c.msg);
        addNoise(iq, 20);
        auto got = run(iq);
        check(got.size() == 1 && same(got[0], c.want), std::string(c.name) + ": " + (got.empty() ? "(nothing)" : describe(got[0])));
    }

    printf("Clock error and time diversity\n");
    {
        auto iq = modulate(tc[0].msg, 100);
        addNoise(iq, 20);
        auto got = run(iq);
        check(got.size() == 1 && same(got[0], tc[0].want), "+100 ppm bit rate: " + (got.empty() ? std::string("(nothing)") : describe(got[0])));
        // Wipe out about 25 ms (3 characters' worth) in the middle: only the RX/DX repeats can save it
        auto iq2 = modulate(tc[2].msg);
        size_t mid = iq2.size() / 2;
        std::normal_distribution<float> g(0.0f, 2.0f);
        for (size_t i = mid; i < mid + (size_t)(0.025 * IQ_RATE); i++) { iq2[i] = cf(g(rng), g(rng)); }
        got = run(iq2);
        check(got.size() == 1 && same(got[0], tc[2].want) && got[0].correctedByRepeat > 0,
              "25 ms burst of noise: " + (got.empty() ? std::string("(nothing)") : describe(got[0]) + ", " + std::to_string(got[0].correctedByRepeat) + " characters from the repeat"));
    }

    printf("EOS codes inside the message\n");
    {
        // Telecommand 2 = 122 (the same value as the 'acknowledgement' EOS): the call must not end there
        TestCall c{ "tc2 = 122" };
        c.msg = buildCall(120, "235012345", 100, "232001234", { 100, 122, 90, 0, 72, 126, 126, 126 }, 117);
        c.want.format = 120; c.want.to = "235012345"; c.want.from = "232001234"; c.want.category = 100; c.want.tc1 = 100; c.want.tc2 = 122;
        c.want.channel = "ch 72"; c.want.eos = 117;
        auto iq = modulate(c.msg);
        addNoise(iq, 20);
        auto got = run(iq);
        check(got.size() == 1 && same(got[0], c.want), "telecommand 122 is data, call runs to its real end: " + (got.empty() ? std::string("(nothing)") : describe(got[0])));
        // A call whose trailing EOS repeats are lost still comes out (when the signal ends)
        auto m = c.msg;
        auto iq2 = modulate(m);
        size_t cut = iq2.size() - (size_t)(0.15 * IQ_RATE) - (size_t)(2 * 20 * 20);   // drop the last two DX/RX character pairs
        std::normal_distribution<float> g(0.0f, 2.0f);
        for (size_t i = cut; i < iq2.size(); i++) { iq2[i] = cf(g(rng), g(rng)); }
        iq2.insert(iq2.end(), (size_t)(0.5 * IQ_RATE), cf(0, 0));
        addNoise(iq2, 20);
        got = run(iq2);
        check(got.size() == 1 && same(got[0], c.want), "EOS repeats lost: " + (got.empty() ? std::string("(nothing)") : describe(got[0])));
    }

    printf("Format specifier copies\n");
    {
        Call call;
        auto d = tc[2].msg;   // distress
        d[1] = -1;
        bool rejDistress = !parseCall(d, call);
        auto a = tc[1].msg;   // all ships
        a[0] = -1;
        bool rejAll = !parseCall(a, call);
        auto i = tc[0].msg;   // individual
        i[1] = -1;
        bool accInd = parseCall(i, call) && call.eccOk;
        auto x = tc[0].msg;
        x[1] = 116;
        bool rejMismatch = !parseCall(x, call);
        check(rejDistress && rejAll, "distress / all-ships call with one format specifier copy refused");
        check(accInd, "individual call with one format specifier copy accepted");
        check(rejMismatch, "two different format specifiers refused");
    }

    printf("Sensitivity (calls decoded of 20)\n");
    for (double cnr : { 12.0, 9.0, 6.0 }) {
        int good = 0, wrong = 0;
        for (int k = 0; k < 20; k++) {
            auto& c = tc[k % tc.size()];
            auto iq = modulate(c.msg, (k % 3 - 1) * 50.0);
            addNoise(iq, cnr);
            for (auto& g : run(iq)) {
                if (same(g, c.want)) { good++; }
                else if (g.eccOk) {
                    wrong++;
                    printf("      wrong: %s\n      want:  %s\n", describe(g).c_str(), describe(c.want).c_str());
                }
            }
        }
        printf("    %4.0f dB: %2d/20 decoded, %d wrong with a good ECC\n", cnr, good, wrong);
        if (cnr >= 12.0 && good < 19) { failures++; }
        if (wrong) { failures++; }
    }

    printf("Noise only\n");
    {
        std::vector<cf> iq((size_t)(60 * IQ_RATE), cf(1, 0));
        addNoise(iq, 0);
        check(run(iq).empty(), "60 s of noise: no calls");
    }

    if (failures) {
        printf("\n%d check(s) FAILED\n", failures);
        return 1;
    }
    printf("\nAll checks passed\n");
    return 0;
}
