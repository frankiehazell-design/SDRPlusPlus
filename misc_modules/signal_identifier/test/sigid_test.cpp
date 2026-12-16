// Standalone tests for the signal identifier core (no SDR++ needed).
// Build (from a VS x64 developer prompt, in misc_modules/signal_identifier):
//   cl /std:c++17 /O2 /EHsc /Isrc test\sigid_test.cpp src\sigid\*.cpp
#include "sigid/sigid.h"
#include "sigid/bandmap.h"
#include "sigid/marks.h"
#include "sigid/labels.h"
#include "sigid/autorec.h"
#include "sigid/tetracell.h"
#include <filesystem>
#include <cstdio>
#include <functional>
#include <random>
#include <string>


static int failures = 0;
#include "synth.h"

struct Expect {
    double freq;
    std::string label;
};

static void printSignals(Analyzer& a) {
    for (const auto& s : a.signals()) {
        printf("    %10.4f MHz  bw %7.1f kHz  snr %5.1f  %-24s %-34s conf %.2f | cv %.2f/%.2f car %.2f rs %7.1f (%4.1f dB %s) lv %d pi4 %+.2f acars %d pilot %d\n",
               s.freqHz / 1e6, s.bandwidthHz / 1e3, s.snrDb, s.cls.label.c_str(), s.cls.details.c_str(), s.cls.confidence,
               s.feat.envelopeCv, s.feat.envelopeCvNoise, s.feat.carrierRatio, s.feat.symbolRate, s.feat.symbolLineDb,
               s.feat.symbolLineFromEnvelope ? "env" : "fm", s.feat.fskLevels, s.feat.pi4Metric, s.feat.acarsTones, s.feat.stereoPilot);
    }
}

static void runScene(const char* name, double center, const std::function<void(Scene&)>& build,
                     const std::vector<Expect>& expect, int passes = 3) {
    printf("%s\n", name);
    Analyzer an;
    for (int p = 0; p < passes; p++) {
        Scene s(center);
        build(s);
        s.noise(0.01);
        an.analyze(s.x.data(), s.x.size(), s.fs, s.center);
    }
    printSignals(an);
    auto sigs = an.signals();
    for (const auto& e : expect) {
        const TrackedSignal* best = nullptr;
        for (const auto& s : sigs) {
            if (!best || std::abs(s.freqHz - e.freq) < std::abs(best->freqHz - e.freq)) { best = &s; }
        }
        bool ok = best && std::abs(best->freqHz - e.freq) < 5000.0 && best->cls.label == e.label;
        printf("  %s %.4f MHz: expected %-22s got %s\n", ok ? "ok  " : "FAIL", e.freq / 1e6, e.label.c_str(),
               best ? best->cls.label.c_str() : "(nothing)");
        if (!ok) { failures++; }
    }
}

// Write a 16-bit stereo IQ WAV that SDR++'s File Source can play
static bool writeWav(const std::string& path, const Scene& s) {
    FILE* f = fopen(path.c_str(), "wb");
    if (!f) { return false; }
    uint32_t sr = (uint32_t)s.fs;
    uint32_t dataBytes = (uint32_t)(s.x.size() * 4);
    auto u32 = [&](uint32_t v) { fwrite(&v, 4, 1, f); };
    auto u16 = [&](uint16_t v) { fwrite(&v, 2, 1, f); };
    fwrite("RIFF", 1, 4, f); u32(36 + dataBytes); fwrite("WAVE", 1, 4, f);
    fwrite("fmt ", 1, 4, f); u32(16); u16(1); u16(2); u32(sr); u32(sr * 4); u16(4); u16(16);
    fwrite("data", 1, 4, f); u32(dataBytes);
    std::vector<int16_t> buf;
    buf.reserve(s.x.size() * 2);
    for (const auto& v : s.x) {
        buf.push_back((int16_t)std::clamp(v.real() * 60000.0f, -32767.0f, 32767.0f));
        buf.push_back((int16_t)std::clamp(v.imag() * 60000.0f, -32767.0f, 32767.0f));
    }
    fwrite(buf.data(), 2, buf.size(), f);
    fclose(f);
    return true;
}

int main(int argc, char** argv) {
    {
        sigid::LabelLayout layout;
        sigid::Classification ism, unknown, other;
        ism.label = "ISM device (433/868 MHz)";
        ism.decoder = "ism_decoder";
        unknown.label = "Signal";
        other.label = "NFM";
        bool ok = !layout.place(100,0,80,16,unknown) && layout.place(100,0,100,16,ism);
        for (int i = 0; i < 40; ++i) {
            ok &= !layout.place(100+i, (i%2)*18,100,16,ism);
        }
        ok &= layout.place(110,18,50,16,other) && layout.place(360,0,100,16,ism)
            && layout.place(100,80,100,16,ism);
        printf("  %s dense ISM labels and separate bursts\n",ok ? "ok  " : "FAIL");
        if (!ok) { failures++; }
    }
    // sigid_test --wav <folder>: write a UHF test scene for SDR++'s File Source
    if (argc == 3 && std::string(argv[1]) == "--wav") {
        Scene s(390.0e6, 2.0);
        addTetra(s, 390.2125e6, 0.05);
        addDmr(s, 389.600e6, 0.05);
        addPocsag(s, 390.600e6, 0.05);
        addNfmVoice(s, 389.900e6, 0.04);
        s.noise(0.01);
        std::string path = std::string(argv[2]) + "/sigid_uhf_scene_390000000Hz.wav";
        bool ok = writeWav(path, s);
        printf("%s %s\n", ok ? "wrote" : "could not write", path.c_str());
        return ok ? 0 : 1;
    }

    // sigid_test --wav-tetra <folder>: 8 s at 382.5 MHz with signals that come and go, for the waterfall boxes
    if (argc == 3 && std::string(argv[1]) == "--wav-tetra") {
        Scene s(382.5e6, 8.0);
        auto during = [&](double t0, double t1, const std::function<void(Scene&)>& make) {
            Scene t(s.center, s.dur);
            make(t);
            for (size_t i = (size_t)(t0 * s.fs); i < (size_t)(t1 * s.fs) && i < s.x.size(); i++) { s.x[i] += t.x[i]; }
        };
        addTetra(s, 382.0125e6, 0.05);   // base station, on all the time
        during(1.0, 5.5, [](Scene& t) { addGated(t, 231 / 18000.0, 0.056667, [](Scene& u) { addTetra(u, 382.4125e6, 0.06); }); });
        during(3.0, 6.5, [](Scene& t) { addNfmVoice(t, 382.9e6, 0.04); });
        s.noise(0.01);
        std::string path = std::string(argv[2]) + "/sigid_tetra_scene_382500000Hz.wav";
        bool ok = writeWav(path, s);
        printf("%s %s\n", ok ? "wrote" : "could not write", path.c_str());
        return ok ? 0 : 1;
    }

    runScene("Airband scene (131 MHz)", 131.0e6, [](Scene& s) {
        addAcars(s, 131.525e6, 0.05);
        addAmVoice(s, 130.500e6, 0.05);
        addCarrier(s, 131.300e6, 0.03);
        addNfmVoice(s, 130.800e6, 0.04);
    }, { { 131.525e6, "ACARS" }, { 130.500e6, "AM voice" }, { 131.300e6, "Carrier / CW" }, { 130.800e6, "NFM voice" } });

    runScene("UHF scene (390 MHz)", 390.0e6, [](Scene& s) {
        addTetra(s, 390.2125e6, 0.05);
        addDmr(s, 389.600e6, 0.05);
        addPocsag(s, 390.600e6, 0.05);
        addNfmVoice(s, 389.900e6, 0.04);
    }, { { 390.2125e6, "TETRA" }, { 389.600e6, "DMR / P25" }, { 390.600e6, "POCSAG pager" }, { 389.900e6, "NFM voice" } });

    runScene("LoRa (868 MHz)", 868.3e6, [](Scene& s) {
        addLora(s, 868.1e6, 0.05, 7, 125000);
        addLora(s, 868.5e6, 0.05, 9, 125000);
        addLora(s, 868.8e6, 0.03, 8, 250000, true);
    }, { { 868.1e6, "LoRa" }, { 868.5e6, "LoRa" }, { 868.8e6, "LoRa" } });
    {
        // Spreading factor and bandwidth from the sweep rate
        Analyzer an;
        for (int p = 0; p < 3; p++) {
            Scene s(868.3e6);
            addLora(s, 868.1e6, 0.05, 7, 125000);
            addLora(s, 868.5e6, 0.05, 10, 125000);
            s.noise(0.01);
            an.analyze(s.x.data(), s.x.size(), s.fs, s.center);
        }
        int ok = 0;
        for (const auto& sg : an.signals()) {
            if (std::abs(sg.freqHz - 868.1e6) < 20e3 && sg.cls.details.find("SF7, 125") != std::string::npos) { ok++; }
            if (std::abs(sg.freqHz - 868.5e6) < 20e3 && sg.cls.details.find("SF10, 125") != std::string::npos) { ok++; }
        }
        printf("  %s LoRa spreading factor and bandwidth read from the chirps (SF7 and SF10, 125 kHz)\n", ok == 2 ? "ok  " : "FAIL");
        if (ok != 2) { failures++; }
    }

    // Broadband impulses (electrical interference) every 5 ms must not turn into dozens of narrow "signals"
    {
        Analyzer an;
        for (int p = 0; p < 8; p++) {
            Scene s(383.5e6, 0.25);
            addNfmVoice(s, 383.2e6, 0.04);
            s.noise(0.01);
            for (size_t i = 0; i < s.x.size(); i++) {
                double t = i / s.fs;
                if (std::fmod(t + p * 0.0013, 0.005) < 0.0015 && std::fmod(t, 0.02) < 0.012) {
                    s.x[i] += cf((float)(0.15 * gauss()), (float)(0.15 * gauss()));
                }
            }
            an.analyze(s.x.data(), s.x.size(), s.fs, s.center);
        }
        int others = 0;
        bool voice = false;
        for (const auto& sg : an.signals()) {
            if (std::abs(sg.freqHz - 383.2e6) < 5e3) { voice = sg.cls.label == "NFM voice"; }
            else if (sg.timesSeen >= 2) { others++; }
        }
        printf("  %s broadband impulses: the NFM signal is still found and %d other signals were reported more than once\n",
               voice && others == 0 ? "ok  " : "FAIL", others);
        if (!(voice && others == 0)) { failures++; }
    }

    // A short real burst wider than 1/12 of the span is a signal, not an impulse: a 250 kHz LoRa packet
    // (12.5% of a 2 MHz span) on for 80 ms of each 250 ms pass
    {
        Analyzer an;
        for (int p = 0; p < 6; p++) {
            Scene s(868.0e6, 0.25), lora(868.0e6, 0.25);
            addLora(lora, 868.3e6, 0.05, 7, 250e3);
            double t0 = 0.05 + 0.02 * p;
            for (size_t i = 0; i < s.x.size(); i++) {
                double t = i / s.fs;
                if (t > t0 && t < t0 + 0.08) { s.x[i] += lora.x[i]; }
            }
            s.noise(0.01);
            an.analyze(s.x.data(), s.x.size(), s.fs, s.center);
        }
        std::string got = "(nothing)";
        for (const auto& sg : an.signals()) {
            if (std::abs(sg.freqHz - 868.3e6) < 40e3) { got = sg.cls.label; }
        }
        bool ok = got == "LoRa";
        printf("  %s 80 ms LoRa packet, 250 kHz wide in a 2 MHz span: %s (kept, not dropped as an impulse)\n", ok ? "ok  " : "FAIL", got.c_str());
        if (!ok) { failures++; }
    }

    // Digital voice systems named by their frame sync words (each in its own scene, 0.5 s)
    {
        struct Case {
            const char* want;
            double rate;
            const char* sync;
            int frame;
            double dev;
        };
        const Case cases[] = {
            { "DMR", 4800, "755FD7DF75F7", 144, 1944 },              // base station voice sync, every 30 ms
            { "P25 Phase 1", 4800, "5575F5FF77FF", 864, 1800 },      // frame sync at the start of each 180 ms LDU
            { "System Fusion (YSF)", 4800, "D471C9634D", 480, 2100 }, // every 100 ms frame
            { "NXDN48", 2400, "CDF59", 192, 1050 },                  // every 80 ms frame
            { "dPMR", 2400, "5FF77D", 192, 1050 },                   // FS2 every 80 ms
        };
        for (const auto& cs : cases) {
            Analyzer an;
            for (int p = 0; p < 3; p++) {
                Scene s(446.0e6, 0.5);
                addVoice4fsk(s, 446.1e6, 0.05, cs.rate, cs.sync, cs.frame, cs.dev);
                s.noise(0.01);
                an.analyze(s.x.data(), s.x.size(), s.fs, s.center);
            }
            std::string got = "(nothing)";
            for (const auto& sg : an.signals()) {
                if (std::abs(sg.freqHz - 446.1e6) < 5e3) { got = sg.cls.label + " (" + sg.cls.details.substr(0, 40) + ")"; }
            }
            bool ok = got.rfind(cs.want, 0) == 0;
            printf("  %s %s sync word: %s\n", ok ? "ok  " : "FAIL", cs.want, got.c_str());
            if (!ok) { failures++; }
        }
        {
            Analyzer an;
            for (int p = 0; p < 3; p++) {
                Scene s(145.0e6, 0.5);
                addDstar(s, 145.1e6, 0.05);
                s.noise(0.01);
                an.analyze(s.x.data(), s.x.size(), s.fs, s.center);
            }
            std::string got = "(nothing)";
            for (const auto& sg : an.signals()) {
                if (std::abs(sg.freqHz - 145.1e6) < 5e3) { got = sg.cls.label + " (" + sg.cls.details.substr(0, 40) + ")"; }
            }
            bool ok = got.rfind("D-STAR", 0) == 0;
            printf("  %s D-STAR sync word: %s\n", ok ? "ok  " : "FAIL", got.c_str());
            if (!ok) { failures++; }
        }
        // Without a sync word (random 4FSK) the label stays the rate-based one, and no scene elsewhere gets a sync label
        Analyzer an;
        for (int p = 0; p < 3; p++) {
            Scene s(446.0e6, 0.5);
            addDmr(s, 446.1e6, 0.05);
            s.noise(0.01);
            an.analyze(s.x.data(), s.x.size(), s.fs, s.center);
        }
        std::string got = "(nothing)";
        for (const auto& sg : an.signals()) {
            if (std::abs(sg.freqHz - 446.1e6) < 5e3) { got = sg.cls.label; }
        }
        bool ok = got == "DMR / P25";
        printf("  %s random 4FSK at 4800 Bd with no sync word: %s\n", ok ? "ok  " : "FAIL", got.c_str());
        if (!ok) { failures++; }
        // False alarms: 20 single passes of random 4FSK at each rate, none may carry a sync label
        int falses = 0;
        for (int k = 0; k < 60; k++) {
            Analyzer a2;
            Scene s(446.0e6, 0.5);
            double rate = k < 20 ? 4800 : 2400;
            if (k >= 40) {   // random GMSK at 4800 bit/s (radiosonde-like), for the D-STAR check
                int sps = 10;
                auto v = fskFreqs(4800, sps, (size_t)(s.dur * 4800) + 4, [&]() { return randInt(2) ? 2400.0 : -2400.0; }, 0.25);
                addFm(s, 446.1e6, 0.05, [&](double t) { return sampleAt(v, 4800.0 * sps, t); });
            }
            else { addVoice4fsk(s, 446.1e6, 0.05, rate, "", 1, rate == 4800 ? 1944 : 1050); }
            s.noise(0.01);
            a2.analyze(s.x.data(), s.x.size(), s.fs, s.center);
            for (const auto& sg : a2.signals()) { falses += !sg.feat.syncProtocol.empty(); }
        }
        printf("  %s random 4FSK and GMSK (60 passes at 2400 and 4800 Bd): %d sync labels\n", falses == 0 ? "ok  " : "FAIL", falses);
        if (falses) { failures++; }
    }

    runScene("Meteor-M LRPT (137.9 MHz)", 137.7e6, [](Scene& s) {
        addPskParam(s, 137.900e6, 0.05, 72000, false, 0.6);
        addNfmVoice(s, 137.4e6, 0.04);
    }, { { 137.900e6, "Meteor-M LRPT" } });

    // A wide FM signal on a Meteor frequency is not LRPT: the envelope is constant
    runScene("Wide FM on 137.9 MHz (not LRPT)", 137.7e6, [](Scene& s) {
        addFm(s, 137.900e6, 0.05, [](double t) { return 40000.0 * std::sin(2 * 3.14159265 * 1000.0 * t) + 15000.0 * std::sin(2 * 3.14159265 * 3100.0 * t); });
    }, { { 137.900e6, "WFM broadcast" } });

    // TETRA handsets: one 12.8 ms burst (231 symbols) per 56.67 ms frame, or two slots for data; a base station is
    // on all the time. Bursts on DMR timing (27.5 ms every 60 ms) are not TETRA.
    {
        const double FRAME = 0.056667, SLOT1 = 231 / 18000.0, SLOT2 = (255 + 231) / 18000.0;
        for (int rep = 0; rep < 3; rep++) {
            runScene("TETRA uplink and downlink", 382.5e6, [&](Scene& s) {
                addGated(s, SLOT1, FRAME, [](Scene& t) { addTetra(t, 382.2125e6, 0.05); });
                addGated(s, SLOT2, FRAME, [](Scene& t) { addTetra(t, 382.8125e6, 0.05); });
                addTetra(s, 382.5125e6, 0.05);
            }, { { 382.2125e6, "TETRA uplink" }, { 382.8125e6, "TETRA uplink" }, { 382.5125e6, "TETRA" } });
        }
        runScene("Bursts on other timings", 412.5e6, [&](Scene& s) {
            addGated(s, 0.0275, 0.060, [](Scene& t) { addDmr(t, 412.2e6, 0.05); });
            addGated(s, SLOT1, 0.060, [](Scene& t) { addTetra(t, 412.8e6, 0.05); });
        }, {});
        Analyzer an;
        int uplinks = 0;
        for (int p = 0; p < 6; p++) {
            Scene s(412.5e6);
            addGated(s, 0.0275, 0.060, [](Scene& t) { addDmr(t, 412.2e6, 0.05); });
            addGated(s, SLOT1, 0.060, [](Scene& t) { addTetra(t, 412.8e6, 0.05); });
            s.noise(0.01);
            an.analyze(s.x.data(), s.x.size(), s.fs, s.center);
            for (const auto& sg : an.signals()) { uplinks += sg.lastSeen == an.passCount() && sg.cls.label == "TETRA uplink"; }
        }
        printf("  %s DMR-timed 4FSK bursts and pi/4-DQPSK bursts every 60 ms: %d TETRA uplink labels in 6 passes\n",
               uplinks == 0 ? "ok  " : "FAIL", uplinks);
        if (uplinks) { failures++; }

        // What a handset is doing: a burst every 2nd frame (signalling) and half-slot access bursts, in 0.3 s captures
        // (the capture length can be set up to 500 ms in the app)
        auto describe = [&](const char* name, double onSec, double period, const char* wantText) {
            Analyzer a2;
            int hits = 0, passes = 4;
            std::string got;
            for (int p = 0; p < passes; p++) {
                Scene s(382.5e6, 0.3);
                addGated(s, onSec, period, [](Scene& t) { addTetra(t, 382.2125e6, 0.05); });
                s.noise(0.01);
                a2.analyze(s.x.data(), s.x.size(), s.fs, s.center);
                for (const auto& sg : a2.signals()) {
                    if (sg.lastSeen != a2.passCount() || std::abs(sg.freqHz - 382.2125e6) > 5000) { continue; }
                    got = sg.cls.label + ": " + sg.cls.details;
                    hits += sg.cls.label == "TETRA uplink" && sg.cls.details.find(wantText) != std::string::npos;
                }
            }
            bool ok = hits >= passes - 1;
            printf("  %s %s: %d of %d passes say \"%s\"\n", ok ? "ok  " : "FAIL", name, hits, passes, wantText);
            if (!ok) {
                printf("       last: %s\n", got.c_str());
                failures++;
            }
        };
        describe("one slot every 2nd frame", SLOT1, 2 * FRAME, "every 2 frames: signalling");
        describe("half-slot bursts every frame", 0.0062, FRAME, "half-slot control bursts");
        describe("one slot every frame", SLOT1, FRAME, "a call or data in progress");
    }

    // Unsure answers say what else it might be and why; sure ones say nothing
    {
        printf("Unsure signals\n");
        Analyzer an;
        Scene s(412.5e6);
        addGated(s, 0.0275, 0.060, [](Scene& t) { addDmr(t, 412.2e6, 0.05); });   // DMR bursts, too short to name
        addTetra(s, 412.8e6, 0.05);                                                 // a clear TETRA downlink
        addNfmVoice(s, 412.5e6, 0.0025);                                            // weak voice
        s.noise(0.01);
        an.analyze(s.x.data(), s.x.size(), s.fs, s.center);
        for (const auto& sg : an.signals()) {
            bool low = sg.cls.confidence < 0.6f;
            bool ok = low ? !sg.cls.unsure.empty() : sg.cls.unsure.empty();
            printf("  %s %.4f MHz %s %.0f%%: %s\n", ok ? "ok  " : "FAIL", sg.freqHz / 1e6, sg.cls.label.c_str(), sg.cls.confidence * 100.0f,
                   sg.cls.unsure.empty() ? "(sure)" : sg.cls.unsure.c_str());
            if (!ok) { failures++; }
        }
        int unsureCount = 0;
        for (const auto& sg : an.signals()) { unsureCount += !sg.cls.unsure.empty(); }
        bool some = unsureCount > 0 && unsureCount < (int)an.signals().size();
        printf("  %s %d of %d signals unsure\n", some ? "ok  " : "FAIL", unsureCount, (int)an.signals().size());
        if (!some) { failures++; }
    }

    // Signalling in FM audio, and aviation AM, offered to the Utility Decoder
    {
        printf("Utility Decoder signals\n");
        struct Want {
            double f;
            const char* decoder;
        };
        auto expect = [&](Analyzer& an, const std::vector<Want>& wants) {
            for (const auto& w : wants) {
                sigid::TrackedSignal hit;
                bool found = false;
                auto sigs = an.signals();
                for (const auto& sg : sigs) {
                    if (std::abs(sg.freqHz - w.f) < 5000) {
                        hit = sg;
                        found = true;
                    }
                }
                bool ok = found && hit.cls.decoder == w.decoder;
                printf("  %s %.4f MHz: %s -> %s (%s)\n", ok ? "ok  " : "FAIL", w.f / 1e6, found ? hit.cls.label.c_str() : "not found",
                       hit.cls.decoder.c_str(), hit.cls.details.c_str());
                if (!ok) { failures++; }
            }
        };
        {
            Analyzer an;
            Scene s(456.2e6, 0.3);
            addFm(s, 456.1e6, 0.05, [](double t) { return 1500.0 * (std::sin(2 * PI * 697 * t) + std::sin(2 * PI * 1336 * t)); });
            addFm(s, 456.2e6, 0.05, [](double t) { return 3000.0 * std::sin(2 * PI * 1060 * t); });
            std::vector<int> bits(400);
            for (auto& b : bits) { b = randInt(2); }
            double ph = 0;
            std::vector<double> afsk;
            for (size_t i = 0; i < (size_t)(s.fs * s.dur); i++) {
                int b = bits[(size_t)(i / s.fs * 1200) % bits.size()];
                ph += 2 * PI * (b ? 1200.0 : 1800.0) / s.fs;
                afsk.push_back(std::sin(ph));
            }
            addFm(s, 456.3e6, 0.05, [&](double t) { return 3000.0 * afsk[std::min(afsk.size() - 1, (size_t)(t * s.fs))]; });
            addNfmVoice(s, 456.4e6, 0.05);
            s.noise(0.005);
            an.analyze(s.x.data(), s.x.size(), s.fs, s.center);
            expect(an, { { 456.1e6, "utility_decoder:dtmf" }, { 456.2e6, "utility_decoder:selcall" }, { 456.3e6, "utility_decoder:mdc1200" },
                         { 456.4e6, "radio:NFM" } });
        }
        {
            Analyzer an;
            Scene s(110.0e6, 0.3);
            s.add(109.5e6, [](double t) { return cf((float)(0.05 * (1 + 0.2 * std::sin(2 * PI * 90 * t) + 0.2 * std::sin(2 * PI * 150 * t))), 0.0f); });
            s.noise(0.005);
            an.analyze(s.x.data(), s.x.size(), s.fs, s.center);
            expect(an, { { 109.5e6, "utility_decoder:ils_loc" } });
        }
        {
            Analyzer an;
            Scene s(121.5e6, 0.3);
            s.add(121.5e6, [](double t) {
                double fr = std::fmod(t * 3.0, 1.0), ph = 2 * PI * (1600 * fr - 600 * fr * fr) / 3.0;
                return cf((float)(0.05 * (1 + 0.7 * std::sin(ph))), 0.0f);
            });
            s.noise(0.005);
            an.analyze(s.x.data(), s.x.size(), s.fs, s.center);
            expect(an, { { 121.5e6, "utility_decoder:elt" } });
        }
    }

    // Narrow amateur and utility data by frequency
    {
        printf("Narrow data by frequency\n");
        struct Case {
            double f, bw;
            const char* decoder;
        };
        std::vector<Case> cases = { { 14.0755e6, 1800, "utility_decoder:ft8" }, { 50.3145e6, 900, "utility_decoder:ft8" },
                                    { 144.1716e6, 600, "utility_decoder:ft4" }, { 14.09710e6, 150, "utility_decoder:wspr" },
                                    { 518.0e3, 300, "utility_decoder:navtex" }, { 60.0e3, 60, "utility_decoder:msf" },
                                    { 14.1060e6, 1000, "utility_decoder:olivia_32_1000" }, { 7.0460e6, 500, "utility_decoder:olivia_16_500" },
                                    { 14.2000e6, 2700, "" } };   // SSB segment: not sent to the Utility Decoder
        // Meters, home automation and sondes (the sondes by symbol rate)
        struct RCase {
            double f, bw, rs;
            const char* decoder;
        };
        std::vector<RCase> rcases = { { 868.95e6, 150e3, 0, "utility_decoder:wmbus_ct" }, { 868.42e6, 80e3, 0, "utility_decoder:zwave" },
                                      { 869.85e6, 200e3, 0, "utility_decoder:zwave_r3" }, { 403.0e6, 20e3, 9600, "utility_decoder:m10" },
                                      { 402.5e6, 12e3, 2500, "utility_decoder:dfm" },      { 403.4e6, 15e3, 1200, "utility_decoder:imet" },
                                      { 404.1e6, 12e3, 4800, "radiosonde_decoder" },       { 433.92e6, 60e3, 0, "ism_decoder" },
                                      { 144.95e6, 18e3, 9600, "aprs_decoder" },           { 437.8e6, 15e3, 4800, "aprs_decoder" },
                                      { 225.648e6, 1.54e6, 0, "utility_decoder:dab" },    { 1698.0e6, 2.0e6, 0, "utility_decoder:hrpt" },
                                      { 1626.27e6, 35e3, 0, "utility_decoder:iridium" },  { 1537.70e6, 2500, 0, "utility_decoder:inmarsatc" },
                                      { 1575.42e6, 50e3, 0, "utility_decoder:gps" },      { 8.942e6, 2800, 1800, "utility_decoder:hfdl" },
                                      { 530.0e6, 2.2e6, 0, "" } };
        for (auto& c : rcases) {
            sigid::Features f;
            f.bandwidthHz = c.bw;
            f.symbolRate = c.rs;
            f.fskLevels = c.rs > 0 ? 2 : 0;
            f.snrDb = 20;
            f.envelopeCv = c.rs > 0 ? 0.05f : 0.3f;   // FSK: constant envelope
            f.envelopeCvNoise = 0.1f;
            f.carrierRatio = 0.1f;
            auto r = sigid::classify(f, c.f);
            bool ok = r.decoder == c.decoder;
            printf("  %s %.4f MHz, %.0f Hz, %.0f Bd: %s -> %s\n", ok ? "ok  " : "FAIL", c.f / 1e6, c.bw, c.rs, r.label.c_str(), r.decoder.c_str());
            if (!ok) { failures++; }
        }
        for (auto& c : cases) {
            sigid::Features f;
            f.bandwidthHz = c.bw;
            f.snrDb = 20;
            f.envelopeCv = 0.3f;
            f.envelopeCvNoise = 0.1f;
            f.carrierRatio = 0.1f;
            auto r = sigid::classify(f, c.f);
            bool ok = *c.decoder ? r.decoder == c.decoder : r.decoder.rfind("utility_decoder", 0) != 0;
            printf("  %s %.4f MHz, %.0f Hz: %s -> %s\n", ok ? "ok  " : "FAIL", c.f / 1e6, c.bw, r.label.c_str(), r.decoder.c_str());
            if (!ok) { failures++; }
        }
    }

    // Naming a TETRA signal's cell from what the TETRA decoder decoded
    {
        printf("TETRA cells\n");
        std::vector<TetraCellSummary> cells(3);
        cells[0].downlinkHz = 390.5125e6;   // SYSINFO decoded, no uplink given
        cells[0].mcc = 234;
        cells[0].mnc = 14;
        cells[0].colourCode = 5;
        cells[0].locationArea = 1001;
        cells[0].country = "United Kingdom";
        cells[0].lastSeenUnix = 1000;
        cells[1].downlinkHz = 391.0e6;      // SYSINFO gives its uplink (not the usual spacing)
        cells[1].uplinkHz = 380.9875e6;
        cells[1].mcc = 234;
        cells[1].mnc = 14;
        cells[1].colourCode = 9;
        cells[1].lastSeenUnix = 1000;
        cells[2].downlinkHz = 873.0e6 + 45e6;   // 870-876 MHz band: 45 MHz spacing
        cells[2].mcc = 262;
        cells[2].mnc = 1;
        cells[2].lastSeenUnix = 1000;
        struct Case { const char* name; std::string label; double f; std::string want; };
        std::vector<Case> cases = {
            { "downlink on its own frequency", "TETRA", 390.5150e6, "MCC 234 (United Kingdom) MNC 14, location area 1001, colour code 5 (decoded 30 s ago)" },
            { "uplink 10 MHz below", "TETRA uplink", 380.5125e6, "colour code 5, downlink 390.5125 MHz" },
            { "uplink given by SYSINFO", "TETRA uplink", 380.9875e6, "colour code 9, downlink 391.0000 MHz" },
            { "uplink 45 MHz below at 873 MHz", "TETRA uplink", 873.0e6, "MCC 262 MNC 1" },
            { "uplink with no decoded cell", "TETRA uplink", 382.0e6, "Cell not known yet" },
            { "not TETRA", "NFM voice", 390.5125e6, "" },
        };
        for (const auto& c : cases) {
            std::string got = tetraCellNote(cells, c.label, c.f, 1030);
            bool ok = c.want.empty() ? got.empty() : got.find(c.want) != std::string::npos;
            printf("  %s %s: %s\n", ok ? "ok  " : "FAIL", c.name, got.empty() ? "(nothing)" : got.c_str());
            if (!ok) { failures++; }
        }
    }

    // Auto recording: NFM voice from 1.0 to 3.0 s next to a steady carrier, recording "NFM voice" only. Passes every
    // 0.25 s on the last 0.2 s, as in SDR++. Expect one file, centred on the voice, with pre-roll, and one log line.
    {
        printf("Auto recording\n");
        namespace fs = std::filesystem;
        std::string dir = (fs::temp_directory_path() / "sigid_autorec_test").string();
        std::error_code ec;
        fs::remove_all(dir, ec);
        Scene sc(390.5e6, 4.0);
        {
            Scene t(sc.center, sc.dur);
            addNfmVoice(t, 390.9e6, 0.05);
            for (size_t i = (size_t)(1.0 * sc.fs); i < (size_t)(3.0 * sc.fs); i++) { sc.x[i] += t.x[i]; }
        }
        addCarrier(sc, 390.3e6, 0.03);
        sc.noise(0.01);
        AutoRecorder rec;
        AutoRecConfig c;
        c.enabled = true;
        c.types = splitTypes("NFM voice; TETRA uplink");
        c.preSec = 1.0;
        c.hangSec = 0.5;
        c.folder = dir;
        rec.setConfig(c);
        Analyzer an;
        const size_t block = (size_t)(0.05 * sc.fs), passEvery = (size_t)(0.25 * sc.fs), cap = (size_t)(0.2 * sc.fs);
        for (size_t i = 0; i + block <= sc.x.size(); i += block) {
            rec.push(&sc.x[i], block, sc.fs, sc.center);
            size_t end = i + block;
            if (end % passEvery == 0) {
                an.analyze(&sc.x[end - cap], cap, sc.fs, sc.center);
                rec.onPass(an.signals(), an.passCount(), end / sc.fs, (std::time_t)1765800000 + (std::time_t)(end / sc.fs));
            }
        }
        rec.stop();
        auto ev = rec.events();
        bool one = ev.size() == 1 && ev[0].label == "NFM voice" && std::abs(ev[0].freqHz - 390.9e6) < 3000;
        printf("  %s one recording, of the NFM voice (%d made%s)\n", one ? "ok  " : "FAIL", (int)ev.size(),
               ev.empty() ? "" : (", first: " + ev[0].label).c_str());
        if (!one) { failures++; }
        if (one) {
            bool okLen = ev[0].seconds > 2.5 && ev[0].seconds < 4.0;
            printf("  %s %.2f s long: from before the voice started to after it stopped\n", okLen ? "ok  " : "FAIL", ev[0].seconds);
            if (!okLen) { failures++; }
            // Read it back: rate from the header, power before and during the voice, mean frequency of the voice
            FILE* f = fopen(ev[0].file.c_str(), "rb");
            uint32_t rate = 0;
            std::vector<int16_t> d;
            if (f) {
                fseek(f, 24, SEEK_SET);
                fread(&rate, 4, 1, f);
                fseek(f, 44, SEEK_SET);
                int16_t b[4096];
                size_t got;
                while ((got = fread(b, 2, 4096, f)) > 0) { d.insert(d.end(), b, b + got); }
                fclose(f);
            }
            auto at = [&](size_t k) { return cf(d[2 * k], d[2 * k + 1]); };
            size_t ns = d.size() / 2;
            auto power = [&](double t0, double t1) {
                double p = 0;
                size_t a = (size_t)(t0 * rate), b = std::min(ns, (size_t)(t1 * rate)), m = 0;
                for (size_t k = a; k < b; k++, m++) { p += std::norm(at(k)); }
                return m ? p / m : 0.0;
            };
            // The file starts at the first pass that saw the voice minus 1 s of pre-roll: the voice is on from ~0.75 s
            double noiseP = power(0.05, 0.5), sigP = power(1.0, 2.5);
            cf acc(0, 0);
            for (size_t k = (size_t)(1.0 * rate) + 1; k < std::min(ns, (size_t)(2.5 * rate)); k++) { acc += at(k) * std::conj(at(k - 1)); }
            double meanHz = std::arg(acc) * rate / (2 * 3.14159265358979);
            bool okWav = rate >= 25000 && rate < 60000 && sigP > 10 * noiseP && std::abs(meanHz) < 2000;
            printf("  %s WAV at %u S/s: voice %.0f dB above the pre-roll, centred %+.0f Hz from 0\n", okWav ? "ok  " : "FAIL", rate,
                   10 * std::log10(sigP / std::max(noiseP, 1e-9)), meanHz);
            if (!okWav) { failures++; }
            // Named so File Source tunes to the signal; logged once
            // The frequency in the name is the measured one (within a few kHz of 390.9 MHz)
            bool okName = false;
            {
                size_t a = ev[0].file.find("_NFM-voice_"), b = ev[0].file.find("Hz.wav");
                if (a != std::string::npos && b != std::string::npos && b > a + 11) {
                    double hz = atof(ev[0].file.substr(a + 11, b - a - 11).c_str());
                    okName = std::abs(hz - 390.9e6) < 3000;
                }
            }
            int lines = 0;
            if (FILE* lf = fopen((dir + "/autorecord_log.csv").c_str(), "r")) {
                char line[512];
                while (fgets(line, sizeof(line), lf)) { lines++; }
                fclose(lf);
            }
            printf("  %s file name carries the type and frequency; log has a header and %d entry\n", okName && lines == 2 ? "ok  " : "FAIL", lines - 1);
            if (!(okName && lines == 2)) { failures++; }
        }
        // A recording that is never closed (crash, power cut) still has a header that matches its data
        {
            fs::create_directories(dir, ec);
            std::string path = dir + "/open.wav";
            uint32_t hdr = 0;
            long size = 0;
            {
                auto r = std::make_unique<ChannelRecorder>(path, 2e6, 1000.0, 12500.0);
                std::vector<cf> z(2000000, cf(0.01f, 0.0f));
                r->push(z.data(), z.size());
                FILE* f = fopen(path.c_str(), "rb");
                if (f) {
                    fseek(f, 40, SEEK_SET);
                    fread(&hdr, 4, 1, f);
                    fseek(f, 0, SEEK_END);
                    size = ftell(f);
                    fclose(f);
                }
                r.release();   // never closed, as after a crash
            }
            bool ok = size > 44 && (long)hdr == size - 44;
            printf("  %s unclosed recording: header says %u bytes, file holds %ld\n", ok ? "ok  " : "FAIL", hdr, size - 44);
            if (!ok) { failures++; }
        }
        fs::remove_all(dir, ec);
    }

    // Auto recording after a stop, and the folder limit with a recording open
    {
        printf("Auto recording: stops and limits\n");
        namespace fs = std::filesystem;
        std::string dir = (fs::temp_directory_path() / "sigid_autorec_test2").string();
        std::error_code ec;
        fs::remove_all(dir, ec);
        auto sig = [](uint64_t seen) {
            sigid::TrackedSignal t;
            t.id = 1;
            t.freqHz = 0.0;
            t.bandwidthHz = 12500;
            t.lastSeen = seen;
            t.cls.label = "NFM voice";
            t.cls.confidence = 0.9f;
            return std::vector<sigid::TrackedSignal>{ t };
        };
        const double rate = 100000.0;
        std::vector<cf> tone(100000, cf(0.5f, 0.0f)), quiet(20000, cf(0.0f, 0.0f));
        {
            // A steady tone, then auto record is stopped (module turned off) and started again on the same frequency
            AutoRecorder rec;
            AutoRecConfig c;
            c.enabled = true;
            c.types = { "NFM voice" };
            c.preSec = 1.0;
            c.folder = dir;
            rec.setConfig(c);
            rec.push(tone.data(), tone.size(), rate, 0.0);
            rec.stop();
            rec.push(quiet.data(), quiet.size(), rate, 0.0);
            rec.onPass(sig(1), 1, 10.0, (std::time_t)1765800000);
            rec.stop();
            auto ev = rec.events();
            float peak = 0;
            if (!ev.empty()) {
                if (FILE* f = fopen(ev[0].file.c_str(), "rb")) {
                    fseek(f, 44, SEEK_SET);
                    int16_t b[4096];
                    size_t got;
                    while ((got = fread(b, 2, 4096, f)) > 0) {
                        for (size_t k = 0; k < got; k++) { peak = std::max(peak, std::abs((float)b[k])); }
                    }
                    fclose(f);
                }
            }
            bool ok = ev.size() == 1 && peak < 100;
            printf("  %s after a stop the pre-roll holds only new samples (peak %.0f, tone would be ~16000)\n", ok ? "ok  " : "FAIL", peak);
            if (!ok) { failures++; }
        }
        fs::remove_all(dir, ec);
        {
            // Limit 0.05 MB; one channel at 25 kS/s fills it in half a second
            AutoRecorder rec;
            AutoRecConfig c;
            c.enabled = true;
            c.types = { "NFM voice" };
            c.preSec = 0.1;
            c.maxFolderMB = 0.05;
            c.folder = dir;
            rec.setConfig(c);
            rec.push(quiet.data(), quiet.size(), rate, 0.0);
            rec.onPass(sig(1), 1, 1.0, (std::time_t)1765800000);
            bool started = !rec.events().empty() && rec.events()[0].active;
            for (int p = 2; p <= 6; p++) {
                rec.push(tone.data(), tone.size(), rate, 0.0);
                rec.onPass(sig(p), p, 1.0 + p * 0.2, (std::time_t)1765800000 + p);
            }
            auto ev = rec.events();
            bool ok = started && ev.size() == 1 && !ev[0].active && ev[0].seconds < 3.0 && rec.status().find("limit") != std::string::npos;
            printf("  %s an open recording is stopped at the folder limit (%d made, %.1f s, \"%s\")\n", ok ? "ok  " : "FAIL",
                   (int)ev.size(), ev.empty() ? 0.0 : ev[0].seconds, rec.status().c_str());
            if (!ok) { failures++; }
        }
        {
            // maxSec ends a recording and the same signal starts a new one in the same second: two files, not one
            AutoRecorder rec;
            AutoRecConfig c;
            c.enabled = true;
            c.types = { "NFM voice" };
            c.preSec = 0.1;
            c.maxSec = 0.3;
            c.folder = dir;
            rec.setConfig(c);
            for (int p = 1; p <= 3; p++) {
                rec.push(quiet.data(), quiet.size(), rate, 0.0);
                rec.push(quiet.data(), quiet.size(), rate, 0.0);
                rec.onPass(sig(p), p, 1.0 + p * 0.1, (std::time_t)1765800000);
            }
            rec.stop();
            auto ev = rec.events();
            bool distinct = ev.size() >= 2;
            for (size_t i = 0; i < ev.size(); i++) {
                for (size_t j = i + 1; j < ev.size(); j++) { distinct = distinct && ev[i].file != ev[j].file; }
                distinct = distinct && fs::exists(ev[i].file, ec);
            }
            printf("  %s %d recordings in the same second, each in its own file\n", distinct ? "ok  " : "FAIL", (int)ev.size());
            if (!distinct) { failures++; }
        }
        fs::remove_all(dir, ec);
    }

    // Waterfall boxes: consecutive passes extend one box, a gap or a retune starts another, old ones scroll off
    {
        printf("Waterfall boxes\n");
        sigid::MarkHistory mh;
        auto sig = [](int id, double f, uint64_t seen) {
            sigid::TrackedSignal s;
            s.id = id;
            s.freqHz = f;
            s.bandwidthHz = 25000;
            s.lastSeen = seen;
            s.cls.label = "TETRA";
            return s;
        };
        // Pass p captures lines 20p..20p+4. Signal 1 seen in passes 1-3 and 6; signal 2 only in pass 2.
        for (uint64_t p = 1; p <= 6; p++) {
            std::vector<sigid::TrackedSignal> v;
            v.push_back(sig(1, 390e6, (p <= 3 || p == 6) ? p : 0));
            v.push_back(sig(2, 391e6, p == 2 ? 2 : 0));
            mh.addPass(v, p, 20 * p, 20 * p + 4, 390.5e6, 1000);
        }
        const auto& m = mh.marks();
        bool ok = m.size() == 3 && m[0].signalId == 1 && m[0].firstLine == 20 && m[0].lastLine == 64 && m[1].signalId == 2 &&
                  m[1].firstLine == 40 && m[1].lastLine == 44 && m[2].signalId == 1 && m[2].firstLine == 120;
        printf("  %s passes 1-3 make one box (lines 20-64), a gap starts a new one, a single pass makes a short box\n", ok ? "ok  " : "FAIL");
        if (!ok) { failures++; }

        // A retune between consecutive passes starts a new box at the new centre
        std::vector<sigid::TrackedSignal> v{ sig(1, 390e6, 7) };
        mh.addPass(v, 7, 140, 144, 392e6, 1000);
        ok = mh.marks().size() == 4 && mh.marks().back().centreHz == 392e6 && mh.marks()[2].lastLine == 124;
        printf("  %s a retune starts a new box\n", ok ? "ok  " : "FAIL");
        if (!ok) { failures++; }

        // Boxes that scrolled off the bottom are dropped
        mh.addPass({}, 8, 5000, 5004, 392e6, 1000);
        ok = mh.marks().empty();
        printf("  %s boxes more than the waterfall height old are dropped\n", ok ? "ok  " : "FAIL");
        if (!ok) { failures++; }
    }

    // Whole 2400 Bd bursts of 0.1-0.2 s are too short for POCSAG (telemetry, alarms)
    {
        Analyzer an;
        for (int p = 0; p < 6; p++) {
            Scene s(458.7e6, 0.25);
            int sps = 20;
            double t0 = 0.04 + 0.01 * p, len = 0.165;
            auto v = fskFreqs(2400, sps, (size_t)(s.dur * 2400) + 4, [&]() { return randInt(2) ? 2000.0 : -2000.0; }, 0.1);
            double phase = 0.0, off = 458.55e6 - s.center;
            for (size_t i = 0; i < s.x.size(); i++) {
                double t = i / s.fs;
                phase += 2 * PI * (off + sampleAt(v, 2400.0 * sps, t)) / s.fs;
                if (t > t0 && t < t0 + len) { s.x[i] += cf((float)(0.05 * std::cos(phase)), (float)(0.05 * std::sin(phase))); }
            }
            s.noise(0.01);
            an.analyze(s.x.data(), s.x.size(), s.fs, s.center);
        }
        std::string got = "(nothing)";
        for (const auto& sg : an.signals()) {
            if (std::abs(sg.freqHz - 458.55e6) < 5e3) { got = sg.cls.label; }
        }
        bool ok = got == "FSK data bursts (telemetry?)";
        printf("  %s 165 ms bursts of 2400 Bd FSK: %s (not POCSAG)\n", ok ? "ok  " : "FAIL", got.c_str());
        if (!ok) { failures++; }
    }

    // A long POCSAG transmission that fades out twice in one pass is still POCSAG: the 90 ms piece between the fades
    // looks like a whole short burst, but the other passes saw the signal on throughout
    {
        Analyzer an;
        for (int p = 0; p < 6; p++) {
            Scene s(458.7e6, 0.25);
            int sps = 20;
            auto v = fskFreqs(2400, sps, (size_t)(s.dur * 2400) + 4, [&]() { return randInt(2) ? 2000.0 : -2000.0; }, 0.1);
            double phase = 0.0, off = 458.55e6 - s.center;
            for (size_t i = 0; i < s.x.size(); i++) {
                double t = i / s.fs;
                phase += 2 * PI * (off + sampleAt(v, 2400.0 * sps, t)) / s.fs;
                bool faded = p == 2 && ((t > 0.03 && t < 0.08) || (t > 0.17 && t < 0.22));
                if (!faded) { s.x[i] += cf((float)(0.05 * std::cos(phase)), (float)(0.05 * std::sin(phase))); }
            }
            s.noise(0.01);
            an.analyze(s.x.data(), s.x.size(), s.fs, s.center);
        }
        std::string got = "(nothing)";
        for (const auto& sg : an.signals()) {
            if (std::abs(sg.freqHz - 458.55e6) < 5e3) { got = sg.cls.label; }
        }
        bool ok = got == "POCSAG pager";
        printf("  %s 2400 Bd FSK on throughout, with two fades in one pass: %s (still POCSAG)\n", ok ? "ok  " : "FAIL", got.c_str());
        if (!ok) { failures++; }
    }

    // 406 MHz distress beacon: carrier, then 400 bit/s +-1.1 rad phase modulation
    runScene("406 MHz beacon", 406.05e6, [](Scene& s) {
        s.add(406.028e6, [](double t) {
            double ph = 0.0;
            if (t > 0.05) {
                double u = (t - 0.05) * 400.0;
                int bit = ((int)u * 2654435761u >> 7) & 1;
                ph = (bit ? 1.1 : -1.1) * ((u - std::floor(u)) < 0.5 ? 1 : -1);
            }
            return cf((float)(0.05 * std::cos(ph)), (float)(0.05 * std::sin(ph)));
        });
    }, { { 406.028e6, "406 MHz distress beacon" } });

    runScene("Marine scene (162 MHz)", 162.0e6, [](Scene& s) {
        addAis(s, 161.975e6, 0.05);
        addAis(s, 162.025e6, 0.05);
    }, { { 161.975e6, "AIS" }, { 162.025e6, "AIS" } });

    runScene("FM broadcast scene (98 MHz)", 98.0e6, [](Scene& s) {
        addWfmStereo(s, 97.6e6, 0.1);
        addWfmStereo(s, 98.4e6, 0.1);
    }, { { 97.6e6, "WFM broadcast (stereo)" }, { 98.4e6, "WFM broadcast (stereo)" } });

    // Same signal types, much weaker (roughly 15-20 dB in-band SNR)
    runScene("Weak signals (390 MHz)", 390.0e6, [](Scene& s) {
        addTetra(s, 390.2125e6, 0.010);
        addDmr(s, 389.600e6, 0.008);
        addPocsag(s, 390.600e6, 0.008);
    }, { { 390.2125e6, "TETRA" }, { 389.600e6, "DMR / P25" }, { 390.600e6, "POCSAG pager" } }, 5);

    runScene("Weak ACARS (131 MHz)", 131.0e6, [](Scene& s) {
        addAcars(s, 131.725e6, 0.008);
    }, { { 131.725e6, "ACARS" } }, 5);

    // Noise only: nothing (or nothing confident) should be reported
    {
        printf("Noise only\n");
        Analyzer an;
        for (int p = 0; p < 3; p++) {
            Scene s(300e6);
            s.noise(0.01);
            an.analyze(s.x.data(), s.x.size(), s.fs, s.center);
        }
        printSignals(an);
        int confident = 0;
        for (auto& s : an.signals()) {
            if (s.cls.confidence > 0.3f) { confident++; }
        }
        printf("  %s %zu detections, %d confident\n", confident == 0 ? "ok  " : "FAIL", an.signals().size(), confident);
        if (confident) { failures++; }
    }

    // Learned classifier on signals 6 dB weaker than most of its training data, with a different random seed
    {
        printf("Learned classifier (weak signals, unseen seed)\n");
        rng.seed(777);
        int total = 0, right = 0;
        for (int fam = 0; fam < FAMILY_COUNT; fam++) {
            int ok = 0, n = 0;
            for (int k = 0; k < 15; k++) {
                std::vector<float> v;
                std::string d;
                int pred = -1;
                if (!sample(fam, v, d, 0.002, 0.02, &pred)) { continue; }
                n++;
                ok += pred == fam;
            }
            printf("    %-11s %2d/%2d\n", familyName(fam), ok, n);
            total += n;
            right += ok;
        }
        double acc = total ? 100.0 * right / total : 0;
        printf("  %s accuracy %.1f%% (%d signals)\n", acc >= 85 ? "ok  " : "FAIL", acc, total);
        if (acc < 85) { failures++; }
    }

    // Rules that hand signals to the text, picture, DSC and VDL2 decoders (features set by hand, model off)
    {
        printf("Rules for the newer decoders\n");
        struct Case {
            const char* what;
            double fHz, bw, rs;
            float cv, carrier;
            const char* decoder;
        };
        const Case cases[] = {
            { "DSC on channel 70", 156.525e6, 12000, 1200, 0.02f, 0.0f, "dsc_decoder" },
            { "VDL2 burst at 136.975", 136.975e6, 14000, 10500, 0.4f, 0.0f, "vdl2_decoder" },
            { "VDL2 without a rate line", 136.775e6, 14000, 0, 0.4f, 0.0f, "vdl2_decoder" },
            { "ISS 145.800 FM", 145.800e6, 12000, 0, 0.02f, 0.0f, "image_decoder" },
            { "SSTV on 14.230 USB", 14.2319e6, 2500, 0, 0.5f, 0.0f, "image_decoder" },
            { "PSK31 on 14.070", 14.0715e6, 100, 0, 0.3f, 0.0f, "text_decoder" },
            { "CW on 7.025", 7.025e6, 150, 0, 0.3f, 0.0f, "text_decoder" },
            { "RTTY 45 Bd on 14.085", 14.085e6, 400, 45.45, 0.02f, 0.0f, "text_decoder" },
            { "NFM voice stays NFM", 145.500e6, 12000, 0, 0.02f, 0.0f, "radio:NFM" },
            { "Airband AM stays AM", 125.0e6, 6000, 0, 0.4f, 0.5f, "radio:AM" },
            { "VHF carrier has no decoder", 145.500e6, 200, 0, 0.0f, 0.95f, "" },
            // Seen on air with an RTL-SDR: crystal spurs and narrow carriers were called "AM voice"
            { "RTL-SDR spur on 432.000", 432.0e6, 879, 0, 0.3f, 0.5f, "" },
            { "RTL-SDR spur on 446.400", 446.3999e6, 1000, 0, 0.3f, 0.5f, "" },
            { "Airband spur on 120.000, noise line", 120.0e6, 879, 1500, 0.3f, 0.5f, "" },
            { "Narrow UHF carrier is not voice", 457.5449e6, 1000, 0, 0.3f, 0.5f, "" },
            { "Narrow airband carrier stays AM", 130.9258e6, 900, 0, 0.3f, 0.5f, "radio:AM" },
        };
        for (const auto& k : cases) {
            Features ft;
            ft.bandwidthHz = k.bw;
            ft.envelopeCv = k.cv;
            ft.carrierRatio = k.carrier;
            ft.symbolRate = k.rs;
            if (std::string(k.what) == "NFM voice stays NFM") {
                ft.snrDb = 22;
                ft.voiceBandShare = 0.75f;
                ft.fmDeviationHz = 1400;
            }
            ft.fskLevels = k.rs > 0 && k.cv < 0.1f ? 2 : 0;
            Classification c = classify(ft, k.fHz);
            bool ok = c.decoder == k.decoder;
            printf("  %s %-28s -> %s (%s)\n", ok ? "ok  " : "FAIL", k.what, c.label.c_str(), c.decoder.empty() ? "no decoder" : c.decoder.c_str());
            if (!ok) { failures++; }
        }
    }

    {
        Features nfm;
        nfm.bandwidthHz = 12500;
        nfm.envelopeCv = 0.04f;
        nfm.fmDeviationHz = 1400;
        nfm.snrDb = 22;
        nfm.voiceBandShare = 0.75f;
        auto reject = [&](Features f, double hz, const char* why) {
            auto c = classify(f,hz);
            bool ok = c.label != "NFM voice" && c.decoder != "radio:NFM";
            printf("  %s reject false voice, %s -> %s\n",ok ? "ok  " : "FAIL",why,c.label.c_str());
            if (!ok) { failures++; }
        };
        reject(nfm,96.1425e6,"narrow broadcast fragment");
        auto weak = nfm; weak.snrDb = 4;
        reject(weak,145.5e6,"weak channel");
        auto tone = nfm; tone.dominantToneShare = 0.8f;
        reject(tone,145.5e6,"single tone");
        auto hiss = nfm; hiss.voiceBandShare = 0.12f;
        reject(hiss,145.5e6,"discriminator hiss");
    }

    // Seen on air: a DMR beacon (185 ms bursts every 2 s) and a weak 1600 Bd wide-shift pager
    {
        printf("Bursty and weak FSK (from real-signal testing)\n");
        auto run = [&](const char* what, const std::function<void(Scene&)>& build, const std::function<bool(const std::string&)>& want, double f) {
            Analyzer an;
            for (int p = 0; p < 4; p++) {
                Scene s(f + 300e3);
                build(s);
                s.noise(0.01);
                an.analyze(s.x.data(), s.x.size(), s.fs, s.center);
            }
            int near = 0;
            std::string label;
            for (const auto& t : an.signals()) {
                if (std::abs(t.freqHz - f) < 8e3) {
                    near++;
                    label = t.cls.label;
                }
            }
            bool ok = near == 1 && want(label);
            printf("  %s %-40s -> %d signal(s), %s\n", ok ? "ok  " : "FAIL", what, near, label.c_str());
            if (!ok) { failures++; }
        };
        // DMR on for 70 ms of each 200 ms capture: the gaps must not make it look amplitude-modulated
        run("DMR burst, on 35% of the window", [](Scene& s) {
            addDmr(s, 456.99e6, 0.05);
            size_t a = s.x.size() / 4, b = a + (size_t)(0.35 * s.x.size());
            for (size_t i = 0; i < s.x.size(); i++) {
                if (i < a || i >= b) { s.x[i] = 0; }
            }
        }, [](const std::string& l) { return l == "DMR / P25"; }, 456.99e6);
        // 1600 Bd, +-4.8 kHz 2FSK (FLEX-like): at low SNR its two tones show up as two narrow peaks
        for (double amp : { 0.004, 0.008 }) {
            char what[64];
            snprintf(what, sizeof(what), "1600 Bd +-4.8 kHz pager, amplitude %.3f", amp);
            run(what, [amp](Scene& s) {
                int sps = 20;
                auto v = fskFreqs(1600, sps, (size_t)(s.dur * 1600) + 4, [&]() { return randInt(2) ? 4800.0 : -4800.0; }, 0.1);
                addFm(s, 153.025e6, amp, [&](double t) { return sampleAt(v, 1600.0 * sps, t); });
            }, [](const std::string& l) { return l.find("pager") != std::string::npos || l.find("FSK") != std::string::npos; }, 153.025e6);
        }
    }

    // Scanner dwell: wait at a step for intermittent signals
    {
        printf("Scan dwell for bursts\n");
        auto sig = [](double f, bool on) {
            TrackedSignal t;
            t.freqHz = f;
            t.bandwidthHz = 10e3;
            t.activeNow = on;
            return t;
        };
        auto check = [&](bool ok, const char* what) {
            printf("  %s %s\n", ok ? "ok  " : "FAIL", what);
            if (!ok) { failures++; }
        };
        check(stayLonger(1, 2, 10, 0, 0) && !stayLonger(2, 2, 10, 0, 0) && stayLonger(2, 2, 10, 1, 0) && stayLonger(5, 2, 10, 0, 1) &&
              !stayLonger(10, 2, 10, 3, 3) && !stayLonger(2, 2, 0, 1, 1), "dwell rule: base, lively, missing, cap");
        std::vector<TrackedSignal> a = { sig(100e6, true), sig(100.5e6, true) }, b = { sig(100.0002e6, true) };
        check(activityChange(a, a) == 0 && activityChange(a, b) == 1 && activityChange(b, a) == 1 && activityChange({}, a) == 2,
              "activity change counts signals that came or went");
        BandMap m;
        TrackedSignal p = sig(100.3e6, true);
        p.cls.label = "FLEX pager";
        m.add(p, 10.0, 0);
        bool before = m.missingSince(100e6, 2e6, 20.0) == 1;
        m.add(p, 21.0, 1);
        check(before && m.missingSince(100e6, 2e6, 20.0) == 0 && m.missingSince(102e6, 2e6, 20.0) == 0,
              "a signal from an earlier sweep is missing until it shows up again");

        // Timing simulation: one step of a scan holds a pager that sends a 0.3 s burst every 2 s, and a steady
        // carrier. Each pass captures 0.25 s; the scan comes back every 15 s. How often does a visit see the pager?
        auto visits = [&](int extra) {
            BandMap map;
            int seen = 0;
            const int N = 200;
            std::mt19937 r(5);
            double phase = std::uniform_real_distribution<double>(0, 2)(r);
            for (int v = 0; v < N; v++) {
                double t = v * 15.0 + std::uniform_real_distribution<double>(0, 2)(r);
                double visitStart = t;
                std::vector<TrackedSignal> prev;
                bool got = false;
                for (int pass = 1;; pass++) {
                    double t0 = t + (pass - 1) * 0.3, t1 = t0 + 0.25;   // 0.05 s processing between passes
                    double k = std::floor((t1 - phase) / 2.0);
                    double bs = phase + 2.0 * k;                       // latest burst start before t1
                    bool on = bs + 0.3 > t0;
                    std::vector<TrackedSignal> cur = { sig(100.2e6, true) };
                    if (on) { cur.push_back(sig(100.3e6, true)); }
                    int changed = pass > 1 ? activityChange(prev, cur) : 0;
                    prev = cur;
                    for (auto& s : cur) { map.add(s, t1, v); }
                    got = got || on;
                    if (!stayLonger(pass, 2, 2 + extra, changed, map.missingSince(100e6, 2e6, visitStart))) { break; }
                }
                seen += got;
            }
            return 100.0 * seen / N;
        };
        double fixed = visits(0), adaptive = visits(8);
        printf("       pager seen on %.0f%% of visits with a fixed 2-pass dwell, %.0f%% when waiting for bursts\n", fixed, adaptive);
        check(adaptive >= 95.0 && fixed < 60.0, "waiting for bursts catches an intermittent pager on (almost) every visit");
    }

    // Band scan: step across 386-394 MHz in 2 MS/s windows and merge everything into one band map
    {
        printf("Band scan (386-394 MHz)\n");
        auto centres = scanCentres(386e6, 394e6, 2e6);
        bool cover = !centres.empty() && centres.front() - 0.8e6 <= 386e6 + 1 && centres.back() + 0.8e6 >= 394e6 - 1;
        for (size_t i = 1; i < centres.size(); i++) { cover = cover && centres[i] - centres[i - 1] <= 1.6e6 + 1; }
        printf("  %s %zu windows cover the range\n", cover ? "ok  " : "FAIL", centres.size());
        if (!cover) { failures++; }

        struct Sig { double f; const char* label; std::function<void(Scene&, double)> add; };
        std::vector<Sig> sigs = {
            { 386.70e6, "TETRA", [](Scene& s, double f) { addTetra(s, f, 0.05); } },
            { 388.30e6, "DMR / P25", [](Scene& s, double f) { addDmr(s, f, 0.05); } },
            { 389.95e6, "NFM voice", [](Scene& s, double f) { addNfmVoice(s, f, 0.04); } },
            { 391.60e6, "POCSAG pager", [](Scene& s, double f) { addPocsag(s, f, 0.05); } },
            { 393.40e6, "TETRA", [](Scene& s, double f) { addTetra(s, f, 0.05); } },
        };
        BandMap map;
        std::vector<double> allCentres;
        for (int sweep = 0; sweep < 2; sweep++) {
            for (double c : scanCentres(386e6, 394e6, 2e6, 0.8, sweep)) {
                allCentres.push_back(c);
                Analyzer an;
                for (int p = 0; p < 3; p++) {
                    Scene s(c);
                    for (auto& g : sigs) {
                        if (std::abs(g.f - c) < 0.9e6) { g.add(s, g.f); }
                    }
                    s.add(c, [](double) { return cf(0.03f, 0.0f); });   // receiver DC spike
                    s.noise(0.01);
                    an.analyze(s.x.data(), s.x.size(), s.fs, s.center);
                    map.addPass(an.signals(), c, s.fs, sweep * 100.0 + p, sweep);
                }
            }
        }
        for (const auto& e : map.entries()) {
            printf("    %9.4f MHz  %-22s %3.0f dB  hits %d sweeps %d\n", e.freqHz / 1e6, e.cls.label.c_str(), e.bestSnrDb, e.hits, e.sweepsSeen);
        }
        for (auto& g : sigs) {
            int n = 0;
            const MapEntry* m = nullptr;
            for (const auto& e : map.entries()) {
                if (std::abs(e.freqHz - g.f) < 10e3) {
                    n++;
                    m = &e;
                }
            }
            // A signal on a window centre is skipped in that sweep; every other signal is seen in both
            bool onCentre = false;
            for (double c : allCentres) { onCentre = onCentre || std::abs(c - g.f) < 20e3; }
            bool ok = n == 1 && m->cls.label == g.label && m->sweepsSeen == (onCentre ? 1 : 2);
            printf("  %s %.4f MHz: expected one %-14s got %d entr%s%s%s\n", ok ? "ok  " : "FAIL", g.f / 1e6, g.label, n, n == 1 ? "y " : "ies",
                   m ? m->cls.label.c_str() : "", "");
            if (!ok) { failures++; }
        }
        int spikes = 0, confident = 0;
        for (const auto& e : map.entries()) {
            bool known = false;
            for (auto& g : sigs) { known = known || std::abs(e.freqHz - g.f) < 10e3; }
            for (double c : allCentres) { spikes += !known && std::abs(e.freqHz - c) < 3000.0; }
            if (!known && e.cls.confidence > 0.3f) { confident++; }
        }
        bool ok = spikes == 0 && confident == 0;
        printf("  %s %d DC spikes and %d confident phantom signals in the map\n", ok ? "ok  " : "FAIL", spikes, confident);
        if (!ok) { failures++; }
        // A range narrower than one window: a signal right on its centre must still be mapped on the odd sweep
        {
            double lo = 433.0e6, hi = 434.5e6, f = (lo + hi) / 2.0;
            BandMap m1;
            bool covered = true;
            for (int sweep = 0; sweep < 2; sweep++) {
                auto cs = scanCentres(lo, hi, 2e6, 0.8, sweep);
                covered = covered && !cs.empty() && cs.front() - 0.8e6 <= lo + 1 && cs.back() + 0.8e6 >= hi - 1;
                for (size_t i = 1; i < cs.size(); i++) {
                    // the windows overlap, and each centre (DC spike) is well inside its neighbour
                    covered = covered && cs[i] - cs[i - 1] <= 0.8e6 - 50e3;
                }
                for (double c : cs) {
                    Analyzer an;
                    for (int p = 0; p < 3; p++) {
                        Scene s(c);
                        if (std::abs(f - c) < 0.9e6) { addPocsag(s, f, 0.05); }
                        s.add(c, [](double) { return cf(0.03f, 0.0f); });
                        s.noise(0.01);
                        an.analyze(s.x.data(), s.x.size(), s.fs, s.center);
                        m1.addPass(an.signals(), c, s.fs, sweep * 100.0 + p, sweep);
                    }
                }
            }
            int n = 0;
            for (const auto& e : m1.entries()) { n += std::abs(e.freqHz - f) < 10e3; }
            bool ok1 = covered && n == 1;
            printf("  %s single-window range: centre signal mapped on the shifted sweep (%d entr%s)\n", ok1 ? "ok  " : "FAIL", n, n == 1 ? "y" : "ies");
            if (!ok1) { failures++; }
        }

        std::string csv = "bandmap_test.csv";
        bool wrote = map.writeCsv(csv);
        printf("  %s CSV export\n", wrote ? "ok  " : "FAIL");
        if (!wrote) { failures++; }
    }

    {
        // A weak stereo station can look like several narrow peaks. Verify
        // the wide-channel pilot independently from the measured peak width.
        Scene station(95.15e6,0.2);
        addWfm(station,95.5e6,0.03,true,55000);
        station.noise(0.024);
        Scene quiet(95.15e6,0.2);
        quiet.noise(0.025);
        const bool ok = broadcastPilot(station.x.data(),station.x.size(),station.fs,355000) &&
            !broadcastPilot(quiet.x.data(),quiet.x.size(),quiet.fs,355000) &&
            !broadcastPilot(station.x.data(),station.x.size(),station.fs,-400000);
        printf("  %s wide-channel stereo pilot and two noise controls\n",ok ? "ok  " : "FAIL");
        if (!ok) { failures++; }
    }
    if (failures) {
        printf("\n%d check(s) FAILED\n", failures);
        return 1;
    }
    printf("\nAll checks passed\n");
    return 0;
}
