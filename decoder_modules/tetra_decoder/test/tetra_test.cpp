// Tests for the TETRA broadcast decoder: channel coding round trips and a full
// synthetic downlink (pi/4-DQPSK, RRC 0.35, continuous bursts) through the demodulator.
#include "tetra/coding.h"
#include "tetra/phy.h"
#include "tetra/receiver.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

using namespace tetra;
using cf = std::complex<float>;

static int failures = 0;
#define CHECK(cond, ...)                                     \
    do {                                                     \
        if (!(cond)) {                                       \
            failures++;                                      \
            printf("FAIL %s:%d: ", __FILE__, __LINE__);      \
            printf(__VA_ARGS__);                             \
            printf("\n");                                    \
        }                                                    \
    } while (0)

static std::mt19937 rng(12345);
static const double PI = 3.14159265358979323846;

static std::vector<uint8_t> randomBits(int n) {
    std::vector<uint8_t> v(n);
    for (auto& b : v) { b = rng() & 1; }
    return v;
}

static std::vector<float> toSoft(const std::vector<uint8_t>& bits) {
    std::vector<float> s(bits.size());
    for (size_t i = 0; i < bits.size(); i++) { s[i] = bits[i] ? -1.0f : 1.0f; }
    return s;
}

// ---- Coding tests ----

static void testCoding() {
    const BlockParams* blocks[] = { &BLK_SB1, &BLK_HALF, &BLK_FULL };
    uint32_t scr = scramblingCode(234, 10, 17);
    for (const BlockParams* p : blocks) {
        int recovered = 0;
        for (int trial = 0; trial < 20; trial++) {
            auto info = randomBits(p->type1);
            auto coded = encodeBlock(info, *p, trial % 2 ? scr : SCRAMB_BSCH);
            CHECK((int)coded.size() == p->K, "coded size %d", (int)coded.size());
            auto soft = toSoft(coded);
            std::vector<uint8_t> out;
            bool ok = decodeBlock(soft.data(), *p, trial % 2 ? scr : SCRAMB_BSCH, out);
            CHECK(ok && out == info, "error-free block K=%d trial %d not recovered", p->K, trial);
            // About 1% hard bit errors: nearly all blocks must still be corrected
            std::vector<int> pos(p->K);
            for (int i = 0; i < p->K; i++) { pos[i] = i; }
            std::shuffle(pos.begin(), pos.end(), rng);
            for (int e = 0; e < p->K / 100 + 1; e++) { soft[pos[e]] *= -1.0f; }
            ok = decodeBlock(soft.data(), *p, trial % 2 ? scr : SCRAMB_BSCH, out);
            recovered += (ok && out == info);
        }
        printf("coding K=%d: %d/20 blocks corrected with ~1%% bit errors\n", p->K, recovered);
        // Confident hard errors are the worst case for the rate-2/3 code; most blocks still survive
        CHECK(recovered >= 16, "only %d/20 blocks corrected", recovered);
        // Wrong scrambling code must fail the CRC
        auto info = randomBits(p->type1);
        auto soft = toSoft(encodeBlock(info, *p, scr));
        std::vector<uint8_t> out;
        CHECK(!decodeBlock(soft.data(), *p, SCRAMB_BSCH, out), "wrong scrambling code passed CRC");
    }

    for (int trial = 0; trial < 50; trial++) {
        uint16_t info = (uint16_t)(rng() & 0x3fff);
        auto soft = toSoft(encodeAach(info, scr));
        for (int e = 0; e < trial % 4; e++) { soft[(trial * 7 + e * 11) % 30] *= -1.0f; }
        uint16_t out = 0;
        bool ok = decodeAach(soft.data(), scr, out);
        CHECK(ok && out == info, "AACH trial %d (%d errors)", trial, trial % 4);
    }
    printf("coding: done\n");
}

// ---- Synthetic downlink ----

struct CellParams {
    int mcc = 234, mnc = 10, cc = 17;
    int la = 1234;
    int band = 3, carrier = 3608, offset = 3, duplex = 0;   // 390.2125 MHz, uplink 380.2125 MHz
    int services = 0x826;   // registration required, voice, packet data, air encryption
    double encryptedShare = 0.75;   // share of MAC-RESOURCE headers marked encrypted
};

static const uint8_t TY[38] = { 1,1, 0,0, 0,0, 0,1, 1,0, 0,1, 1,1, 0,0, 1,1, 1,0, 1,0, 0,1, 1,1, 0,0, 0,0, 0,1, 1,0, 0,1, 1,1 };
static const uint8_t TN[22] = { 1,1, 0,1, 0,0, 0,0, 1,1, 1,0, 1,0, 0,1, 1,1, 0,1, 0,0 };
static const uint8_t TP[22] = { 0,1, 1,1, 1,0, 1,0, 0,1, 0,0, 0,0, 1,1, 0,1, 1,1, 1,0 };
static const uint8_t TQ[22] = { 1,0, 1,1, 0,1, 1,1, 0,0, 0,0, 0,1, 1,0, 1,0, 1,1, 0,1 };

static std::vector<uint8_t> syncPdu(const CellParams& c, int tn, int fn, int mn) {
    std::vector<uint8_t> b;
    uintToBits(0, 4, b);          // system code
    uintToBits(c.cc, 6, b);
    uintToBits(tn - 1, 2, b);
    uintToBits(fn, 5, b);
    uintToBits(mn, 6, b);
    uintToBits(0, 2, b);          // sharing mode: continuous
    uintToBits(0, 3, b);          // TS reserved frames
    uintToBits(0, 1, b);          // U-plane DTX
    uintToBits(0, 1, b);          // frame 18 extension
    uintToBits(0, 1, b);          // reserved
    uintToBits(c.mcc, 10, b);
    uintToBits(c.mnc, 14, b);
    uintToBits(1, 2, b);          // neighbour cell broadcast
    uintToBits(2, 2, b);          // cell service level
    uintToBits(0, 1, b);          // late entry
    return b;
}

static std::vector<uint8_t> sysinfoPdu(const CellParams& c, int hyperframe) {
    std::vector<uint8_t> b;
    uintToBits(2, 2, b);          // broadcast
    uintToBits(0, 2, b);          // SYSINFO
    uintToBits(c.carrier, 12, b);
    uintToBits(c.band, 4, b);
    uintToBits(c.offset, 2, b);
    uintToBits(c.duplex, 3, b);
    uintToBits(0, 1, b);          // reverse operation
    uintToBits(2, 2, b);          // secondary control channels
    uintToBits(5, 3, b);          // MS max power: 35 dBm
    uintToBits(4, 4, b);          // rxlev access min: -105 dBm
    uintToBits(7, 4, b);          // access parameter
    uintToBits(3, 4, b);          // radio downlink timeout
    uintToBits(0, 1, b);          // hyperframe number follows
    uintToBits(hyperframe, 16, b);
    uintToBits(2, 2, b);          // option: access code A
    uintToBits(0x12345, 20, b);
    uintToBits(c.la, 14, b);
    uintToBits(0xffff, 16, b);    // subscriber class
    uintToBits(c.services, 12, b);
    return b;
}

static std::vector<uint8_t> resourcePdu(int len, bool encrypted, bool nullPdu) {
    std::vector<uint8_t> b;
    uintToBits(0, 2, b);          // MAC-RESOURCE
    uintToBits(1, 1, b);          // fill bits
    uintToBits(0, 1, b);          // grant position
    uintToBits(encrypted ? 1 : 0, 2, b);
    uintToBits(0, 1, b);          // random access flag
    uintToBits(nullPdu ? 2 : 10, 6, b);
    uintToBits(nullPdu ? 0 : 1, 3, b);
    while ((int)b.size() < len) { b.push_back(rng() & 1); }
    return b;
}

struct Generator {
    CellParams cell;
    int tn = 1, fn = 1, mn = 1;
    int hyperframe = 100;
    uint64_t syncSent = 0, sysinfoSent = 0, resourceSent = 0, encryptedSent = 0;

    void advance() {
        if (++tn > 4) {
            tn = 1;
            if (++fn > 18) {
                fn = 1;
                if (++mn > 60) {
                    mn = 1;
                    hyperframe++;
                }
            }
        }
    }

    std::vector<uint8_t> aach(int usageMarker) {
        // usageMarker < 0: common control header
        uint16_t info = usageMarker < 0 ? 0 : (uint16_t)((1 << 12) | ((usageMarker & 0x3f) << 6) | 0);
        return encodeAach(info, scramblingCode(cell.mcc, cell.mnc, cell.cc));
    }

    // One 510-bit burst for the current slot
    std::vector<uint8_t> burst() {
        uint32_t scr = scramblingCode(cell.mcc, cell.mnc, cell.cc);
        std::vector<uint8_t> out;
        auto put = [&](const uint8_t* p, int n) { out.insert(out.end(), p, p + n); };
        auto putv = [&](const std::vector<uint8_t>& v) { out.insert(out.end(), v.begin(), v.end()); };

        // Timeslot roles: TS1 control, TS2 traffic, TS3 idle, TS4 traffic
        int usage = (tn == 1) ? -1 : (tn == 3 ? 0 : 4 + tn);
        bool bsch = (fn == 18) && (tn == 4 - ((mn + 1) % 4));

        put(TQ + 10, 12);
        out.push_back(0);
        out.push_back(0);
        if (bsch) {
            for (int i = 0; i < 80; i++) { out.push_back((i < 8 || i >= 72) ? 1 : 0); }
            putv(encodeBlock(syncPdu(cell, tn, fn, mn), BLK_SB1, SCRAMB_BSCH));
            put(TY, 38);
            putv(aach(usage));
            putv(encodeBlock(sysinfoPdu(cell, hyperframe), BLK_HALF, scr));
            syncSent++;
            sysinfoSent++;
        }
        else {
            auto bbk = aach(usage);
            bool traffic = (usage >= 4) && fn != 18;
            if (traffic) {
                // Voice payload: random bits with the normal training sequence
                auto payload = randomBits(432);
                out.insert(out.end(), payload.begin(), payload.begin() + 216);
                out.insert(out.end(), bbk.begin(), bbk.begin() + 14);
                put(TN, 22);
                out.insert(out.end(), bbk.begin() + 14, bbk.end());
                out.insert(out.end(), payload.begin() + 216, payload.end());
            }
            else if (tn == 1 && fn % 3 == 0) {
                // Two half-slot signalling blocks: SYSINFO and a MAC-RESOURCE
                bool enc = std::uniform_real_distribution<double>(0, 1)(rng) < cell.encryptedShare;
                putv(encodeBlock(sysinfoPdu(cell, hyperframe), BLK_HALF, scr));
                out.insert(out.end(), bbk.begin(), bbk.begin() + 14);
                put(TP, 22);
                out.insert(out.end(), bbk.begin() + 14, bbk.end());
                putv(encodeBlock(resourcePdu(124, enc, false), BLK_HALF, scr));
                sysinfoSent++;
                resourceSent++;
                encryptedSent += enc;
            }
            else {
                // Full-slot signalling: a MAC-RESOURCE on the control slot, null PDUs elsewhere
                bool real = (tn == 1);
                bool enc = real && std::uniform_real_distribution<double>(0, 1)(rng) < cell.encryptedShare;
                auto blk = encodeBlock(resourcePdu(268, enc, !real), BLK_FULL, scr);
                out.insert(out.end(), blk.begin(), blk.begin() + 216);
                out.insert(out.end(), bbk.begin(), bbk.begin() + 14);
                put(TN, 22);
                out.insert(out.end(), bbk.begin() + 14, bbk.end());
                out.insert(out.end(), blk.begin() + 216, blk.end());
                if (real) {
                    resourceSent++;
                    encryptedSent += enc;
                }
            }
        }
        out.push_back(0);
        out.push_back(0);
        put(TQ, 10);
        if (out.size() != 510) { printf("internal error: burst is %d bits\n", (int)out.size()); }
        advance();
        return out;
    }
};

static double rrc(double t, double alpha) {
    if (std::abs(t) < 1e-9) { return 1.0 - alpha + 4.0 * alpha / PI; }
    if (std::abs(std::abs(4.0 * alpha * t) - 1.0) < 1e-9) {
        return alpha / std::sqrt(2.0) * ((1.0 + 2.0 / PI) * std::sin(PI / (4.0 * alpha)) + (1.0 - 2.0 / PI) * std::cos(PI / (4.0 * alpha)));
    }
    return (std::sin(PI * t * (1.0 - alpha)) + 4.0 * alpha * t * std::cos(PI * t * (1.0 + alpha))) /
           (PI * t * (1.0 - std::pow(4.0 * alpha * t, 2.0)));
}

struct Impairments {
    double esN0Db = 30.0;      // symbol energy to noise density
    double freqOffsetHz = 0.0;
    double clockPpm = 0.0;     // transmitter symbol clock error
    double timingOffset = 0.0; // fraction of a symbol
};

// Modulate bits to complex baseband at 72 kHz
static std::vector<cf> modulate(const std::vector<uint8_t>& bits, const Impairments& imp, double fs = SAMPLE_RATE) {
    int nSym = (int)bits.size() / 2;
    std::vector<cf> sym(nSym);
    double phase = 0.0;
    for (int k = 0; k < nSym; k++) {
        int b1 = bits[2 * k], b2 = bits[2 * k + 1];
        double d = (b1 ? -1.0 : 1.0) * (b2 ? 3.0 : 1.0) * PI / 4.0;
        phase = std::fmod(phase + d, 2.0 * PI);
        sym[k] = std::polar(1.0f, (float)phase);
    }

    double T = (1.0 + imp.clockPpm * 1e-6) / SYMBOL_RATE;
    int nOut = (int)(nSym * T * fs);
    std::vector<cf> out(nOut);
    std::normal_distribution<float> gauss(0.0f, 1.0f);
    // Es = 1 at the symbol instants with an energy-normalised pulse sampled at 4 sps
    // Each symbol's samples carry energy 1, so the complex noise variance per sample is N0 = 1 / (Es/N0)
    double sigma = std::sqrt(0.5 * std::pow(10.0, -imp.esN0Db / 10.0));
    double pulseNorm = 0.0;
    for (int i = -24; i <= 24; i++) { pulseNorm += std::pow(rrc(i / 4.0, 0.35), 2.0); }
    float g = (float)(1.0 / std::sqrt(pulseNorm / SPS));
    for (int n = 0; n < nOut; n++) {
        double tsym = n / fs / T - imp.timingOffset;
        int k0 = (int)std::floor(tsym);
        cf acc(0.0f, 0.0f);
        for (int k = k0 - 6; k <= k0 + 7; k++) {
            if (k < 0 || k >= nSym) { continue; }
            acc += sym[k] * (float)rrc(tsym - k, 0.35);
        }
        acc *= g / (float)std::sqrt(fs / SYMBOL_RATE);
        acc *= std::polar(1.0f, (float)std::fmod(2.0 * PI * imp.freqOffsetHz * n / fs, 2.0 * PI));
        out[n] = acc * 0.2f + cf((float)(sigma * 0.2 * gauss(rng)), (float)(sigma * 0.2 * gauss(rng)));
    }
    return out;
}

static CellInfo runChain(Generator& gen, int slots, const Impairments& imp, float* phaseErr = nullptr, float* freqEst = nullptr) {
    std::vector<uint8_t> bits;
    for (int i = 0; i < slots; i++) {
        auto b = gen.burst();
        bits.insert(bits.end(), b.begin(), b.end());
    }
    auto iq = modulate(bits, imp);

    Demodulator demod;
    Receiver rx;
    std::vector<float> soft;
    for (size_t i = 0; i < iq.size(); i += 1000) {
        int n = (int)std::min<size_t>(1000, iq.size() - i);
        soft.clear();
        demod.process(&iq[i], n, soft);
        rx.push(soft.data(), (int)soft.size());
    }
    if (phaseErr) { *phaseErr = demod.phaseErrorDeg; }
    if (freqEst) { *freqEst = demod.freqOffsetHz; }
    return rx.snapshot();
}

static void testCleanChain() {
    Generator gen;
    Impairments imp;
    imp.esN0Db = 25.0;
    imp.freqOffsetHz = 900.0;
    imp.clockPpm = 40.0;
    imp.timingOffset = 0.37;
    float pe = 0, fe = 0;
    // 4 multiframes (about 4 seconds)
    CellInfo c = runChain(gen, 4 * 18 * 4 * 4, imp, &pe, &fe);

    printf("clean chain: sync %llu/%llu, sysinfo %llu/%llu, blocks ok %llu failed %llu, phase err %.1f deg, freq est %.0f Hz\n",
           (unsigned long long)c.syncBlocks, (unsigned long long)gen.syncSent,
           (unsigned long long)c.sysinfoBlocks, (unsigned long long)gen.sysinfoSent,
           (unsigned long long)c.blocksOk, (unsigned long long)c.blocksFailed, pe, fe);
    CHECK(c.haveSync && c.haveSysinfo, "no SYNC/SYSINFO decoded");
    CHECK(c.secondaryChannels == 2 && c.accessParameter == 7 && c.downlinkTimeout == 3, "SYSINFO access fields");
    CHECK(c.usageSamples[0] && !c.trafficSamples[0] && c.trafficSamples[1] &&
          c.trafficSamples[1] == c.usageSamples[1] && !c.trafficSamples[2], "slot traffic accounting");
    CHECK(c.syncBlocks + 1 >= gen.syncSent, "missed SYNC blocks");
    CHECK(c.mcc == 234 && c.mnc == 10 && c.colourCode == 17, "MCC/MNC/CC %d/%d/%d", c.mcc, c.mnc, c.colourCode);
    CHECK(c.locationArea == 1234, "LA %d", c.locationArea);
    CHECK(std::abs(c.downlinkHz - 390212500.0) < 1.0, "downlink %.0f", c.downlinkHz);
    CHECK(std::abs(c.uplinkHz - 380212500.0) < 1.0, "uplink %.0f", c.uplinkHz);
    CHECK(c.serviceDetails == 0x826, "services 0x%x", c.serviceDetails);
    CHECK(c.msTxPowerMaxDbm == 35 && c.rxLevAccessMinDbm == -105, "power %d / %d", c.msTxPowerMaxDbm, c.rxLevAccessMinDbm);
    CHECK(c.slotUsage[0] == SlotUsage::CommonControl, "TS1 usage %s", slotUsageName(c.slotUsage[0]));
    CHECK(c.slotUsage[1] == SlotUsage::Traffic, "TS2 usage %s", slotUsageName(c.slotUsage[1]));
    CHECK(c.slotUsage[2] == SlotUsage::Unallocated, "TS3 usage %s", slotUsageName(c.slotUsage[2]));
    CHECK(c.slotUsage[3] == SlotUsage::Traffic, "TS4 usage %s", slotUsageName(c.slotUsage[3]));
    // Headers sent before the first SYNC (up to one multiframe) cannot be descrambled
    CHECK(c.resourcePdus >= gen.resourceSent * 8 / 10 && c.resourcePdus <= gen.resourceSent, "resource PDUs %llu of %llu",
          (unsigned long long)c.resourcePdus, (unsigned long long)gen.resourceSent);
    double share = c.resourcePdus ? (double)c.encryptedPdus / c.resourcePdus : 0.0;
    printf("encrypted share: decoded %.2f, sent %.2f\n", share, (double)gen.encryptedSent / gen.resourceSent);
    CHECK(std::abs(share - (double)gen.encryptedSent / gen.resourceSent) < 0.05, "encrypted share %.2f", share);
    CHECK(c.blocksFailed <= 3, "%llu signalling blocks failed on a clean signal", (unsigned long long)c.blocksFailed);
    CHECK(std::abs(fe - 900.0f) < 60.0f, "frequency estimate %.0f", fe);
}

static void testNoise() {
    // Noise only: must never report a cell
    std::normal_distribution<float> gauss(0.0f, 1.0f);
    std::vector<cf> iq(72000 * 10);
    for (auto& v : iq) { v = cf(0.05f * gauss(rng), 0.05f * gauss(rng)); }
    Demodulator demod;
    Receiver rx;
    std::vector<float> soft;
    for (size_t i = 0; i < iq.size(); i += 1000) {
        soft.clear();
        demod.process(&iq[i], 1000, soft);
        rx.push(soft.data(), (int)soft.size());
    }
    CellInfo c = rx.snapshot();
    printf("noise only: sync %llu\n", (unsigned long long)c.syncBlocks);
    CHECK(!c.haveSync, "false SYNC decoded from noise");
}

static void testSensitivity() {
    printf("sensitivity (Es/N0, 1 kHz offset, 20 ppm), 6 multiframes each:\n");
    for (double esn0 : { 15.0, 12.0, 10.0, 8.0, 7.0, 6.0, 5.0, 4.0 }) {
        Generator gen;
        Impairments imp;
        imp.esN0Db = esn0;
        imp.freqOffsetHz = -1000.0;
        imp.clockPpm = -20.0;
        imp.timingOffset = 0.6;
        float pe = 0;
        CellInfo c = runChain(gen, 6 * 18 * 4 * 4, imp, &pe);
        double blkRate = (c.blocksOk + c.blocksFailed) ? (double)c.blocksOk / (c.blocksOk + c.blocksFailed) : 0.0;
        printf("  %4.0f dB: SYNC %2llu/%2llu  SYSINFO %3llu/%3llu  signalling blocks ok %5.1f%%  phase err %.1f deg  %s\n",
               esn0, (unsigned long long)c.syncBlocks, (unsigned long long)gen.syncSent,
               (unsigned long long)c.sysinfoBlocks, (unsigned long long)gen.sysinfoSent, 100.0 * blkRate, pe,
               (c.haveSync && c.mcc == 234 && c.mnc == 10) ? "cell ok" : "no cell");
        if (esn0 >= 8.0) {
            CHECK(c.haveSync && c.mcc == 234 && c.mnc == 10 && c.haveSysinfo, "no cell at %.0f dB", esn0);
        }
        CHECK(!c.haveSync || (c.mcc == 234 && c.mnc == 10), "wrong cell at %.0f dB", esn0);
    }
}

// Write a recording SDR++'s File Source can play (16-bit stereo IQ WAV)
static bool writeWav(const std::string& path, const std::vector<cf>& iq, int rate) {
    FILE* f = fopen(path.c_str(), "wb");
    if (!f) { return false; }
    uint32_t dataBytes = (uint32_t)(iq.size() * 4);
    auto u32 = [&](uint32_t v) { fwrite(&v, 4, 1, f); };
    auto u16 = [&](uint16_t v) { fwrite(&v, 2, 1, f); };
    fwrite("RIFF", 1, 4, f); u32(36 + dataBytes); fwrite("WAVE", 1, 4, f);
    fwrite("fmt ", 1, 4, f); u32(16); u16(1); u16(2); u32(rate); u32(rate * 4); u16(4); u16(16);
    fwrite("data", 1, 4, f); u32(dataBytes);
    for (const auto& v : iq) {
        int16_t s[2] = { (int16_t)std::clamp(v.real() * 32767.0f, -32767.0f, 32767.0f),
                         (int16_t)std::clamp(v.imag() * 32767.0f, -32767.0f, 32767.0f) };
        fwrite(s, 2, 2, f);
    }
    fclose(f);
    return true;
}

int main(int argc, char** argv) {
    if (argc == 3 && std::string(argv[1]) == "--wav") {
        // 20 s of a TETRA downlink 212.5 kHz above the recording's centre (390.0 MHz), at 1.008 MHz
        Generator gen;
        Impairments imp;
        imp.esN0Db = 25.0;
        imp.clockPpm = 5.0;
        std::vector<uint8_t> bits;
        for (int i = 0; i < 20 * 18 * 4 * 4; i++) {
            auto b = gen.burst();
            bits.insert(bits.end(), b.begin(), b.end());
        }
        // Pulse-shape directly at the recording rate so there are no interpolation images
        const int rate = 1008000;
        imp.esN0Db = 60.0;
        auto out = modulate(bits, imp, rate);
        std::normal_distribution<float> gauss(0.0f, 1.0f);
        for (size_t i = 0; i < out.size(); i++) {
            out[i] *= 2.0f * std::polar(1.0f, (float)std::fmod(2.0 * PI * 212500.0 * (double)i / rate, 2.0 * PI));
            out[i] += cf(0.002f * gauss(rng), 0.002f * gauss(rng));
        }
        std::string path = std::string(argv[2]) + "/tetra_test_390000000Hz.wav";
        bool ok = writeWav(path, out, rate);
        printf("%s %s\n", ok ? "wrote" : "could not write", path.c_str());
        return ok ? 0 : 1;
    }

    testCoding();
    testCleanChain();
    testNoise();
    testSensitivity();
    if (failures) {
        printf("%d check(s) FAILED\n", failures);
        return 1;
    }
    printf("All checks passed\n");
    return 0;
}
