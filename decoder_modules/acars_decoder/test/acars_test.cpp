// Standalone tests for the ACARS decoder core (no SDR++ needed).
// Build (from a VS x64 developer prompt):
//   cl /std:c++17 /O2 /EHsc /I..\src test\acars_test.cpp src\acars\demod.cpp src\acars\message.cpp
#include "acars/demod.h"
#include "acars/message.h"
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

using namespace acars;

static int failures = 0;
#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);         \
            failures++;                                                      \
        }                                                                    \
    } while (0)

static const double PI = 3.14159265358979323846;

static uint8_t withParity(uint8_t c) {
    c &= 0x7F;
    return oddParity(c) ? c : (uint8_t)(c | 0x80);
}

// Block bytes (mode .. ETX/ETB) with parity, plus BCS
static RawBlock makeBlock(char mode, const std::string& addr7, char ack, const std::string& label,
                          char bid, const std::string& text, bool etb = false) {
    RawBlock b;
    auto put = [&](char c) { b.bytes.push_back(withParity((uint8_t)c)); };
    put(mode);
    for (char c : addr7) { put(c); }
    put(ack);
    put(label[0]);
    put(label[1]);
    put(bid);
    if (!text.empty()) {
        put(0x02);
        for (char c : text) { put(c); }
    }
    put(etb ? 0x17 : 0x03);
    uint16_t crc = crc16(b.bytes.data(), b.bytes.size());
    b.bcs[0] = (uint8_t)(crc & 0xFF);
    b.bcs[1] = (uint8_t)(crc >> 8);
    return b;
}

// Full on-air bit sequence: prekey, bit sync, SYN SYN SOH, block, BCS, DEL
static std::vector<int> onAirBits(const RawBlock& b) {
    std::vector<uint8_t> bytes;
    for (int i = 0; i < 16; i++) { bytes.push_back(0xFF); } // pre-key (all ones)
    bytes.push_back(withParity('+'));
    bytes.push_back(withParity('*'));
    bytes.push_back(0x16);
    bytes.push_back(0x16);
    bytes.push_back(0x01);
    bytes.insert(bytes.end(), b.bytes.begin(), b.bytes.end());
    bytes.push_back(b.bcs[0]);
    bytes.push_back(b.bcs[1]);
    bytes.push_back(0x7F);
    std::vector<int> bits;
    for (uint8_t v : bytes) {
        for (int i = 0; i < 8; i++) { bits.push_back((v >> i) & 1); }
    }
    return bits;
}

struct SignalParams {
    double fs = 24000.0;
    double baud = 2400.0;
    double timingOffset = 0.0;   // fraction of a bit
    double carrierOffsetHz = 0.0;
    double modIndex = 0.5;
    double amplitude = 0.3;
    bool sameIsHighTone = true;  // tone convention
    double snrDb = 100.0;        // carrier power / noise power over the full sample rate
    double leadSilence = 0.05;   // seconds of noise before
    double tailSilence = 0.05;
};

// MSK as continuous-phase FSK on an 1800 Hz audio subcarrier, AM on a complex carrier.
// The phase steps +-90 deg per bit: one tone when the bit repeats, the other when it changes.
static void appendSignal(std::vector<std::complex<float>>& out, const std::vector<int>& bits,
                         const SignalParams& p, std::mt19937& rng) {
    std::normal_distribution<double> gauss(0.0, 1.0);
    double noiseSigma = p.amplitude / std::pow(10.0, p.snrDb / 20.0) / std::sqrt(2.0);
    std::uniform_real_distribution<double> uni(0.0, 2.0 * PI);
    double rfPhase0 = uni(rng);
    double subPhase0 = uni(rng);

    auto noise = [&]() { return std::complex<float>((float)(noiseSigma * gauss(rng)), (float)(noiseSigma * gauss(rng))); };

    size_t lead = (size_t)(p.leadSilence * p.fs);
    for (size_t i = 0; i < lead; i++) { out.push_back(noise()); }

    // Phase at the start of each bit
    std::vector<double> theta(bits.size() + 1, 0.0);
    std::vector<double> step(bits.size(), 0.0);
    int prev = 1;
    for (size_t k = 0; k < bits.size(); k++) {
        bool same = (bits[k] == prev);
        double s = (same == p.sameIsHighTone) ? PI / 2 : -PI / 2;
        step[k] = s;
        theta[k + 1] = theta[k] + s;
        prev = bits[k];
    }

    double dur = (bits.size() - p.timingOffset) / p.baud;
    size_t n = (size_t)(dur * p.fs);
    for (size_t i = 0; i < n; i++) {
        double t = i / p.fs;
        double bt = t * p.baud + p.timingOffset;
        size_t k = (size_t)bt;
        if (k >= bits.size()) { break; }
        double frac = bt - k;
        double th = theta[k] + frac * step[k];
        double audio = std::cos(2.0 * PI * 1800.0 * t + th + subPhase0);
        double env = p.amplitude * (1.0 + p.modIndex * audio);
        double ph = 2.0 * PI * p.carrierOffsetHz * t + rfPhase0;
        out.push_back(std::complex<float>((float)(env * std::cos(ph)), (float)(env * std::sin(ph))) + noise());
    }

    size_t tail = (size_t)(p.tailSilence * p.fs);
    for (size_t i = 0; i < tail; i++) { out.push_back(noise()); }
}

static std::vector<Message> runDemod(const std::vector<std::complex<float>>& sig, double fs = 24000.0) {
    Demodulator d(fs);
    std::vector<Message> got;
    d.onMessage = [&](const Message& m) { got.push_back(m); };
    // Feed in uneven chunks like a real stream
    size_t pos = 0;
    size_t chunk = 731;
    while (pos < sig.size()) {
        size_t n = std::min(chunk, sig.size() - pos);
        d.process(sig.data() + pos, (int)n);
        pos += n;
        chunk = (chunk * 7 + 13) % 2000 + 100;
    }
    d.flush();
    return got;
}

static void testCrc() {
    printf("CRC and parity\n");
    uint8_t one = 1;
    CHECK(crc16(&one, 1) == 0x1189); // matches the standard reflected CCITT table
    RawBlock b = makeBlock('2', ".N123AB", 0x15, "H1", 'A', "HELLO");
    uint16_t c = crc16(b.bytes.data(), b.bytes.size());
    CHECK(crc16(b.bcs, 2, c) == 0);
    CHECK(oddParity(0x16));
    CHECK(oddParity(0x83));
    CHECK(oddParity(0x97));
    CHECK(!oddParity(0x03));
}

static void testParse() {
    printf("Block parsing\n");
    Message m;
    // Uplink with NAK and text
    RawBlock up = makeBlock('2', ".N123AB", 0x15, "H1", 'A', "TEST UPLINK\r\nLINE 2");
    CHECK(decodeBlock(up, m) == BlockResult::OK);
    CHECK(m.mode == '2');
    CHECK(m.registration == "N123AB");
    CHECK(m.ack == '!');
    CHECK(m.label == "H1");
    CHECK(m.blockId == 'A');
    CHECK(!m.downlink);
    CHECK(m.text == "TEST UPLINK\r\nLINE 2");
    CHECK(!m.moreToFollow);

    // Downlink: message number + flight id come first in the text
    RawBlock dn = makeBlock('2', ".G-ABCD", 'A', "5Z", '3', "M01ABA0123/POS N51.5 W000.4", true);
    CHECK(decodeBlock(dn, m) == BlockResult::OK);
    CHECK(m.registration == "G-ABCD");
    CHECK(m.downlink);
    CHECK(m.msgNo == "M01A");
    CHECK(m.flightId == "BA0123");
    CHECK(m.text == "/POS N51.5 W000.4");
    CHECK(m.moreToFollow);

    // Empty block (ETX right after block id), e.g. a general response
    RawBlock empty = makeBlock('2', ".N123AB", 0x15, "_\x7f", '2', "");
    CHECK(decodeBlock(empty, m) == BlockResult::OK);
    CHECK(m.label == "_d");
    CHECK(m.text.empty());

    // JSON escapes control characters
    decodeBlock(up, m);
    std::string j = m.toJson();
    CHECK(j.find("\\r\\n") != std::string::npos);
    CHECK(j.find("\"reg\":\"N123AB\"") != std::string::npos);
}

static void testCorrection() {
    printf("Error correction\n");
    Message m;
    RawBlock good = makeBlock('2', ".N123AB", 'A', "H1", '1', "M01AXX0001CORRECTION TEST");

    RawBlock b = good;
    b.bytes[20] ^= 0x04; // one data bit
    CHECK(decodeBlock(b, m) == BlockResult::CORRECTED);
    CHECK(m.correctedBits == 1);
    CHECK(m.text == "CORRECTION TEST");

    b = good;
    b.bcs[1] ^= 0x10; // one BCS bit
    CHECK(decodeBlock(b, m) == BlockResult::CORRECTED);

    b = good;
    b.bytes[14] ^= 0x01;
    b.bytes[25] ^= 0x40; // two data bits in different bytes
    CHECK(decodeBlock(b, m) == BlockResult::CORRECTED);
    CHECK(m.correctedBits == 2);

    b = good;
    b.bytes[14] ^= 0x01;
    b.bytes[18] ^= 0x01;
    b.bytes[25] ^= 0x40; // three: give up
    CHECK(decodeBlock(b, m) != BlockResult::OK && decodeBlock(b, m) != BlockResult::CORRECTED);

    b = good;
    b.bytes.resize(10);
    CHECK(decodeBlock(b, m) == BlockResult::TOO_SHORT);
}

static void testCleanSignal() {
    printf("Clean signal: timing offsets, both tone conventions, carrier offset\n");
    std::mt19937 rng(1);
    RawBlock b = makeBlock('2', ".G-ABCD", 'A', "H1", '4', "M02ABA0456HELLO FROM THE TEST GENERATOR 0123456789");
    auto bits = onAirBits(b);
    int ok = 0, total = 0;
    for (int conv = 0; conv < 2; conv++) {
        for (int k = 0; k < 10; k++) {
            SignalParams p;
            p.sameIsHighTone = (conv == 0);
            p.timingOffset = k / 10.0 + 0.037;
            p.carrierOffsetHz = (k - 5) * 400.0;
            std::vector<std::complex<float>> sig;
            appendSignal(sig, bits, p, rng);
            auto got = runDemod(sig);
            total++;
            if (got.size() == 1 && got[0].text == "HELLO FROM THE TEST GENERATOR 0123456789" &&
                got[0].flightId == "BA0456" && got[0].correctedBits == 0) {
                ok++;
            }
            else {
                printf("  conv=%d offset=%.3f: got %zu messages\n", conv, p.timingOffset, got.size());
            }
        }
    }
    printf("  %d/%d decoded exactly once with no corrections\n", ok, total);
    CHECK(ok == total);
}

static void testBackToBack() {
    printf("Several messages in one stream\n");
    std::mt19937 rng(2);
    std::vector<std::complex<float>> sig;
    std::vector<std::string> texts;
    for (int i = 0; i < 5; i++) {
        std::string t = "M0" + std::to_string(i) + "AUA0" + std::to_string(100 + i) + "MESSAGE NUMBER " + std::to_string(i);
        RawBlock b = makeBlock('2', ".N1000" + std::to_string(i), 'A', "H1", (char)('0' + i), t);
        SignalParams p;
        p.snrDb = 30.0;
        p.timingOffset = 0.13 * i;
        p.leadSilence = 0.02 + 0.01 * i;
        appendSignal(sig, onAirBits(b), p, rng);
    }
    auto got = runDemod(sig);
    printf("  decoded %zu of 5\n", got.size());
    CHECK(got.size() == 5);
    for (size_t i = 0; i < got.size() && i < 5; i++) {
        CHECK(got[i].text == "MESSAGE NUMBER " + std::to_string(i));
    }
}

static void testNoiseSweep() {
    printf("Noise sweep (carrier-to-noise over 24 kHz, 30 messages each)\n");
    std::mt19937 rng(3);
    RawBlock b = makeBlock('2', ".N123AB", 'A', "H1", '7', "M03AAA0777THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG 123");
    auto bits = onAirBits(b);
    for (double snr : { 25.0, 20.0, 17.0, 15.0, 13.0, 11.0, 9.0 }) {
        int ok = 0, wrong = 0;
        for (int i = 0; i < 30; i++) {
            SignalParams p;
            p.snrDb = snr;
            p.timingOffset = (i % 10) / 10.0;
            p.carrierOffsetHz = 700.0;
            std::vector<std::complex<float>> sig;
            appendSignal(sig, bits, p, rng);
            auto got = runDemod(sig);
            for (auto& m : got) {
                if (m.text == "THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG 123") { ok++; }
                else { wrong++; }
            }
        }
        printf("  C/N %5.1f dB: %2d/30 decoded, %d wrong\n", snr, ok, wrong);
        CHECK(wrong == 0);
        if (snr >= 20.0) { CHECK(ok == 30); }
    }
}

static void testNoiseOnly() {
    printf("Noise only (60 s): no false messages\n");
    std::mt19937 rng(4);
    std::normal_distribution<double> gauss(0.0, 0.05);
    std::vector<std::complex<float>> sig(24000 * 60);
    for (auto& s : sig) { s = std::complex<float>((float)gauss(rng), (float)gauss(rng)); }
    auto got = runDemod(sig);
    printf("  %zu false messages\n", got.size());
    CHECK(got.empty());
}

int main() {
    testCrc();
    testParse();
    testCorrection();
    testCleanSignal();
    testBackToBack();
    testNoiseSweep();
    testNoiseOnly();
    if (failures) {
        printf("\n%d check(s) FAILED\n", failures);
        return 1;
    }
    printf("\nAll checks passed\n");
    return 0;
}
