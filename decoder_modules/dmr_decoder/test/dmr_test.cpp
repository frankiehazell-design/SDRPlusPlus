// Tests for the DMR / dPMR / NXDN metadata decoder.
// Builds on-air frames with the module's own channel coding, modulates them as 4FSK and checks what comes out.
#include "dmr/coding.h"
#include "dmr/fsk4.h"
#include "dmr/receiver.h"
#include "dmr/ysf.h"
#include "dmr/nxdn.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <string>

using namespace dmr;
typedef std::complex<float> cf;

static int failures = 0;
#define CHECK(c, ...)                         \
    do {                                      \
        if (!(c)) {                           \
            printf("FAIL %s:%d: ", __FILE__, __LINE__); \
            printf(__VA_ARGS__);              \
            printf("\n");                     \
            failures++;                       \
        }                                     \
    } while (0)

static std::mt19937 rng(1234);

// ---------------- Modulator ----------------
struct Mod {
    int sps;
    double hzPerUnit;   // deviation for a +1 symbol
    std::vector<float> rrc;
    double phase = 0;
    Mod(int sps, double hzPerUnit) : sps(sps), hzPerUnit(hzPerUnit) { rrc = rrcTaps(sps, 0.2, 8); }
    void run(const std::vector<int>& sym, std::vector<cf>& out, double offsetHz = 0) {
        std::vector<float> up(sym.size() * sps + rrc.size(), 0.0f);
        for (size_t i = 0; i < sym.size(); i++) { up[i * sps] = (float)sym[i] * sps; }
        for (size_t n = 0; n < sym.size() * sps; n++) {
            float v = 0;
            for (size_t k = 0; k < rrc.size(); k++) {
                if (n >= k) { v += up[n - k] * rrc[k]; }
            }
            phase += 2 * 3.14159265358979 * (v * hzPerUnit + offsetHz) / SAMPLE_RATE;
            out.push_back(cf((float)std::cos(phase), (float)std::sin(phase)));
        }
    }
};

static void addNoise(std::vector<cf>& s, double snrDb) {
    std::normal_distribution<float> g(0.0f, 1.0f);
    // SNR in the 12.5 kHz channel; noise is spread over 48 kHz
    float sigma = (float)std::sqrt(std::pow(10.0, -snrDb / 10.0) * (48000.0 / 12500.0) / 2.0);
    for (auto& v : s) { v += cf(g(rng) * sigma, g(rng) * sigma); }
}

static int dibitToSym(int d) { return d == 1 ? 3 : d == 0 ? 1 : d == 2 ? -1 : -3; }
static void pushBits(std::vector<int>& sym, const uint8_t* bits, int n) {
    for (int i = 0; i + 1 < n; i += 2) { sym.push_back(dibitToSym((bits[i] << 1) | bits[i + 1])); }
}
static void randomSyms(std::vector<int>& sym, int n) {
    for (int i = 0; i < n; i++) { sym.push_back(dibitToSym((int)(rng() & 3))); }
}

// ---------------- DMR frames ----------------
static const char* SYNC_HEX[8] = { "755FD7DF75F7", "DFF57D75DF5D", "7F7D5DD57DFD", "D5D7F77FD757",
                                   "5D577F7757FF", "F7FDD5DDFD55", "7DFFD5F55D5F", "D7557F5FF7F5" };
enum { S_BS_VOICE, S_BS_DATA, S_MS_VOICE, S_MS_DATA, S_DMO1_VOICE, S_DMO1_DATA, S_DMO2_VOICE, S_DMO2_DATA };

static void syncBits(int which, uint8_t* out48) {
    const char* h = SYNC_HEX[which];
    for (int i = 0; i < 12; i++) {
        int v = (h[i] >= 'A') ? h[i] - 'A' + 10 : h[i] - '0';
        for (int b = 0; b < 4; b++) { out48[i * 4 + b] = (uint8_t)((v >> (3 - b)) & 1); }
    }
}

struct Burst { uint8_t b[264]; };

static Burst dataBurst(int sync, int cc, int dataType, const std::vector<uint8_t>& bytes12) {
    Burst x;
    auto info = bytesToBits(bytes12.data(), 12);
    auto enc = bptc196Encode(info);
    memcpy(x.b, enc.data(), 98);
    memcpy(x.b + 166, enc.data() + 98, 98);
    uint32_t st = golay2087Encode((uint8_t)((cc << 4) | dataType));
    for (int i = 0; i < 10; i++) { x.b[98 + i] = (st >> (19 - i)) & 1; }
    for (int i = 0; i < 10; i++) { x.b[156 + i] = (st >> (9 - i)) & 1; }
    syncBits(sync, x.b + 108);
    return x;
}

static std::vector<uint8_t> lcBytes(int flco, uint8_t so, uint32_t dst, uint32_t src) {
    return { (uint8_t)flco, 0, so, (uint8_t)(dst >> 16), (uint8_t)(dst >> 8), (uint8_t)dst, (uint8_t)(src >> 16), (uint8_t)(src >> 8), (uint8_t)src };
}

static std::vector<uint8_t> withRs(std::vector<uint8_t> lc, uint8_t mask) {
    uint8_t p[3];
    rs129Parity(lc.data(), p);
    for (int i = 0; i < 3; i++) { lc.push_back(p[i] ^ mask); }
    return lc;
}

static std::vector<uint8_t> withCrc(std::vector<uint8_t> d, uint16_t mask) {
    uint16_t c = crcCcitt(d.data(), 10) ^ mask;
    d.push_back((uint8_t)(c >> 8));
    d.push_back((uint8_t)c);
    return d;
}

// Voice bursts A-F of one superframe; embedded LC fragments in B-E
static std::vector<Burst> voiceSuperframe(int syncVoice, int cc, bool pi, const std::vector<uint8_t>& lc9) {
    std::vector<Burst> out;
    auto emb = embeddedLcEncode(lc9.data());
    for (int n = 0; n < 6; n++) {
        Burst x;
        for (int i = 0; i < 264; i++) { x.b[i] = (uint8_t)(rng() & 1); }   // stands in for AMBE+2 voice frames
        if (n == 0) { syncBits(syncVoice, x.b + 108); }
        else {
            int lcss = (n == 1) ? 1 : (n == 4) ? 2 : (n == 5) ? 0 : 3;
            uint8_t e[8] = { (uint8_t)((cc >> 3) & 1), (uint8_t)((cc >> 2) & 1), (uint8_t)((cc >> 1) & 1), (uint8_t)(cc & 1), (uint8_t)pi, (uint8_t)(lcss >> 1), (uint8_t)(lcss & 1), 0 };
            memcpy(x.b + 108, e, 8);
            if (n <= 4) { memcpy(x.b + 116, &emb[(n - 1) * 32], 32); }
        }
        out.push_back(x);
    }
    return out;
}

// A base station stream: slots interleave, each burst preceded by a 24-bit CACH carrying the slot number (TC)
struct BsStream {
    std::vector<Burst> slot[2];
    int idleCc = 1;
    std::vector<int> symbols() {
        std::vector<int> sym;
        size_t n = std::max(slot[0].size(), slot[1].size());
        for (size_t i = 0; i < n; i++) {
            for (int s = 0; s < 2; s++) {
                uint8_t cach[24] = {};
                for (int k = 0; k < 24; k++) { cach[k] = (uint8_t)(rng() & 1); }
                cach[4] = (uint8_t)s;   // TC
                pushBits(sym, cach, 24);
                if (i < slot[s].size()) { pushBits(sym, slot[s][i].b, 264); }
                else {
                    auto idle = dataBurst(S_BS_DATA, idleCc, 9, std::vector<uint8_t>(12, 0));
                    pushBits(sym, idle.b, 264);
                }
            }
        }
        return sym;
    }
};

// ---------------- NXDN frames ----------------
// sacch26 / facchA / facchB: optional 26-bit SACCH and 80-bit FACCH1 messages (nullptr = random voice bits)
static void nxdnFrame(std::vector<int>& sym, int lich7, const uint8_t* sacch26 = nullptr, const uint8_t* facchA = nullptr,
                      const uint8_t* facchB = nullptr) {
    // FSW
    for (int s : hexToSymbols("CDF59")) { sym.push_back(s); }
    int par = ((lich7 >> 6) ^ (lich7 >> 5) ^ (lich7 >> 4) ^ (lich7 >> 3)) & 1;
    int lich = (lich7 << 1) | par;
    uint8_t bits[364];
    for (int i = 0; i < 364; i++) { bits[i] = (uint8_t)(rng() & 1); }
    for (int i = 0; i < 8; i++) {
        bits[2 * i] = (uint8_t)((lich >> (7 - i)) & 1);
        bits[2 * i + 1] = 1;
    }
    if (sacch26) { nxdn::sacchEncode(sacch26, bits + 16); }
    if (facchA) { nxdn::facch1Encode(facchA, bits + 76); }
    if (facchB) { nxdn::facch1Encode(facchB, bits + 220); }
    uint8_t d[182];
    for (int i = 0; i < 182; i++) { d[i] = (uint8_t)((bits[2 * i] << 1) | bits[2 * i + 1]); }
    nxdn::scramble(d, 182);
    for (int i = 0; i < 182; i++) { sym.push_back(dibitToSym(d[i])); }
}

// Layer-3 voice call message (VCALL 0x01) or release (TX_REL 0x08)
static void nxdnCallMsg(uint8_t* m, int nBits, int type, uint32_t src, uint32_t dst, bool group, int cipher, bool emergency) {
    memset(m, 0, nBits);
    nxdn::putBits(m, 2, 6, type);
    nxdn::putBits(m, 8, 8, emergency ? 0x80 : 0);
    nxdn::putBits(m, 16, 3, group ? 1 : 4);
    nxdn::putBits(m, 24, 16, src);
    nxdn::putBits(m, 40, 16, dst);
    if (type == 0x01) { nxdn::putBits(m, 56, 2, cipher); }
}

// A call on an NXDN traffic channel: FACCH1 set-up (optional), voice frames with the call in the SACCH superframe, release
static void nxdnCall(std::vector<int>& sym, uint32_t src, uint32_t dst, bool group, int cipher, bool facchSetup) {
    int lichVoice = (1 << 5) | (2 << 3) | (0 << 1) | 1;   // RTCH, SACCH superframe, outbound
    uint8_t vcall[80], rel[80];
    nxdnCallMsg(vcall, 80, 0x01, src, dst, group, cipher, false);
    nxdnCallMsg(rel, 80, 0x08, src, dst, group, 0, false);
    if (facchSetup) {
        for (int f = 0; f < 2; f++) { nxdnFrame(sym, lichVoice, nullptr, vcall, vcall); }
    }
    for (int sf = 0; sf < 2; sf++) {
        for (int seg = 0; seg < 4; seg++) {
            uint8_t s[26];
            nxdn::putBits(s, 0, 2, 3 - seg);
            nxdn::putBits(s, 2, 6, 5);   // RAN
            memcpy(s + 8, vcall + 18 * seg, 18);
            nxdnFrame(sym, lichVoice, s);
        }
    }
    nxdnFrame(sym, lichVoice, nullptr, rel, rel);
}

// ---------------- dPMR frames ----------------
static int crc7(const uint8_t* bits, int n) {
    int crc = 0;
    for (int i = 0; i < n; i++) {
        int fb = ((crc >> 6) & 1) ^ bits[i];
        crc = (crc << 1) & 0x7F;
        if (fb) { crc ^= 0x09; }
    }
    return crc;
}

static void dpmrCch(std::vector<int>& sym, int frameNo, uint32_t chunk12, int version, bool emergency) {
    uint8_t d[48] = {};
    auto put = [&](int at, int n, uint32_t v) { for (int k = 0; k < n; k++) { d[at + k] = (v >> (n - 1 - k)) & 1; } };
    put(0, 2, frameNo);
    put(2, 12, chunk12);
    put(14, 3, 0);
    put(17, 2, version);
    put(19, 2, 0);
    put(21, 1, emergency);
    put(41, 7, 0);
    put(41, 7, crc7(d, 41));
    uint8_t di[72];
    for (int w = 0; w < 6; w++) {
        for (int k = 0; k < 8; k++) { di[w * 12 + k] = d[w * 8 + k]; }
        for (int k = 8; k < 12; k++) { di[w * 12 + k] = (uint8_t)(rng() & 1); }   // Hamming parity is not checked by the decoder
    }
    uint8_t ds[72];
    for (int r = 0; r < 6; r++) {
        for (int c = 0; c < 12; c++) { ds[c * 6 + r] = di[r * 12 + c]; }
    }
    int S[9] = { 1, 1, 1, 1, 1, 1, 1, 1, 1 };
    uint8_t tx[72];
    for (int i = 0; i < 72; i++) {
        tx[i] = ds[i] ^ S[0];
        int t = S[4] ^ S[0];
        for (int j = 0; j < 8; j++) { S[j] = S[j + 1]; }
        S[8] = t;
    }
    pushBits(sym, tx, 72);
}

static void dpmrCall(std::vector<int>& sym, uint32_t called, uint32_t own, int pairs, int version) {
    for (int s : hexToSymbols("57FF5F75D577")) { sym.push_back(s); }   // FS1 header
    randomSyms(sym, 168);
    for (int p = 0; p < pairs; p++) {
        int base = (p % 2) * 2;   // frames 0,1 carry the called ID, frames 2,3 the own ID
        uint32_t id = (base == 0) ? called : own;
        for (int s : hexToSymbols("5FF77D")) { sym.push_back(s); }
        dpmrCch(sym, base, id >> 12, version, false);
        randomSyms(sym, 144);
        randomSyms(sym, 12);   // colour code
        dpmrCch(sym, base + 1, id & 0xFFF, version, false);
        randomSyms(sym, 144);
    }
}

// ---------------- Helpers ----------------
struct Run {
    std::vector<Event> events;
    uint64_t dmr = 0, dpmr = 0, nxdn = 0, ysf = 0;
};

static Run decode(const std::vector<cf>& iq) {
    Receiver rx;
    Run r;
    rx.onEvent = [&](const Event& e) { r.events.push_back(e); };
    for (size_t i = 0; i < iq.size(); i += 4800) { rx.process(&iq[i], (int)std::min<size_t>(4800, iq.size() - i)); }
    std::vector<cf> tail(48000, cf(0, 0));
    rx.process(tail.data(), (int)tail.size());
    r.dmr = rx.dmrBursts;
    r.dpmr = rx.dpmrFrames;
    r.nxdn = rx.nxdnFrames;
    r.ysf = rx.ysfFrames;
    return r;
}

static const Event* find(const Run& r, const std::string& kind, int slot = -1) {
    for (const auto& e : r.events) {
        if (e.kind == kind && (slot < 0 || e.slot == slot)) { return &e; }
    }
    return nullptr;
}

static void printEvents(const Run& r) {
    for (const auto& e : r.events) {
        printf("    %6.2fs %-6s TS%d CC%-2d %-24s %s%u -> %s%u%s%s %s\n", e.time, protoName(e.proto), e.slot, e.colourCode, e.kind.c_str(), "", e.src, e.group ? "TG " : "", e.dst,
               e.encrypted ? " [encrypted]" : "", e.emergency ? " [EMERGENCY]" : "", e.detail.c_str());
    }
}

// ---------------- Tests ----------------
// YSF: sync, FICH, then 360 symbols of data (random here): 480 symbols, 100 ms
static void ysfFrame(std::vector<int>& sym, const ysf::Fich& f) {
    for (int d : hexToSymbols("D471C9634D")) { sym.push_back(d); }
    uint8_t b[4];
    ysf::fichPack(f, b);
    for (int d : ysf::fichEncode(b)) { sym.push_back(dibitToSym(d)); }
    randomSyms(sym, 360);
}

static void testYsf() {
    // Golay(24,12): up to 3 errors corrected
    int bad = 0;
    for (int t = 0; t < 2000; t++) {
        uint32_t d = rng() & 0xFFF, c = ysf::golay24Encode(d);
        int ne = t % 4;
        for (int k = 0; k < ne; k++) { c ^= 1u << (rng() % 24); }
        if (ysf::golay24Decode(c) != (int)d) { bad++; }
    }
    CHECK(bad == 0, "Golay(24,12): %d of 2000 wrong", bad);
    // A call: header, 10 voice frames, terminator
    ysf::Fich f;
    f.cm = 0;
    f.dt = 2;
    f.ft = 6;
    std::vector<int> sym;
    randomSyms(sym, 200);
    f.fi = 0;
    ysfFrame(sym, f);
    f.fi = 1;
    for (int i = 0; i < 10; i++) {
        f.fn = i % 7;
        ysfFrame(sym, f);
    }
    f.fi = 2;
    f.fn = 0;
    ysfFrame(sym, f);
    randomSyms(sym, 200);
    std::vector<cf> iq;
    Mod m(10, 600.0);
    m.run(sym, iq);
    addNoise(iq, 14.0);
    auto r = decode(iq);
    printEvents(r);
    const Event* h = find(r, "YSF Header");
    const Event* t = find(r, "YSF Terminator");
    CHECK(r.ysf >= 11, "YSF frames: %llu of 12", (unsigned long long)r.ysf);
    CHECK(h && h->detail.find("V/D mode 2") == 0 && h->detail.find("group (CQ)") != std::string::npos, "YSF header");
    CHECK(t != nullptr, "YSF terminator");
    CHECK(r.events.size() <= 4, "YSF: %zu events (not one per frame)", r.events.size());
    CHECK(r.dmr == 0 && r.nxdn == 0 && r.dpmr == 0, "DMR/NXDN/dPMR seen in YSF");
}

static void testCoding() {
    // Golay(20,8): published value for data 0x01, and correction of 3 errors in every codeword
    CHECK(golay2087Encode(1) == 0x018EB, "golay(1) = %05X", golay2087Encode(1));
    int bad = 0;
    for (int d = 0; d < 256; d++) {
        uint32_t cw = golay2087Encode((uint8_t)d);
        uint32_t e = (1u << (rng() % 20)) | (1u << (rng() % 20)) | (1u << (rng() % 20));
        if (golay2087Decode(cw ^ e) != d) { bad++; }
    }
    CHECK(bad == 0, "golay failed to correct %d words", bad);

    // RS(12,9): the codeword must vanish at alpha, alpha^2, alpha^3 (generator roots)
    uint8_t lc[9] = { 0x00, 0x10, 0x20, 0x00, 0x0C, 0x30, 0x2F, 0x9B, 0xE5 }, p[3];
    rs129Parity(lc, p);
    uint8_t exp[256], lg[256];
    int x = 1;
    for (int i = 0; i < 255; i++) { exp[i] = (uint8_t)x; lg[x] = (uint8_t)i; x <<= 1; if (x & 0x100) { x ^= 0x11D; } }
    auto mul = [&](uint8_t a, uint8_t b) -> uint8_t { return (a && b) ? exp[(lg[a] + lg[b]) % 255] : 0; };
    uint8_t cw[12];
    memcpy(cw, lc, 9);
    memcpy(cw + 9, p, 3);
    for (int root = 1; root <= 3; root++) {
        uint8_t acc = 0;
        for (int i = 0; i < 12; i++) { acc = mul(acc, exp[root]) ^ cw[i]; }
        CHECK(acc == 0, "RS codeword is not zero at alpha^%d", root);
    }
    printf("  RS(12,9) parity of the dmr_utils3 vector, header-masked: %02X %02X %02X\n", p[0] ^ 0x96, p[1] ^ 0x96, p[2] ^ 0x96);

    // BPTC(196,96): round trip, and one error per row corrected
    std::vector<uint8_t> info(96);
    for (auto& b : info) { b = (uint8_t)(rng() & 1); }
    auto tx = bptc196Encode(info);
    CHECK(tx[0] == 0, "reserved bit");
    bool clean = false;
    auto back = bptc196Decode(tx.data(), nullptr, &clean);
    CHECK(back == info && clean, "BPTC round trip");
    std::vector<uint8_t> rx = tx;
    for (int k = 0; k < 5; k++) { rx[(size_t)(rng() % 196)] ^= 1; }
    int fixes = 0;
    back = bptc196Decode(rx.data(), &fixes, &clean);
    printf("  BPTC with 5 random errors: %s after %d corrections\n", (back == info && clean) ? "recovered" : "not recovered", fixes);
    rx = tx;
    rx[17] ^= 1;
    back = bptc196Decode(rx.data(), &fixes, &clean);
    CHECK(back == info && clean && fixes >= 1, "BPTC single error");

    // Embedded LC round trip and checksum
    auto l = lcBytes(0, 0, 2351, 2341234);
    auto e = embeddedLcEncode(l.data());
    uint8_t got[9];
    CHECK(embeddedLcDecode(e, got) && memcmp(got, l.data(), 9) == 0, "embedded LC round trip");
    e[3] ^= 1;
    CHECK(!embeddedLcDecode(e, got) || memcmp(got, l.data(), 9) != 0, "embedded LC error not noticed");

    // LC parse
    auto pl = parseLc(lcBytes(3, 0xC0, 1234567, 7654321).data());
    CHECK(!pl.group && pl.emergency && pl.privacy && pl.dst == 1234567 && pl.src == 7654321, "LC parse");

    CHECK(dpmrIdString(0) == "0000000", "dpmr id 0");
}

// A repeater: TS1 has a group call with header, voice and terminator; TS2 has a preamble CSBK and a data header
static std::vector<cf> dmrRepeaterSignal(double offsetHz = 0) {
    BsStream bs;
    int cc = 1;
    bs.slot[0].push_back(dataBurst(S_BS_DATA, cc, 1, withRs(lcBytes(0, 0x00, 2351, 2341234), 0x96)));
    for (int s = 0; s < 4; s++) {
        auto sf = voiceSuperframe(S_BS_VOICE, cc, false, lcBytes(0, 0x00, 2351, 2341234));
        bs.slot[0].insert(bs.slot[0].end(), sf.begin(), sf.end());
    }
    bs.slot[0].push_back(dataBurst(S_BS_DATA, cc, 2, withRs(lcBytes(0, 0x00, 2351, 2341234), 0x99)));
    for (int i = 0; i < 6; i++) { bs.slot[1].push_back(dataBurst(S_BS_DATA, cc, 9, std::vector<uint8_t>(12, 0))); }
    // CSBK preamble (opcode 0x3D), individual, to 3100 from 2345678
    bs.slot[1].push_back(dataBurst(S_BS_DATA, cc, 3, withCrc({ 0x3D, 0x00, 0x80, 0x01, 0x00, 0x0C, 0x1C, 0x23, 0xCA, 0xCE }, 0xA5A5)));
    // Data header: unconfirmed data, individual, to 3100 from 2345678
    bs.slot[1].push_back(dataBurst(S_BS_DATA, cc, 6, withCrc({ 0x02, 0x00, 0x00, 0x0C, 0x1C, 0x23, 0xCA, 0xCE, 0x01, 0x00 }, 0xCCCC)));
    std::vector<int> sym;
    randomSyms(sym, 200);
    auto s = bs.symbols();
    sym.insert(sym.end(), s.begin(), s.end());
    std::vector<cf> iq;
    Mod m(10, 648.0);
    m.run(sym, iq, offsetHz);
    return iq;
}

static void testDmrRepeater() {
    auto iq = dmrRepeaterSignal();
    auto r = decode(iq);
    printEvents(r);
    const Event* st = find(r, "Call start", 1);
    CHECK(st && st->src == 2341234 && st->dst == 2351 && st->group && st->colourCode == 1 && !st->encrypted, "TS1 call start");
    const Event* en = find(r, "Call end", 1);
    CHECK(en && en->src == 2341234 && en->detail.find("terminator") != std::string::npos, "TS1 terminator");
    const Event* pre = find(r, "Preamble", 2);
    CHECK(pre && pre->src == 2345678 && pre->dst == 3100, "TS2 CSBK preamble");
    const Event* dh = find(r, "Data header", 2);
    CHECK(dh && dh->src == 2345678 && dh->dst == 3100 && !dh->group && dh->detail == "Unconfirmed data", "TS2 data header");
    CHECK(r.dmr > 20, "bursts counted: %llu", (unsigned long long)r.dmr);
    CHECK(r.nxdn == 0 && r.dpmr == 0, "other protocols seen in DMR: nxdn %llu dpmr %llu", (unsigned long long)r.nxdn, (unsigned long long)r.dpmr);
}

// Joining mid-call: no header, IDs come from the embedded LC; the PI bit marks it encrypted
static void testLateEntryEncrypted() {
    BsStream bs;
    int cc = 7;
    bs.idleCc = cc;
    for (int i = 0; i < 2; i++) { bs.slot[1].push_back(dataBurst(S_BS_DATA, cc, 9, std::vector<uint8_t>(12, 0))); }
    for (int s = 0; s < 4; s++) {
        auto sf = voiceSuperframe(S_BS_VOICE, cc, true, lcBytes(3, 0x40, 5551212, 2340001));
        bs.slot[1].insert(bs.slot[1].end(), sf.begin(), sf.end());
    }
    std::vector<int> sym;
    randomSyms(sym, 200);
    auto s = bs.symbols();
    sym.insert(sym.end(), s.begin(), s.end());
    std::vector<cf> iq;
    Mod m(10, 648.0);
    m.run(sym, iq);
    auto r = decode(iq);
    printEvents(r);
    const Event* le = find(r, "Call (late entry)", 2);
    CHECK(le && le->src == 2340001 && le->dst == 5551212 && !le->group && le->encrypted, "late entry, private, encrypted");
    CHECK(find(r, "Call end", 2) != nullptr, "call end after timeout");
}

// Direct mode (simplex) uses its own sync words that carry the timeslot
static void testDirectMode() {
    std::vector<int> sym;
    randomSyms(sym, 200);
    auto pushBurst = [&](const Burst& b) {
        randomSyms(sym, 12);   // a direct-mode transmitter sends nothing useful in the CACH position
        pushBits(sym, b.b, 264);
        randomSyms(sym, 144);   // the other slot is silent (here: noise-like symbols)
    };
    pushBurst(dataBurst(S_DMO1_DATA, 3, 1, withRs(lcBytes(0, 0x80, 9, 2350099), 0x96)));
    for (int s = 0; s < 3; s++) {
        for (const auto& b : voiceSuperframe(S_DMO1_VOICE, 3, false, lcBytes(0, 0x80, 9, 2350099))) { pushBurst(b); }
    }
    pushBurst(dataBurst(S_DMO1_DATA, 3, 2, withRs(lcBytes(0, 0x80, 9, 2350099), 0x99)));
    std::vector<cf> iq;
    Mod m(10, 648.0);
    m.run(sym, iq);
    auto r = decode(iq);
    printEvents(r);
    const Event* st = find(r, "Call start", 1);
    CHECK(st && st->src == 2350099 && st->dst == 9 && st->emergency && st->colourCode == 3, "direct-mode emergency call on TS1");
    CHECK(find(r, "Call end", 1) != nullptr, "direct-mode terminator");
}

static void testNxdn() {
    for (int rate = 0; rate < 2; rate++) {
        std::vector<int> sym;
        randomSyms(sym, 100);
        int lich7 = (2 << 5) | (3 << 3) | (0 << 1) | 1;   // RDCH, outbound
        for (int f = 0; f < 12; f++) { nxdnFrame(sym, lich7); }
        std::vector<cf> iq;
        Mod m(rate == 0 ? 20 : 10, rate == 0 ? 350.0 : 800.0);
        m.run(sym, iq);
        auto r = decode(iq);
        printEvents(r);
        CHECK(r.nxdn >= 10, "NXDN%s frames: %llu of 12", rate == 0 ? "48" : "96", (unsigned long long)r.nxdn);
        const Event* e = find(r, "Direct (RDCH)");
        CHECK(e && e->proto == (rate == 0 ? Proto::NXDN48 : Proto::NXDN96), "NXDN%s LICH", rate == 0 ? "48" : "96");
        CHECK(r.dmr == 0 && r.dpmr == 0, "DMR/dPMR seen in NXDN: %llu %llu", (unsigned long long)r.dmr, (unsigned long long)r.dpmr);
    }
}

static void testNxdnCoding() {
    int ok = 0, okF = 0;
    for (int t = 0; t < 200; t++) {
        uint8_t in[26], ch[60], out[26];
        for (auto& b : in) { b = (uint8_t)(rng() & 1); }
        nxdn::sacchEncode(in, ch);
        for (int e = 0; e < 3; e++) { ch[rng() % 60] ^= 1; }
        if (nxdn::sacchDecode(ch, out) && memcmp(in, out, 26) == 0) { ok++; }
        uint8_t fin[80], fch[144], fout[80];
        for (auto& b : fin) { b = (uint8_t)(rng() & 1); }
        nxdn::facch1Encode(fin, fch);
        for (int e = 0; e < 3; e++) { fch[rng() % 144] ^= 1; }
        if (nxdn::facch1Decode(fch, fout) && memcmp(fin, fout, 80) == 0) { okF++; }
    }
    printf("  SACCH with 3 bit errors: %d/200, FACCH1 with 3 bit errors: %d/200\n", ok, okF);
    CHECK(ok >= 185 && okF >= 180, "NXDN Viterbi correction");
    int falsePass = 0;
    for (int t = 0; t < 2000; t++) {
        uint8_t ch[144], out[80];
        for (auto& b : ch) { b = (uint8_t)(rng() & 1); }
        if (nxdn::facch1Decode(ch, out)) { falsePass++; }
    }
    CHECK(falsePass <= 3, "random FACCH1 passing CRC-12: %d/2000", falsePass);
}

static void testNxdnCalls() {
    for (int rate = 0; rate < 2; rate++) {
        const char* rn = rate == 0 ? "48" : "96";
        std::vector<int> sym;
        randomSyms(sym, 100);
        nxdnCall(sym, 1234, 56, true, 0, true);      // group call with FACCH1 set-up
        randomSyms(sym, 2000);
        nxdnCall(sym, 4321, 777, false, 3, false);   // late entry: private AES call, SACCH only
        std::vector<cf> iq;
        Mod m(rate == 0 ? 20 : 10, rate == 0 ? 350.0 : 800.0);
        m.run(sym, iq);
        auto r = decode(iq);
        printEvents(r);
        const Event* a = nullptr;
        const Event* b = nullptr;
        const Event* rel = nullptr;
        int calls = 0;
        for (const auto& e : r.events) {
            if (e.kind == "Voice call" && e.src == 1234) { a = a ? a : &e; }
            if (e.kind == "Voice call" && e.src == 4321) { b = b ? b : &e; }
            if (e.kind == "Voice call") { calls++; }
            if (e.kind == "Release" && e.src == 1234) { rel = &e; }
        }
        CHECK(a && a->dst == 56 && a->group && !a->encrypted && a->detail.find("FACCH1") != std::string::npos, "NXDN%s group call from FACCH1", rn);
        CHECK(b && b->dst == 777 && !b->group && b->encrypted && b->detail.find("SACCH") != std::string::npos, "NXDN%s private AES call from SACCH", rn);
        CHECK(calls == 2, "NXDN%s: %d voice call events, expected 2", rn, calls);
        int rels = 0;
        for (const auto& e : r.events) { rels += e.kind == "Release"; }
        CHECK(rel != nullptr && rels == 2, "NXDN%s release reported once per call (%d)", rn, rels);
    }
}

static void testDpmr() {
    std::vector<int> sym;
    randomSyms(sym, 100);
    uint32_t called = 1464100 * 1 + 14641 * 2 + 121 * 3 + 4, own = 1464100 * 2 + 1331 * 5 + 9;
    dpmrCall(sym, called, own, 6, 0);
    std::vector<cf> iq;
    Mod m(20, 350.0);
    m.run(sym, iq);
    auto r = decode(iq);
    printEvents(r);
    const Event* e = find(r, "Call start");
    CHECK(e && e->proto == Proto::DPMR && e->dst == called && e->src == own && !e->encrypted, "dPMR call IDs");
    CHECK(dpmrIdString(called) == "1020304", "dPMR id string %s", dpmrIdString(called).c_str());
    CHECK(r.dmr == 0 && r.nxdn == 0, "DMR/NXDN seen in dPMR: %llu %llu", (unsigned long long)r.dmr, (unsigned long long)r.nxdn);

    std::vector<int> sym2;
    randomSyms(sym2, 100);
    dpmrCall(sym2, called, own, 6, 3);
    std::vector<cf> iq2;
    Mod m2(20, 350.0);
    m2.run(sym2, iq2);
    auto r2 = decode(iq2);
    const Event* e2 = find(r2, "Call start");
    CHECK(e2 && e2->encrypted, "dPMR scrambled call flagged");
}

static void testNoise() {
    std::vector<cf> iq(48000 * 20, cf(0, 0));
    addNoise(iq, -100);   // receiver noise only
    for (auto& v : iq) { v *= 0.01f; }
    auto r = decode(iq);
    printEvents(r);
    CHECK(r.events.empty() && r.dmr == 0 && r.nxdn == 0 && r.dpmr == 0, "20 s of noise gave %zu events, dmr %llu nxdn %llu dpmr %llu", r.events.size(),
          (unsigned long long)r.dmr, (unsigned long long)r.nxdn, (unsigned long long)r.dpmr);
}

static void testSensitivity() {
    printf("  Sensitivity (DMR repeater signal, %d trials per point):\n", 10);
    int ok12 = 0;
    for (double snr : { 15.0, 12.0, 9.0, 6.0 }) {
        int calls = 0, bursts = 0, csbk = 0;
        for (int t = 0; t < 10; t++) {
            auto iq = dmrRepeaterSignal(t % 2 ? 300.0 : -300.0);
            addNoise(iq, snr);
            auto r = decode(iq);
            const Event* st = find(r, "Call start", 1);
            if (st && st->src == 2341234 && st->dst == 2351) { calls++; }
            if (find(r, "Preamble", 2)) { csbk++; }
            bursts += (int)r.dmr;
            for (const auto& e : r.events) {
                if (e.hasIds && e.src != 2341234 && e.src != 2345678) { CHECK(false, "wrong ID %u at %.0f dB", e.src, snr); }
            }
        }
        printf("    %4.0f dB: call header %d/10, CSBK %d/10, bursts %d per run\n", snr, calls, csbk, bursts / 10);
        if (snr == 12.0) { ok12 = calls; }
    }
    CHECK(ok12 >= 9, "call header at 12 dB: %d/10", ok12);
}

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
        int16_t s[2] = { (int16_t)std::clamp(v.real() * 32767.0f, -32767.0f, 32767.0f), (int16_t)std::clamp(v.imag() * 32767.0f, -32767.0f, 32767.0f) };
        fwrite(s, 2, 2, f);
    }
    fclose(f);
    return true;
}

int main(int argc, char** argv) {
    if (argc > 2 && std::string(argv[1]) == "--wav") {
        // 240 kHz recording, the signals at the centre: a DMR repeater, then an NXDN48 and a dPMR call
        std::vector<cf> base;
        for (int k = 0; k < 3; k++) {
            auto d = dmrRepeaterSignal();
            base.insert(base.end(), d.begin(), d.end());
            base.resize(base.size() + 24000, cf(0, 0));
        }
        std::vector<int> sym;
        nxdnCall(sym, 1234, 56, true, 0, true);
        nxdnCall(sym, 1234, 56, true, 0, false);
        Mod mn(20, 350.0);
        mn.run(sym, base);
        base.resize(base.size() + 24000, cf(0, 0));
        sym.clear();
        dpmrCall(sym, 1464100 + 29282 + 363 + 4, 2928200 + 6655 + 9, 10, 0);
        Mod md(20, 350.0);
        md.run(sym, base);
        addNoise(base, 25);
        // Upsample 48 -> 240 kHz by 5 (linear interpolation is fine at this oversampling)
        std::vector<cf> out;
        for (size_t i = 0; i + 1 < base.size(); i++) {
            for (int k = 0; k < 5; k++) { out.push_back((base[i] * (5.0f - k) + base[i + 1] * (float)k) * (0.5f / 5.0f)); }
        }
        std::string path = std::string(argv[2]) + "/dmr_test_439000000Hz.wav";
        bool ok = writeWav(path, out, 240000);
        printf("%s %s\n", ok ? "wrote" : "could not write", path.c_str());
        return ok ? 0 : 1;
    }
    printf("coding\n");
    testCoding();
    printf("DMR repeater\n");
    testDmrRepeater();
    printf("DMR late entry, encrypted\n");
    testLateEntryEncrypted();
    printf("DMR direct mode\n");
    testDirectMode();
    printf("NXDN\n");
    testNxdn();
    testNxdnCoding();
    testNxdnCalls();
    printf("YSF\n");
    testYsf();
    printf("dPMR\n");
    testDpmr();
    printf("noise\n");
    testNoise();
    printf("sensitivity\n");
    testSensitivity();
    printf(failures ? "%d FAILED\n" : "all passed\n", failures);
    return failures ? 1 : 0;
}
