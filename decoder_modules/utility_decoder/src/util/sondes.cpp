#include "sondes.h"
#include <bitset>
#include <cstring>

namespace util {
    namespace sonde {
        static int updateM10(int c, uint8_t b) {
            int c1 = c & 0xFF;
            b = (uint8_t)((b >> 1) | ((b & 1) << 7));
            b ^= (b >> 2) & 0xFF;
            int t6 = (c & 1) ^ ((c >> 2) & 1) ^ ((c >> 4) & 1);
            int t7 = ((c >> 1) & 1) ^ ((c >> 3) & 1) ^ ((c >> 5) & 1);
            int t = (c & 0x3F) | (t6 << 6) | (t7 << 7);
            int s = (c >> 7) & 0xFF;
            s ^= (s >> 2) & 0xFF;
            int c0 = b ^ t ^ s;
            return ((c1 << 8) | c0) & 0xFFFF;
        }
        uint16_t checkM10(const uint8_t* b, int n) {
            int cs = 0;
            for (int i = 0; i < n; i++) { cs = updateM10(cs, b[i]); }
            return (uint16_t)cs;
        }

        // The 32-symbol sync header before an M10/M20 frame (rs1729)
        static const char* MXX_SYNC = "11001100110011001010011001001100";
        // DFM header 0x45CF as Manchester symbols ("01" = 1)
        static const char* DFM_SYNC = "10011010100110010101101001010101";

        std::vector<uint8_t> mxxSymbols(const std::vector<uint8_t>& frame) {
            std::vector<uint8_t> s;
            for (int i = 0; i < 40; i++) { s.push_back((uint8_t)(i & 1)); }   // carrier wobble before the sync
            for (const char* p = MXX_SYNC; *p; p++) { s.push_back((uint8_t)(*p - '0')); }
            for (uint8_t v : frame) {
                for (int i = 7; i >= 0; i--) {
                    uint8_t a = s.back() ^ 1, b = ((v >> i) & 1) ? a ^ 1 : a;   // biphase-mark
                    s.push_back(a);
                    s.push_back(b);
                }
            }
            for (int i = 0; i < 16; i++) { s.push_back(s.back() ^ 1); }
            return s;
        }

        // Hamming (8,4) as in dfm09mod.c: 4 data bits, then parity d1^d2^d3, d0^d2^d3, d0^d1^d3, d0^d1^d2
        static void hamEnc(uint8_t nib, uint8_t* c) {
            uint8_t d[4] = { (uint8_t)((nib >> 3) & 1), (uint8_t)((nib >> 2) & 1), (uint8_t)((nib >> 1) & 1), (uint8_t)(nib & 1) };
            for (int i = 0; i < 4; i++) { c[i] = d[i]; }
            c[4] = d[1] ^ d[2] ^ d[3];
            c[5] = d[0] ^ d[2] ^ d[3];
            c[6] = d[0] ^ d[1] ^ d[3];
            c[7] = d[0] ^ d[1] ^ d[2];
        }
        static int hamDec(uint8_t* c) {
            static const uint8_t H[4][8] = { { 0, 1, 1, 1, 1, 0, 0, 0 }, { 1, 0, 1, 1, 0, 1, 0, 0 }, { 1, 1, 0, 1, 0, 0, 1, 0 }, { 1, 1, 1, 0, 0, 0, 0, 1 } };
            static const uint8_t He[8] = { 0x7, 0xB, 0xD, 0xE, 0x8, 0x4, 0x2, 0x1 };
            int syn = 0;
            for (int i = 0; i < 4; i++) {
                int v = 0;
                for (int j = 0; j < 8; j++) { v ^= H[i][j] & c[j]; }
                syn = syn << 1 | v;
            }
            if (!syn) { return 0; }
            for (int j = 0; j < 8; j++) {
                if (He[j] == syn) {
                    c[j] ^= 1;
                    return 1;
                }
            }
            return -1;
        }
        // Interleaving: the code bits of L codewords are sent bit 0 of each codeword first
        static void interleave(const std::vector<uint8_t>& nibs, std::vector<uint8_t>& bits) {
            int L = (int)nibs.size();
            std::vector<uint8_t> code((size_t)L * 8);
            for (int i = 0; i < L; i++) { hamEnc(nibs[i], &code[(size_t)8 * i]); }
            for (int j = 0; j < 8; j++) {
                for (int i = 0; i < L; i++) { bits.push_back(code[(size_t)8 * i + j]); }
            }
        }

        std::vector<uint8_t> dfmBlock(int id, uint32_t a, uint16_t b) {
            std::vector<uint8_t> n(13, 0);
            for (int i = 0; i < 8; i++) { n[i] = (uint8_t)((a >> (28 - 4 * i)) & 15); }
            for (int i = 0; i < 4; i++) { n[8 + i] = (uint8_t)((b >> (12 - 4 * i)) & 15); }
            n[12] = (uint8_t)id;
            return n;
        }

        std::vector<uint8_t> dfmSymbols(const std::vector<uint8_t>& conf7, const std::vector<uint8_t>& dat1, const std::vector<uint8_t>& dat2) {
            std::vector<uint8_t> bits;
            interleave(conf7, bits);
            interleave(dat1, bits);
            interleave(dat2, bits);
            std::vector<uint8_t> s;
            for (const char* p = DFM_SYNC; *p; p++) { s.push_back((uint8_t)(*p - '0')); }
            for (uint8_t b : bits) {
                s.push_back(b ? 0 : 1);
                s.push_back(b ? 1 : 0);
            }
            return s;
        }

        static uint16_t crcImet(const uint8_t* b, int n) {
            uint16_t r = 0x1D0F;
            for (int i = 0; i < n; i++) {
                r ^= (uint16_t)(b[i] << 8);
                for (int k = 0; k < 8; k++) { r = (r & 0x8000) ? (uint16_t)((r << 1) ^ 0x1021) : (uint16_t)(r << 1); }
            }
            return r;
        }

        std::vector<uint8_t> imetGps(float lat, float lon, int altM, int sats, int h, int m, int s) {
            std::vector<uint8_t> p(18, 0);
            p[0] = 0x01;
            p[1] = 0x02;
            memcpy(&p[2], &lat, 4);
            memcpy(&p[6], &lon, 4);
            int a = altM + 5000;
            p[10] = (uint8_t)a;
            p[11] = (uint8_t)(a >> 8);
            p[12] = (uint8_t)sats;
            p[13] = (uint8_t)h;
            p[14] = (uint8_t)m;
            p[15] = (uint8_t)s;
            uint16_t c = crcImet(p.data(), 16);
            p[16] = (uint8_t)(c >> 8);
            p[17] = (uint8_t)c;
            return p;
        }

        std::vector<int> uartBits(const std::vector<uint8_t>& bytes) {
            std::vector<int> b;
            for (uint8_t v : bytes) {
                b.push_back(0);
                for (int i = 0; i < 8; i++) { b.push_back((v >> i) & 1); }
                b.push_back(1);
            }
            return b;
        }

        static double rd32(const uint8_t* b) { return (double)(int32_t)((uint32_t)b[0] << 24 | b[1] << 16 | b[2] << 8 | b[3]); }
    }

    using namespace sonde;

    static int pc(uint64_t v) { return (int)std::bitset<64>(v).count(); }

    // ---- Symbol slicer ---------------------------------------------------------------------------------

    SymbolSlicer::SymbolSlicer(double rate, double symRate, double cutoffHz) : sps(rate / symRate), fm(rate) {
        for (auto& b : lp) { b.lowpass(cutoffHz, rate); }
        reset();
    }

    void SymbolSlicer::reset() {
        fm.reset();
        for (auto& b : lp) { b.reset(); }
        dc = 0;
        phase = 0;
        prev = 0;
    }

    int SymbolSlicer::push(cf x) {
        double v = lp[1].step(lp[0].step(fm.step(x)));
        dc += (v - dc) * (1.0 / (sps * 64));
        int d = v > dc ? 1 : 0;
        if (d != prev) {
            double err = phase < 0.5 ? phase : phase - 1.0;
            phase -= 0.25 * err;
            if (phase < 0) { phase += 1.0; }
        }
        prev = d;
        double before = phase;
        phase += 1.0 / sps;
        if (phase >= 1.0) { phase -= 1.0; }
        if (before < 0.5 && (phase >= 0.5 || phase < before)) { return d; }
        return -1;
    }

    // ---- M10 / M20 -------------------------------------------------------------------------------------

    MxxMode::MxxMode(bool m20) : m20(m20), slicer(96000.0, m20 ? 19200.0 : 19230.0, 14000.0) { reset(); }

    void MxxMode::reset() {
        slicer.reset();
        sh = 0;
        sym.clear();
        inFrame = false;
    }

    void MxxMode::process(const cf* iq, int n) {
        static uint64_t syncBits = 0;
        if (!syncBits) {
            for (const char* p = sonde::MXX_SYNC; *p; p++) { syncBits = syncBits << 1 | (uint64_t)(*p - '0'); }
        }
        const uint64_t mask = 0xFFFFFFFFull;
        int flen = m20 ? 0x46 : 0x65;
        for (int i = 0; i < n; i++) {
            int s = slicer.push(iq[i]);
            if (s < 0) { continue; }
            if (inFrame) {
                sym.push_back((uint8_t)(s ^ (inverted ? 1 : 0)));
                if ((int)sym.size() == flen * 16) {
                    frame();
                    inFrame = false;
                }
                continue;
            }
            sh = (sh << 1 | (uint64_t)s) & mask;
            int errs = pc((sh ^ syncBits) & mask), errsInv = pc((sh ^ ~syncBits) & mask);
            if (errs <= 2 || errsInv <= 2) {
                inFrame = true;
                inverted = errsInv < errs;
                sym.clear();
            }
        }
    }

    void MxxMode::frame() {
        std::vector<uint8_t> b(sym.size() / 16, 0);
        for (size_t k = 0; k < sym.size() / 2; k++) {
            if (sym[2 * k] ^ sym[2 * k + 1]) { b[k / 8] |= (uint8_t)(0x80 >> (k % 8)); }
        }
        int flen = m20 ? 0x45 : 0x64;
        if (b.size() < (size_t)flen + 1 || b[0] != flen) { return; }
        uint16_t cs = checkM10(b.data(), flen - 1);
        if (cs != (uint16_t)(b[flen - 1] << 8 | b[flen])) { return; }
        frames++;
        double lat, lon, alt;
        std::string sn, type;
        if (!m20) {
            const double B60B60 = (double)(1 << 30) / 90.0;
            lat = rd32(&b[0x0E]) / B60B60;
            lon = rd32(&b[0x12]) / B60B60;
            alt = rd32(&b[0x16]) / 1000.0;
            unsigned w = b[0x5D + 3] | (b[0x5D + 4] << 8);
            sn = fmt("%1X%02u %1X %1u%04u", (b[0x5D + 2] >> 4) & 0xF, b[0x5D + 2] & 0xF, b[0x5D] & 0xF, (w >> 13) & 7, w & 0x1FFF);
            type = b[1] == 0xAF ? "M10+" : "M10";
        }
        else {
            lat = rd32(&b[0x1C]) / 1e6;
            lon = rd32(&b[0x20]) / 1e6;
            alt = ((b[0x08] << 16) | (b[0x09] << 8) | b[0x0A]) / 100.0;
            uint32_t s24 = (uint32_t)b[0x14] << 16 | b[0x13] << 8 | b[0x12];
            int ym = s24 & 0x7F;
            sn = fmt("%u%02u-%u-%u%04u", ym / 12, ym % 12 + 1, ((s24 >> 7) & 7) + 1, (s24 >> 23) & 1, (s24 >> 10) & 0x1FFF);
            type = "M20";
        }
        last = fmt("%s %s: %.5f, %.5f, %.0f m", type.c_str(), sn.c_str(), lat, lon, alt);
        // A frame a second: report the first and then every 10th
        if (shown == 0 || frames % 10 == 0) {
            shown++;
            emit("Radiosonde", type + " " + sn, fmt("%.5f, %.5f, %.0f m", lat, lon, alt));
        }
    }

    std::string MxxMode::status() { return frames ? fmt("%d frames; %s", frames, last.c_str()) : "Searching for the frame header"; }

    // ---- DFM -------------------------------------------------------------------------------------------

    DfmMode::DfmMode() : slicer(50000.0, 5000.0, 4000.0) { reset(); }

    void DfmMode::reset() {
        slicer.reset();
        sh = 0;
        sym.clear();
        inFrame = false;
        got = 0;
    }

    void DfmMode::process(const cf* iq, int n) {
        static uint64_t syncBits = 0;
        if (!syncBits) {
            for (const char* p = sonde::DFM_SYNC; *p; p++) { syncBits = syncBits << 1 | (uint64_t)(*p - '0'); }
        }
        const uint64_t mask = 0xFFFFFFFFull;
        for (int i = 0; i < n; i++) {
            int s = slicer.push(iq[i]);
            if (s < 0) { continue; }
            if (inFrame) {
                sym.push_back((uint8_t)(s ^ (inverted ? 1 : 0)));
                if (sym.size() == 264 * 2) {
                    frame();
                    inFrame = false;
                }
                continue;
            }
            sh = (sh << 1 | (uint64_t)s) & mask;
            int errs = pc((sh ^ syncBits) & mask), errsInv = pc((sh ^ ~syncBits) & mask);
            if (errs <= 2 || errsInv <= 2) {
                inFrame = true;
                inverted = errsInv < errs;
                sym.clear();
            }
        }
    }

    void DfmMode::frame() {
        std::vector<uint8_t> bits(264);
        for (size_t k = 0; k < 264; k++) { bits[k] = sym[2 * k + 1]; }   // Manchester: second half
        frames++;
        auto block = [&](int at, int L, std::vector<uint8_t>& nibs) {
            std::vector<uint8_t> code((size_t)L * 8);
            for (int j = 0; j < 8; j++) {
                for (int i = 0; i < L; i++) { code[(size_t)8 * i + j] = bits[(size_t)at + L * j + i]; }
            }
            nibs.clear();
            for (int i = 0; i < L; i++) {
                if (hamDec(&code[(size_t)8 * i]) < 0) { return false; }
                nibs.push_back((uint8_t)(code[8 * i] << 3 | code[8 * i + 1] << 2 | code[8 * i + 2] << 1 | code[8 * i + 3]));
            }
            return true;
        };
        std::vector<uint8_t> nib;
        if (block(56, 13, nib)) { dataBlock(nib); }
        if (block(160, 13, nib)) { dataBlock(nib); }
    }

    void DfmMode::dataBlock(const std::vector<uint8_t>& n) {
        int id = n[12];
        uint32_t a = 0;
        for (int i = 0; i < 8; i++) { a = a << 4 | n[i]; }
        if (id == 0) {
            int mode = (int)((a >> 8) & 0xFF);   // bits 16-23
            if (mode > 1 && mode < 5) { posMode = mode; }
        }
        int latId = posMode <= 2 ? 2 : 1;
        if (id == latId) {
            lat = (int32_t)a / 1e7;
            got |= 1;
        }
        if (id == latId + 1) {
            lon = (int32_t)a / 1e7;
            got |= 2;
        }
        if (id == latId + 2) {
            alt = (int32_t)a / 1e2;
            got |= 4;
        }
        if (id == 8 && got == 7) {
            int year = (int)(a >> 20), mon = (int)((a >> 16) & 15), day = (int)((a >> 11) & 31), h = (int)((a >> 6) & 31), mi = (int)(a & 63);
            fixes++;
            last = fmt("%.5f, %.5f, %.0f m", lat, lon, alt);
            if (fixes == 1 || fixes % 10 == 0) {
                emit("Radiosonde", "DFM", last + fmt(" at %04d-%02d-%02d %02d:%02d UTC", year, mon, day, h, mi));
            }
            got = 0;
        }
    }

    std::string DfmMode::status() { return frames ? fmt("%d frames, %d positions; %s", frames, fixes, last.c_str()) : "Searching for the frame header"; }

    // ---- iMet ------------------------------------------------------------------------------------------

    ImetMode::ImetMode() : fm(48000.0), afsk(48000.0, 2200.0) { reset(); }

    void ImetMode::reset() {
        fm.reset();
        afsk.reset();
        state = -1;
        nbits = 0;
        buf.clear();
    }

    void ImetMode::process(const cf* iq, int n) {
        for (int i = 0; i < n; i++) {
            int b = afsk.push(fm.step(iq[i]));
            if (b < 0) { continue; }
            // UART: a 0 after idle 1s starts a byte; 8 data bits LSB first; a 1 stop bit
            if (state < 0) {
                if (b == 0) {
                    state = 0;
                    cur = 0;
                    nbits = 0;
                }
                continue;
            }
            if (nbits < 8) {
                cur |= (unsigned)b << nbits;
                nbits++;
                continue;
            }
            if (b == 1) { byte((uint8_t)cur); }
            state = -1;
        }
    }

    void ImetMode::byte(uint8_t v) {
        buf.push_back(v);
        if (buf.size() > 64) { buf.erase(buf.begin()); }
        // A GPS packet: SOH 0x01, ID 0x02, 14 bytes, CRC (18 bytes)
        if (buf.size() < 18) { return; }
        const uint8_t* p = &buf[buf.size() - 18];
        if (p[0] != 0x01 || p[1] != 0x02) { return; }
        if (crcImet(p, 16) != (uint16_t)(p[16] << 8 | p[17])) { return; }
        float lat, lon;
        memcpy(&lat, p + 2, 4);
        memcpy(&lon, p + 6, 4);
        int alt = (p[11] << 8 | p[10]) - 5000;
        packets++;
        last = fmt("%.5f, %.5f, %d m, %d satellites, %02d:%02d:%02d", lat, lon, alt, p[12], p[13], p[14], p[15]);
        if (shown == 0 || packets % 10 == 0) {
            shown++;
            emit("Radiosonde", "iMet", last);
        }
        buf.clear();
    }

    std::string ImetMode::status() { return packets ? fmt("%d GPS packets; %s", packets, last.c_str()) : "Listening for 1200 Bd packets"; }
}
