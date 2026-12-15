#include "vdl2.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace vdl2 {
    static const double PI = 3.14159265358979323846;
    // Symbol value (3 bits, first-sent bit in the MSB) for each phase change of k * 45 degrees
    static const uint8_t GRAY[8] = { 0, 1, 3, 2, 6, 7, 5, 4 };
    // Synchronisation sequence: cumulative phase in 45 degree steps (dumpvdl2 demod.c)
    static const int PREAMBLE[16] = { 0, 3, -3, 1, 1, 2, 0, 4, -3, 4, -2, 3, 1, -2, -3, 0 };
    static const uint16_t LFSR_IV = 0x6959;

    // ---- GF(256) and Reed-Solomon (255,249), field x^8+x^7+x^2+x+1, first root a^120 --------------------
    namespace rs {
        static const int FCR = 120;
        static uint8_t EXP[512];
        static int LOG[256];
        static uint8_t GEN[NROOTS + 1];   // generator, GEN[NROOTS] = 1 (monic), GEN[i] = coefficient of x^i
        static bool ready = false, primitive = false;

        static void init() {
            if (ready) { return; }
            int x = 1;
            bool seen[256] = { false };
            primitive = true;
            for (int i = 0; i < 255; i++) {
                EXP[i] = (uint8_t)x;
                if (seen[x]) { primitive = false; }
                seen[x] = true;
                LOG[x] = i;
                x <<= 1;
                if (x & 0x100) { x ^= 0x187; }
            }
            for (int i = 255; i < 512; i++) { EXP[i] = EXP[i - 255]; }
            LOG[0] = -1;
            // GEN(x) = product over j of (x + a^(FCR + j))
            uint8_t g[NROOTS + 1] = { 1 };
            int deg = 0;
            for (int j = 0; j < NROOTS; j++) {
                uint8_t root = EXP[(FCR + j) % 255];
                uint8_t ng[NROOTS + 1] = { 0 };
                for (int i = 0; i <= deg; i++) {
                    ng[i + 1] ^= g[i];   // x * g
                    if (g[i]) { ng[i] ^= EXP[(LOG[g[i]] + LOG[root]) % 255]; }
                }
                deg++;
                std::copy(ng, ng + NROOTS + 1, g);
            }
            std::copy(g, g + NROOTS + 1, GEN);
            ready = true;
        }

        static inline uint8_t mul(uint8_t a, uint8_t b) { return (a && b) ? EXP[LOG[a] + LOG[b]] : 0; }
        static inline uint8_t inv(uint8_t a) { return EXP[255 - LOG[a]]; }
        static inline uint8_t pw(int e) { return EXP[((e % 255) + 255) % 255]; }

        bool fieldOk() {
            init();
            return primitive;
        }

        void encode(const uint8_t* data, uint8_t* parity) {
            init();
            uint8_t r[NROOTS] = { 0 };   // r[i] = coefficient of x^i of the remainder
            for (int i = 0; i < K; i++) {
                uint8_t fb = data[i] ^ r[NROOTS - 1];
                for (int j = NROOTS - 1; j > 0; j--) { r[j] = r[j - 1] ^ mul(fb, GEN[j]); }
                r[0] = mul(fb, GEN[0]);
            }
            for (int j = 0; j < NROOTS; j++) { parity[j] = r[NROOTS - 1 - j]; }   // highest power first
        }

        int decode(uint8_t* c, const std::vector<int>& erasures) {
            init();
            // Position i holds the coefficient of x^(254 - i)
            uint8_t S[NROOTS];
            bool clean = true;
            for (int j = 0; j < NROOTS; j++) {
                uint8_t a = pw(FCR + j), s = 0;
                for (int i = 0; i < N; i++) { s = mul(s, a) ^ c[i]; }
                S[j] = s;
                if (s) { clean = false; }
            }
            if (clean) { return 0; }
            int e = (int)erasures.size();
            if (e > NROOTS) { return -1; }
            // Erasure locator, then Berlekamp-Massey continuing from it
            uint8_t lambda[NROOTS + 2] = { 1 }, B[NROOTS + 2], T[NROOTS + 2];
            for (int k = 0; k < e; k++) {
                uint8_t X = pw(254 - erasures[k]);
                for (int i = std::min(k + 1, NROOTS); i > 0; i--) { lambda[i] ^= mul(lambda[i - 1], X); }
            }
            std::copy(lambda, lambda + NROOTS + 2, B);
            int L = e;
            for (int r = e; r < NROOTS; r++) {
                uint8_t delta = 0;
                for (int i = 0; i <= r; i++) { delta ^= mul(lambda[i], S[r - i]); }
                if (!delta) {
                    for (int i = NROOTS + 1; i > 0; i--) { B[i] = B[i - 1]; }
                    B[0] = 0;
                    continue;
                }
                T[0] = lambda[0];
                for (int i = 1; i < NROOTS + 2; i++) { T[i] = lambda[i] ^ mul(delta, B[i - 1]); }
                if (2 * L <= r + e) {
                    L = r + 1 + e - L;
                    uint8_t di = inv(delta);
                    for (int i = 0; i < NROOTS + 2; i++) { B[i] = mul(lambda[i], di); }
                }
                else {
                    for (int i = NROOTS + 1; i > 0; i--) { B[i] = B[i - 1]; }
                    B[0] = 0;
                }
                std::copy(T, T + NROOTS + 2, lambda);
            }
            int deg = 0;
            for (int i = 0; i < NROOTS + 2; i++) {
                if (lambda[i]) { deg = i; }
            }
            if (deg == 0 || deg > NROOTS) { return -1; }
            // Error evaluator: omega = S * lambda mod x^NROOTS
            uint8_t omega[NROOTS] = { 0 };
            for (int i = 0; i < NROOTS; i++) {
                for (int j = 0; j <= i; j++) { omega[i] ^= mul(S[j], lambda[i - j]); }
            }
            // Chien search and Forney
            std::vector<int> pos;
            std::vector<uint8_t> val;
            for (int i = 0; i < N; i++) {
                int le = 254 - i;   // X = a^le, evaluate at X^-1
                uint8_t xinv = pw(-le), v = 0, xp = 1;
                for (int k = 0; k <= deg; k++) {
                    v ^= mul(lambda[k], xp);
                    xp = mul(xp, xinv);
                }
                if (v) { continue; }
                uint8_t num = 0, den = 0;
                xp = 1;
                for (int k = 0; k < NROOTS; k++) {
                    num ^= mul(omega[k], xp);
                    xp = mul(xp, xinv);
                }
                xp = 1;   // lambda'(x) = sum of odd terms lambda_k x^(k-1)
                for (int k = 1; k <= deg; k += 2) {
                    den ^= mul(lambda[k], xp);
                    xp = mul(xp, mul(xinv, xinv));
                }
                if (!den) { return -1; }
                uint8_t y = mul(mul(num, inv(den)), pw(le * (1 - FCR)));
                pos.push_back(i);
                val.push_back(y);
            }
            if ((int)pos.size() != deg) { return -1; }
            int fixed = 0;
            for (size_t k = 0; k < pos.size(); k++) {
                if (val[k]) {
                    c[pos[k]] ^= val[k];
                    fixed++;
                }
            }
            return fixed;
        }
    }

    int fecOctetCount(int len) {
        if (len < 3) { return 0; }
        if (len < 31) { return 2; }
        if (len < 68) { return 4; }
        return 6;
    }

    // ---- Header: 3 reserved bits, 17-bit length (least significant bit sent first), 5 check bits ------
    static const uint32_t H[5] = { 0b0000000011111111111110000, 0b0011111100001111111101000, 0b1100011100110000111100100,
                                   0b1101101101010011001100010, 0b0110100111100101010100001 };

    static int parity32(uint32_t v) {
        v ^= v >> 16;
        v ^= v >> 8;
        v ^= v >> 4;
        v ^= v >> 2;
        v ^= v >> 1;
        return v & 1;
    }

    static uint32_t reverseBits(uint32_t v, int n) {
        uint32_t r = 0;
        for (int i = 0; i < n; i++) { r |= ((v >> i) & 1) << (n - 1 - i); }
        return r;
    }

    static int syndrome(uint32_t w) {
        int s = 0;
        for (int i = 0; i < 5; i++) { s |= parity32(w & H[i]) << (4 - i); }
        return s;
    }

    uint32_t headerEncode(uint32_t len) {
        uint32_t w = (reverseBits(len & 0x1FFFF, 17) << 5);
        for (int i = 0; i < 5; i++) { w |= (uint32_t)parity32(w & H[i]) << (4 - i); }   // H rows end in an identity
        return w;
    }

    bool headerDecode(uint32_t w, uint32_t& len, int& corrected) {
        w &= 0x1FFFFFF & ~(7u << 22);   // reserved bits are always zero
        corrected = 0;
        int s = syndrome(w);
        if (s) {
            int hit = -1;
            for (int b = 0; b < 25; b++) {
                if (syndrome(1u << b) == s) {
                    hit = b;
                    break;
                }
            }
            if (hit < 0 || hit >= 22) { return false; }
            w ^= 1u << hit;
            corrected = 1;
        }
        len = reverseBits((w >> 5) & 0x1FFFF, 17);
        uint32_t maxLen = corrected ? 0x1FFF : 0x3FFF;
        return len >= 104 && len <= maxLen;   // at least one minimal frame with its flags
    }

    static uint16_t crcRaw(const uint8_t* p, size_t n, uint16_t crc) {
        for (size_t i = 0; i < n; i++) {
            crc ^= p[i];
            for (int b = 0; b < 8; b++) { crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0x8408) : (uint16_t)(crc >> 1); }
        }
        return crc;
    }

    uint16_t fcs(const uint8_t* p, size_t n) { return (uint16_t)~crcRaw(p, n, 0xFFFF); }

    // ---- AVLC -----------------------------------------------------------------------------------------
    static uint32_t parseAddr(const uint8_t* b) {
        uint32_t v = (uint32_t)(b[0] >> 1) | ((uint32_t)b[1] << 6) | ((uint32_t)b[2] << 13) | ((uint32_t)(b[3] & 0xFE) << 20);
        return reverseBits(v & 0x0FFFFFFF, 28);
    }

    static void putAddr(uint8_t* b, uint32_t addr, int type, bool status) {
        uint32_t r = reverseBits((status ? 1u << 27 : 0) | ((uint32_t)(type & 7) << 24) | (addr & 0xFFFFFF), 28);
        for (int i = 0; i < 4; i++) { b[i] = (uint8_t)(((r >> (7 * i)) & 0x7F) << 1); }
    }

    std::string addrTypeName(int t) {
        switch (t) {
        case ADDR_AIRCRAFT: return "Aircraft";
        case ADDR_GS_ADM: return "Ground station";
        case ADDR_GS_DEL: return "Ground station";
        case ADDR_ALL: return "All";
        default: return "Reserved";
        }
    }

    static void lenientAcars(const std::vector<uint8_t>& raw, acars::Message& m) {
        std::vector<char> t;
        for (uint8_t b : raw) { t.push_back((char)(b & 0x7F)); }
        m = acars::Message();
        if (t.size() < 13) { return; }
        m.mode = t[0];
        for (size_t i = 1; i < 8; i++) {
            if (t[i] != '.') { m.registration += t[i]; }
        }
        m.ack = t[8] == 0x15 ? '!' : t[8];
        m.label = std::string(1, t[9]) + std::string(1, t[10] == 0x7F ? 'd' : t[10]);
        m.blockId = t[11];
        m.downlink = m.blockId >= '0' && m.blockId <= '9';
        size_t end = t.size();
        while (end > 12 && t[end - 1] != 0x03 && t[end - 1] != 0x17) { end--; }
        if (end > 12) { end--; }
        if (t[12] == 0x02) {
            size_t k = 13;
            if (m.downlink) {
                for (int i = 0; i < 4 && k < end; i++, k++) { m.msgNo += t[k]; }
                for (int i = 0; i < 6 && k < end; i++, k++) { m.flightId += t[k]; }
            }
            if (k < end) { m.text.assign(t.begin() + k, t.begin() + end); }
        }
    }

    bool parseAvlc(const std::vector<uint8_t>& b, Frame& f) {
        if (b.size() < 11) { return false; }
        if (crcRaw(b.data(), b.size(), 0xFFFF) != 0xF0B8) { return false; }
        uint32_t d = parseAddr(&b[0]), s = parseAddr(&b[4]);
        f.dst = d & 0xFFFFFF;
        f.dstType = (d >> 24) & 7;
        f.onGround = (d >> 27) & 1;
        f.src = s & 0xFFFFFF;
        f.srcType = (s >> 24) & 7;
        f.response = (s >> 27) & 1;
        uint8_t c = b[8];
        bool infoOk = false;
        if ((c & 1) == 0) {
            f.control = "I";
            infoOk = true;
        }
        else if ((c & 3) == 1) {
            static const char* sf[] = { "S RR", "S RNR", "S REJ", "S SREJ" };
            f.control = sf[(c >> 2) & 3];
        }
        else {
            switch (c & 0xEF) {
            case 0x03: f.control = "UI"; infoOk = true; break;
            case 0x0F: f.control = "DM"; break;
            case 0x43: f.control = "DISC"; break;
            case 0x63: f.control = "UA"; break;
            case 0x87: f.control = "FRMR"; break;
            case 0xAF: f.control = "XID"; break;
            case 0xE3: f.control = "TEST"; break;
            default: f.control = "U ?"; break;
            }
        }
        f.info.assign(b.begin() + 9, b.end() - 2);
        f.isAcars = false;
        if (infoOk && f.info.size() > 3 + 13 && f.info[0] == 0xFF && f.info[1] == 0xFF && f.info[2] == 0x01) {
            f.isAcars = true;
            std::vector<uint8_t> blk(f.info.begin() + 3, f.info.end());
            size_t e = 12;
            while (e < blk.size() && blk[e] != 0x83 && blk[e] != 0x97) { e++; }
            acars::RawBlock rb;
            bool ok = false;
            if (e + 2 < blk.size() + 0 && e < blk.size()) {
                rb.bytes.assign(blk.begin(), blk.begin() + e + 1);
                rb.bcs[0] = blk[e + 1];
                rb.bcs[1] = blk[e + 2];
                auto r = acars::decodeBlock(rb, f.acars);
                ok = (r == acars::BlockResult::OK || r == acars::BlockResult::CORRECTED);
            }
            f.acarsCrcOk = ok;
            if (!ok) { lenientAcars(e < blk.size() ? std::vector<uint8_t>(blk.begin(), blk.begin() + e + 1) : blk, f.acars); }
        }
        return true;
    }

    std::string describe(const Frame& f) {
        char b[160];
        bool down = f.srcType == ADDR_AIRCRAFT;
        snprintf(b, sizeof(b), "%06X (%s) -> %06X (%s) %s%s", f.src, addrTypeName(f.srcType).c_str(), f.dst, addrTypeName(f.dstType).c_str(),
                 f.control.c_str(), down ? "" : (f.onGround ? ", aircraft on ground" : ""));
        std::string s = b;
        if (f.isAcars) {
            const auto& m = f.acars;
            s += " | ACARS " + m.registration + " label " + m.label;
            if (!m.flightId.empty()) { s += " flight " + m.flightId; }
            if (!m.text.empty()) {
                std::string t = m.text;
                std::replace(t.begin(), t.end(), '\r', ' ');
                std::replace(t.begin(), t.end(), '\n', ' ');
                s += ": " + t;
            }
            if (!f.acarsCrcOk) { s += " (ACARS CRC not confirmed)"; }
        }
        else if (!f.info.empty()) { s += " | " + std::to_string(f.info.size()) + " bytes"; }
        return s;
    }

    // ---- Receiver -------------------------------------------------------------------------------------
    Receiver::Receiver() {
        // Low-pass: windowed sinc, 7.5 kHz cut-off (the signal is about +/- 8.4 kHz wide)
        const int NT = 41;
        taps.resize(NT);
        double fc = 10000.0 / FS, sum = 0;
        for (int i = 0; i < NT; i++) {
            double m = i - (NT - 1) / 2.0;
            double s = m == 0 ? 2 * fc : sin(2 * PI * fc * m) / (PI * m);
            double w = 0.42 - 0.5 * cos(2 * PI * i / (NT - 1)) + 0.08 * cos(4 * PI * i / (NT - 1));
            taps[i] = (float)(s * w);
            sum += s * w;
        }
        for (auto& t : taps) { t = (float)(t / sum); }
        pref.resize(16);
        for (int k = 1; k < 16; k++) {
            double ph = (PREAMBLE[k] - PREAMBLE[k - 1]) * PI / 4;
            pref[k] = cf((float)cos(ph), (float)-sin(ph));
        }
        reset();
    }

    void Receiver::reset() {
        hist.assign(taps.size() * 2, 0);
        hi = 0;
        y.assign(RING, 0);
        d.assign(RING, 0);
        ns = 0;
        peakAt = -1;
        peakMetric = 0;
        inBurst = false;
        nf = 0;
    }

    void Receiver::process(const cf* iq, int n) {
        const int NT = (int)taps.size();
        for (int i = 0; i < n; i++) {
            hist[hi] = hist[hi + NT] = iq[i];
            hi = (hi + 1) % NT;
            cf acc = 0;
            const cf* h = &hist[hi];   // oldest first
            for (int k = 0; k < NT; k++) { acc += h[k] * taps[NT - 1 - k]; }
            int64_t idx = ns++;
            y[idx & (RING - 1)] = acc;
            cf dd = acc * std::conj(y[(idx - SPS) & (RING - 1)]);
            d[idx & (RING - 1)] = dd;
            if (inBurst) { demodSymbols(); }
            else {
                float a = std::abs(dd);
                nf += (a < nf ? 0.002f : 0.00002f) * (a - nf);
                searchSync(idx);
            }
        }
    }

    void Receiver::searchSync(int64_t n) {
        if (n < 16 * SPS) { return; }
        cf C = 0;
        float A = 0;
        for (int k = 1; k < 16; k++) {
            const cf& v = d[(n - (15 - k) * SPS) & (RING - 1)];
            C += v * pref[k];
            A += std::abs(v);
        }
        float M = A > 0 ? std::abs(C) / A : 0;
        bool strong = A / 15 > 4.0f * nf;
        if (M > 0.85f && strong) {
            // The whole window must carry signal: at a burst's edges a few strong terms can fake a match
            int weak = 0;
            for (int k = 1; k < 16; k++) {
                if (std::abs(d[(n - (15 - k) * SPS) & (RING - 1)]) < 0.25f * A / 15) { weak++; }
            }
            strong = weak <= 2;
        }
        if (M > 0.85f && strong && (peakAt < 0 || M > peakMetric)) {
            peakAt = n;
            peakMetric = M;
            peakC = C;
        }
        if (peakAt >= 0 && n - peakAt >= SPS + SPS / 2) {   // a symbol later the true peak would have beaten it
            // Locked on the last preamble symbol: data symbols follow every SPS samples
            inBurst = true;
            w = std::arg(peakC) / SPS;
            t = (double)peakAt + SPS;
            prev = y[peakAt & (RING - 1)];
            lfsr = LFSR_IV;
            bitbuf.clear();
            needBits = 25;
            power = 0;
            symbols = 0;
            peakAt = -1;
            peakMetric = 0;
            bursts++;
            demodSymbols();
        }
    }

    void Receiver::demodSymbols() {
        auto at = [&](double tt) {
            int64_t i = (int64_t)floor(tt);
            float f = (float)(tt - i);
            return y[i & (RING - 1)] * (1 - f) + y[(i + 1) & (RING - 1)] * f;
        };
        while (inBurst && (double)(ns - 1) >= floor(t) + 1) {
            cf s = at(t), mid = at(t - SPS / 2.0);
            float dphi = std::arg(s * std::conj(prev)) - (float)(w * SPS);
            dphi = std::remainder(dphi, (float)(2 * PI));
            int k = (int)std::lround(dphi / (PI / 4));
            int idx = ((k % 8) + 8) % 8;
            float resid = dphi - (float)(k * PI / 4);
            w += 0.04 * resid / SPS;
            // Gardner timing error, normalised by the symbol energy
            float e = std::real((prev - s) * std::conj(mid)) / (std::norm(s) + std::norm(prev) + 1e-20f);
            t += SPS + std::clamp(0.3f * e, -0.5f, 0.5f);
            power += std::norm(s);
            symbols++;
            prev = s;
            if (debugSymbols && (int)debugSymbols->size() < 100000) { debugSymbols->push_back(idx); }
            bits(GRAY[idx]);
        }
    }

    void Receiver::bits(int v) {
        for (int i = 2; i >= 0 && inBurst; i--) {
            int b = (v >> i) & 1;
            int fb = ((lfsr >> 0) ^ (lfsr >> 14)) & 1;
            lfsr = (uint16_t)((lfsr >> 1) | (fb << 14));
            bitbuf.push_back((uint8_t)(b ^ fb));
            if (bitbuf.size() == 25 && needBits == 25) {
                uint32_t word = 0;
                for (int j = 0; j < 25; j++) { word |= (uint32_t)bitbuf[j] << (24 - j); }
                if (!headerDecode(word, dataLen, headerFixed)) {
                    badHeaders++;
                    inBurst = false;
                    return;
                }
                uint32_t octets = (dataLen + 7) / 8;
                uint32_t nb = octets / rs::K, last = octets % rs::K;
                uint32_t fec = nb * rs::NROOTS;
                if (last) { fec += fecOctetCount(last); }
                needBits = 25 + 8 * (octets + fec);
            }
            if (needBits > 25 && bitbuf.size() >= needBits) {
                finishBurst();
                inBurst = false;
                return;
            }
        }
    }

    // Lay the received octets back into RS blocks (sent column by column across the blocks)
    static void blockLayout(uint32_t octets, int& nb, int& lastLen) {
        nb = octets / rs::K;
        lastLen = octets % rs::K;
        if (lastLen) { nb++; }
        else { lastLen = rs::K; }
    }

    void Receiver::finishBurst() {
        uint32_t octets = (dataLen + 7) / 8;
        int nb, lastLen;
        blockLayout(octets, nb, lastLen);
        auto octetAt = [&](size_t k) {
            uint8_t v = 0;
            for (int i = 0; i < 8; i++) { v |= bitbuf[25 + 8 * k + i] << i; }   // least significant bit first
            return v;
        };
        std::vector<std::vector<uint8_t>> blk(nb, std::vector<uint8_t>(rs::N, 0));
        auto rowLen = [&](int r) { return r == nb - 1 ? lastLen : rs::K; };
        auto rowFec = [&](int r) { return r == nb - 1 ? (lastLen == rs::K ? rs::NROOTS : fecOctetCount(lastLen)) : rs::NROOTS; };
        size_t k = 0;
        for (int c = 0; c < rs::K; c++) {
            for (int r = 0; r < nb; r++) {
                if (c < rowLen(r)) { blk[r][c] = octetAt(k++); }
            }
        }
        for (int c = 0; c < rs::NROOTS; c++) {
            for (int r = 0; r < nb; r++) {
                if (c < rowFec(r)) { blk[r][rs::K + c] = octetAt(k++); }
            }
        }
        int fixed = 0;
        for (int r = 0; r < nb; r++) {
            int p = rowFec(r);
            if (!p) { continue; }
            std::vector<int> er;
            for (int c = p; c < rs::NROOTS; c++) { er.push_back(rs::K + c); }
            int f = rs::decode(blk[r].data(), er);
            if (f > 0) { fixed += f; }
        }
        // Data bits, least significant first, cut to the stated length; then HDLC
        std::vector<uint8_t> dbits;
        for (int r = 0; r < nb; r++) {
            for (int c = 0; c < rowLen(r); c++) {
                for (int i = 0; i < 8; i++) { dbits.push_back((blk[r][c] >> i) & 1); }
            }
        }
        dbits.resize(std::min<size_t>(dbits.size(), dataLen));
        float level = symbols ? (float)(10 * log10(power / symbols + 1e-20)) : -100.0f;
        float foff = (float)(w * FS / (2 * PI));
        std::vector<uint8_t> frame;
        int ones = 0;
        auto emit = [&]() {
            if (frame.size() >= 7) {
                frame.resize(frame.size() - 7);   // the 0111111 of the closing flag
                if (!frame.empty() && frame.size() % 8 == 0) {
                    std::vector<uint8_t> bytes(frame.size() / 8, 0);
                    for (size_t i = 0; i < frame.size(); i++) { bytes[i / 8] |= frame[i] << (i % 8); }
                    Frame f;
                    if (parseAvlc(bytes, f)) {
                        f.levelDb = level;
                        f.freqOffsetHz = foff;
                        f.rsFixed = fixed;
                        frames++;
                        if (onFrame) { onFrame(f); }
                    }
                    else { badFrames++; }
                }
            }
            frame.clear();
        };
        for (uint8_t b : dbits) {
            if (b) {
                ones++;
                frame.push_back(1);
                if (ones > 6) {   // abort
                    frame.clear();
                }
            }
            else {
                if (ones == 6) { emit(); }
                else if (ones == 5) {}   // stuffed zero
                else { frame.push_back(0); }
                ones = 0;
            }
        }
    }

    // ---- Generator ------------------------------------------------------------------------------------
    std::vector<uint8_t> makeAvlc(uint32_t src, int srcType, uint32_t dst, int dstType, bool onGround, bool response, uint8_t control,
                                  const std::vector<uint8_t>& info) {
        std::vector<uint8_t> b(9);
        putAddr(&b[0], dst, dstType, onGround);
        putAddr(&b[4], src, srcType, response);
        b[7] |= 1;   // end of the address field
        b[8] = control;
        b.insert(b.end(), info.begin(), info.end());
        uint16_t c = fcs(b.data(), b.size());
        b.push_back(c & 0xFF);
        b.push_back(c >> 8);
        return b;
    }

    static uint8_t withParity(uint8_t c) { return acars::oddParity(c & 0x7F) ? (c & 0x7F) : (c | 0x80); }

    std::vector<uint8_t> makeAcarsInfo(char mode, const std::string& reg, const std::string& label, char blockId, const std::string& text) {
        std::string r = reg.size() < 7 ? std::string(7 - reg.size(), '.') + reg : reg.substr(0, 7);
        std::vector<uint8_t> blk;
        blk.push_back(withParity((uint8_t)mode));
        for (char c : r) { blk.push_back(withParity((uint8_t)c)); }
        blk.push_back(withParity(0x15));   // NAK: no acknowledgement
        blk.push_back(withParity((uint8_t)label[0]));
        blk.push_back(withParity((uint8_t)label[1]));
        blk.push_back(withParity((uint8_t)blockId));
        blk.push_back(withParity(0x02));
        for (char c : text) { blk.push_back(withParity((uint8_t)c)); }
        blk.push_back(withParity(0x03));
        uint16_t crc = acars::crc16(blk.data(), blk.size());
        std::vector<uint8_t> out = { 0xFF, 0xFF, 0x01 };
        out.insert(out.end(), blk.begin(), blk.end());
        out.push_back(crc & 0xFF);
        out.push_back(crc >> 8);
        out.push_back(0x7F);
        return out;
    }

    std::vector<int> burstSymbols(const std::vector<std::vector<uint8_t>>& frames) {
        // HDLC: flags around each frame, a zero stuffed after five ones
        std::vector<uint8_t> hb;
        auto flag = [&]() {
            for (int i = 0; i < 8; i++) { hb.push_back((0x7E >> i) & 1); }
        };
        flag();
        for (const auto& f : frames) {
            int ones = 0;
            for (uint8_t byte : f) {
                for (int i = 0; i < 8; i++) {
                    int b = (byte >> i) & 1;
                    hb.push_back((uint8_t)b);
                    ones = b ? ones + 1 : 0;
                    if (ones == 5) {
                        hb.push_back(0);
                        ones = 0;
                    }
                }
            }
            flag();
        }
        uint32_t dataLen = (uint32_t)hb.size();
        uint32_t octets = (dataLen + 7) / 8;
        hb.resize(octets * 8, 0);
        std::vector<uint8_t> bytes(octets, 0);
        for (size_t i = 0; i < hb.size(); i++) { bytes[i / 8] |= hb[i] << (i % 8); }
        int nb, lastLen;
        blockLayout(octets, nb, lastLen);
        std::vector<std::vector<uint8_t>> blk(nb, std::vector<uint8_t>(rs::N, 0));
        for (uint32_t i = 0; i < octets; i++) { blk[i / rs::K][i % rs::K] = bytes[i]; }
        for (auto& b : blk) { rs::encode(b.data(), b.data() + rs::K); }
        auto rowLen = [&](int r) { return r == nb - 1 ? lastLen : rs::K; };
        auto rowFec = [&](int r) { return r == nb - 1 ? (lastLen == rs::K ? rs::NROOTS : fecOctetCount(lastLen)) : rs::NROOTS; };
        std::vector<uint8_t> air;
        for (int c = 0; c < rs::K; c++) {
            for (int r = 0; r < nb; r++) {
                if (c < rowLen(r)) { air.push_back(blk[r][c]); }
            }
        }
        for (int c = 0; c < rs::NROOTS; c++) {
            for (int r = 0; r < nb; r++) {
                if (c < rowFec(r)) { air.push_back(blk[r][rs::K + c]); }
            }
        }
        std::vector<uint8_t> bits;
        uint32_t hdr = headerEncode(dataLen);
        for (int i = 24; i >= 0; i--) { bits.push_back((hdr >> i) & 1); }
        for (uint8_t o : air) {
            for (int i = 0; i < 8; i++) { bits.push_back((o >> i) & 1); }
        }
        uint16_t lfsr = LFSR_IV;
        for (auto& b : bits) {
            int fb = ((lfsr >> 0) ^ (lfsr >> 14)) & 1;
            lfsr = (uint16_t)((lfsr >> 1) | (fb << 14));
            b ^= fb;
        }
        while (bits.size() % 3) { bits.push_back(0); }
        int inv[8];
        for (int i = 0; i < 8; i++) { inv[GRAY[i]] = i; }
        std::vector<int> sym;
        for (size_t i = 0; i < bits.size(); i += 3) { sym.push_back(inv[(bits[i] << 2) | (bits[i + 1] << 1) | bits[i + 2]]); }
        return sym;
    }

    std::vector<cf> modulate(const std::vector<std::vector<uint8_t>>& frames, double freqOffsetHz, double clockPpm) {
        // Symbols: ramp-up, synchronisation sequence, data, ramp-down
        std::vector<cf> a;
        double ph = 0;
        for (int i = 0; i < 5; i++) { a.push_back((float)((i + 1) / 5.0) * cf(1, 0)); }
        for (int k = 0; k < 16; k++) {
            ph = PREAMBLE[k] * PI / 4;
            a.push_back(cf((float)cos(ph), (float)sin(ph)));
        }
        for (int s : burstSymbols(frames)) {
            ph += s * PI / 4;
            a.push_back(cf((float)cos(ph), (float)sin(ph)));
        }
        for (int i = 0; i < 3; i++) { a.push_back((float)((2 - i) / 3.0) * cf((float)cos(ph), (float)sin(ph))); }
        // Raised-cosine pulses, roll-off 0.6
        const double alpha = 0.6;
        auto rc = [&](double x) {
            if (std::abs(x) < 1e-9) { return 1.0; }
            double s = sin(PI * x) / (PI * x);
            double den = 1 - 4 * alpha * alpha * x * x;
            if (std::abs(den) < 1e-6) { return PI / 4 * sin(PI / (2 * alpha)) / (PI / (2 * alpha)); }
            return s * cos(PI * alpha * x) / den;
        };
        double sp = SPS * (1.0 + clockPpm * 1e-6);
        int pad = (int)(0.002 * FS);
        size_t n = (size_t)(a.size() * sp) + 2 * pad;
        std::vector<cf> out(n, 0);
        double rot = 2 * PI * freqOffsetHz / FS;
        for (size_t i = 0; i < n; i++) {
            double ts = ((double)i - pad) / sp;
            int k0 = (int)floor(ts);
            cf v = 0;
            for (int k = k0 - 5; k <= k0 + 6; k++) {
                if (k >= 0 && k < (int)a.size()) { v += a[k] * (float)rc(ts - k); }
            }
            out[i] = v * cf((float)cos(rot * i), (float)sin(rot * i));
        }
        return out;
    }
}
