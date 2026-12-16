#include "dab.h"
#include "ft8.h"
#include <algorithm>
#include <array>
#include <random>

namespace util {
    namespace dab {
        const std::vector<int>& carrierOf() {
            static std::vector<int> t;
            if (t.empty()) {
                int p = 0;
                for (int i = 1; i < NFFT; i++) {
                    p = (13 * p + 511) % NFFT;
                    if (p >= 256 && p <= 1792 && p != 1024) { t.push_back(p - 1024); }
                }
            }
            return t;
        }

        static const char* PI16 = "11101110111011101110111011101110";
        static const char* PI15 = "11101110111011101110111011101100";
        static const char* PIX = "110011001100110011001100";

        // Which of the 3096 mother-code bits (774 inputs x 4) are sent
        static const std::vector<uint8_t>& keep() {
            static std::vector<uint8_t> k;
            if (k.empty()) {
                for (int b = 0; b < 21; b++) {
                    for (int r = 0; r < 4; r++) {
                        for (int i = 0; i < 32; i++) { k.push_back((uint8_t)(PI16[i] - '0')); }
                    }
                }
                for (int b = 0; b < 3; b++) {
                    for (int r = 0; r < 4; r++) {
                        for (int i = 0; i < 32; i++) { k.push_back((uint8_t)(PI15[i] - '0')); }
                    }
                }
                for (int i = 0; i < 24; i++) { k.push_back((uint8_t)(PIX[i] - '0')); }
            }
            return k;
        }

        static std::vector<uint8_t> prbs(int n) {
            std::vector<uint8_t> o;
            int r[9] = { 1, 1, 1, 1, 1, 1, 1, 1, 1 };
            for (int i = 0; i < n; i++) {
                int p = r[4] ^ r[8];
                for (int k = 8; k > 0; k--) { r[k] = r[k - 1]; }
                r[0] = p;
                o.push_back((uint8_t)p);
            }
            return o;
        }

        static uint16_t crc16(const uint8_t* b, int n) {
            uint16_t c = 0xFFFF;
            for (int i = 0; i < n; i++) {
                c ^= (uint16_t)(b[i] << 8);
                for (int k = 0; k < 8; k++) { c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1); }
            }
            return (uint16_t)~c;
        }

        // Outputs for input bit a with register s (a_{i-1} in bit 0 ... a_{i-6} in bit 5)
        static int convOut(int a, int s) {
            auto t = [&](int k) { return (s >> (k - 1)) & 1; };
            int x0 = a ^ t(2) ^ t(3) ^ t(5) ^ t(6);
            int x1 = a ^ t(1) ^ t(2) ^ t(3) ^ t(6);
            int x2 = a ^ t(1) ^ t(4) ^ t(6);
            return x0 << 3 | x1 << 2 | x2 << 1 | x0;
        }

        std::vector<uint8_t> encodeFicBlock(const std::vector<std::vector<uint8_t>>& fibs) {
            std::vector<uint8_t> bits;
            for (int f = 0; f < 3; f++) {
                std::vector<uint8_t> b(fibs[(size_t)f]);
                b.resize(30, 0xFF);   // padding
                uint16_t c = crc16(b.data(), 30);
                b.push_back((uint8_t)(c >> 8));
                b.push_back((uint8_t)c);
                for (uint8_t v : b) {
                    for (int i = 7; i >= 0; i--) { bits.push_back((uint8_t)((v >> i) & 1)); }
                }
            }
            auto p = prbs(768);
            for (int i = 0; i < 768; i++) { bits[(size_t)i] ^= p[(size_t)i]; }
            for (int i = 0; i < 6; i++) { bits.push_back(0); }
            std::vector<uint8_t> mother;
            int s = 0;
            for (uint8_t a : bits) {
                int o = convOut(a, s);
                for (int k = 3; k >= 0; k--) { mother.push_back((uint8_t)((o >> k) & 1)); }
                s = ((s << 1) | a) & 63;
            }
            const auto& k = keep();
            std::vector<uint8_t> out;
            for (size_t i = 0; i < mother.size(); i++) {
                if (k[i]) { out.push_back(mother[i]); }
            }
            return out;   // 2304
        }

        bool decodeFicBlock(const float* soft, std::vector<std::vector<uint8_t>>& ok) {
            // soft > 0 means bit 0
            const auto& k = keep();
            std::vector<float> m(3096, 0.0f);
            int j = 0;
            for (int i = 0; i < 3096; i++) {
                if (k[(size_t)i]) { m[(size_t)i] = soft[j++]; }
            }
            // Viterbi, 64 states, soft correlation metric
            const int S = 64;
            std::vector<float> metric(S, -1e30f), nm(S);
            metric[0] = 0;
            std::vector<std::array<uint8_t, 64>> from(774);
            for (int i = 0; i < 774; i++) {
                std::fill(nm.begin(), nm.end(), -1e30f);
                for (int s = 0; s < S; s++) {
                    if (metric[(size_t)s] < -1e29f) { continue; }
                    for (int a = 0; a < 2; a++) {
                        int o = convOut(a, s);
                        float g = 0;
                        for (int q = 0; q < 4; q++) {
                            int bit = (o >> (3 - q)) & 1;
                            g += bit ? -m[(size_t)(4 * i + q)] : m[(size_t)(4 * i + q)];
                        }
                        int ns = ((s << 1) | a) & 63;
                        float v = metric[(size_t)s] + g;
                        if (v > nm[(size_t)ns]) {
                            nm[(size_t)ns] = v;
                            from[(size_t)i][(size_t)ns] = (uint8_t)s;
                        }
                    }
                }
                metric = nm;
            }
            std::vector<uint8_t> bits(774);
            int s = 0;
            for (int i = 773; i >= 0; i--) {
                bits[(size_t)i] = (uint8_t)(s & 1);
                s = from[(size_t)i][(size_t)s];
            }
            auto p = prbs(768);
            ok.clear();
            bool any = false;
            for (int f = 0; f < 3; f++) {
                std::vector<uint8_t> b(32, 0);
                for (int i = 0; i < 256; i++) {
                    if (bits[(size_t)(256 * f + i)] ^ p[(size_t)(256 * f + i)]) { b[(size_t)(i / 8)] |= (uint8_t)(0x80 >> (i % 8)); }
                }
                uint16_t c = crc16(b.data(), 30);
                if (b[30] == (uint8_t)(c >> 8) && b[31] == (uint8_t)c) {
                    ok.push_back(b);
                    any = true;
                }
                else { ok.push_back({}); }
            }
            return any;
        }

        std::vector<uint8_t> fig1Label(int ext, uint32_t id, const std::string& label) {
            std::vector<uint8_t> f;
            f.push_back((uint8_t)(1 << 5 | 21));   // type 1, 21 bytes follow
            f.push_back((uint8_t)(ext & 7));       // charset 0 (EBU Latin), extension
            f.push_back((uint8_t)(id >> 8));
            f.push_back((uint8_t)id);
            for (int i = 0; i < 16; i++) { f.push_back((uint8_t)(i < (int)label.size() ? label[(size_t)i] : ' ')); }
            f.push_back(0xFF);
            f.push_back(0x00);
            return f;
        }

        std::vector<cf> frame(const std::vector<std::vector<uint8_t>>& fic, uint32_t seed) {
            std::mt19937 r(seed);
            const auto& car = carrierOf();
            std::vector<cf> out((size_t)NULLSYM, cf(0, 0));
            std::vector<cf> phase((size_t)NFFT, cf(0, 0));
            // Phase reference symbol: any known phases will do for differential detection
            for (int k = -768; k <= 768; k++) {
                if (k) { phase[(size_t)((k + NFFT) % NFFT)] = std::polar(1.0f, (float)(PI / 2 * (r() % 4) + PI / 4)); }
            }
            std::vector<uint8_t> ficBits;
            for (auto& b : fic) { ficBits.insert(ficBits.end(), b.begin(), b.end()); }
            for (int s = 0; s < SYMS; s++) {
                if (s > 0) {
                    for (int n = 0; n < CARRIERS; n++) {
                        int b0, b1;
                        if (s <= 3) {
                            size_t base = (size_t)(s - 1) * 3072;
                            b0 = ficBits[base + (size_t)n];
                            b1 = ficBits[base + 1536 + (size_t)n];
                        }
                        else {
                            b0 = (int)(r() & 1);
                            b1 = (int)(r() & 1);
                        }
                        cf q((float)(1 - 2 * b0) / std::sqrt(2.0f), (float)(1 - 2 * b1) / std::sqrt(2.0f));
                        auto& c = phase[(size_t)((car[(size_t)n] + NFFT) % NFFT)];
                        c = c * q / std::abs(q) ;
                        c = c / std::abs(c);
                    }
                }
                std::vector<cf> t = phase;
                for (auto& v : t) { v = std::conj(v); }
                fft(t);   // inverse via conjugates
                for (auto& v : t) { v = std::conj(v) / (float)std::sqrt((double)NFFT); }
                for (int i = NFFT - GUARD; i < NFFT; i++) { out.push_back(t[(size_t)i]); }
                out.insert(out.end(), t.begin(), t.end());
            }
            return out;
        }
    }

    using namespace dab;

    DabMode::DabMode() {
        ring.assign((size_t)RING, cf(0, 0));
        reset();
    }

    void DabMode::reset() {
        total = 0;
        powLong = powShort = 0;
        lowSince = -1;
        pendingFrame = -1;
        nextSearch = 0;
    }

    void DabMode::process(const cf* iq, int n) {
        for (int i = 0; i < n; i++) {
            ring[(size_t)(total & (RING - 1))] = iq[i];
            double p = std::norm(iq[i]);
            powLong += (p - powLong) * (1.0 / 50000.0);
            powShort += (p - powShort) * (1.0 / 128.0);
            total++;
            // Null symbol: power well below the long average for most of 1.3 ms
            if (powShort < 0.2 * powLong) {
                if (lowSince < 0) { lowSince = total; }
            }
            else {
                if (lowSince >= 0 && total - lowSince > NULLSYM / 2 && total >= nextSearch) {
                    pendingFrame = total - 64;   // about where the phase reference symbol starts
                    nextSearch = total + FRAME / 2;
                }
                lowSince = -1;
            }
            // Wait until the PRS and three FIC symbols are in
            if (pendingFrame >= 0 && total >= pendingFrame + 4 * SYM + 400) {
                frameAt(pendingFrame);
                pendingFrame = -1;
            }
        }
    }

    void DabMode::frameAt(int64_t guess) {
        // Exact start of the PRS from its cyclic prefix: the guard repeats the symbol's last 504 samples
        double best = -1;
        int64_t t0 = guess;
        cf bestC;
        for (int64_t t = guess - 200; t <= guess + 200; t++) {
            cf c(0, 0);
            double e = 0;
            for (int i = 0; i < GUARD; i += 2) {
                c += at(t + i) * std::conj(at(t + i + NFFT));
                e += std::norm(at(t + i));
            }
            double v = std::abs(c) / (e + 1e-20);
            if (v > best) {
                best = v;
                t0 = t;
                bestC = c;
            }
        }
        if (best < 0.3) { return; }
        frames++;
        // Fine frequency: the prefix is the same samples one FFT length later
        double fracHz = -std::arg(bestC) * RATE / (2 * PI * NFFT);
        auto symbolFft = [&](int s, std::vector<cf>& out) {
            out.resize((size_t)NFFT);
            int64_t st = t0 + (int64_t)s * SYM + GUARD - 16;
            for (int i = 0; i < NFFT; i++) {
                int64_t t = st + i;
                out[(size_t)i] = at(t) * std::polar(1.0f, (float)(-2 * PI * fracHz * (double)(t - t0) / RATE));
            }
            fft(out);
        };
        std::vector<std::vector<cf>> Y(4);
        for (int s = 0; s < 4; s++) { symbolFft(s, Y[(size_t)s]); }
        // Whole-carrier offset: where the 1536 carriers' energy sits (then confirmed by the CRCs)
        std::vector<double> e((size_t)NFFT);
        for (int i = 0; i < NFFT; i++) { e[(size_t)i] = std::norm(Y[0][(size_t)i]) + std::norm(Y[1][(size_t)i]); }
        double bestE = -1;
        int bestOff = 0;
        for (int off = -100; off <= 100; off++) {
            double s = 0;
            for (int k = -768; k <= 768; k += 3) { s += e[(size_t)((k + off + 2 * NFFT) % NFFT)]; }
            if (s > bestE) {
                bestE = s;
                bestOff = off;
            }
        }
        const auto& car = carrierOf();
        std::vector<int> tries = { bestOff };
        if (intOffset != bestOff) { tries.push_back(intOffset); }
        for (int d : { -1, 1, -2, 2 }) { tries.push_back(bestOff + d); }
        for (int off : tries) {
            std::vector<float> soft(9216);
            // A whole-carrier offset also turns every carrier by 2 pi off x 2552/2048 from one symbol to the next
            cf rot = std::polar(1.0f, (float)(-2 * PI * off * (double)SYM / NFFT));
            for (int s = 1; s <= 3; s++) {
                for (int n = 0; n < CARRIERS; n++) {
                    size_t bin = (size_t)((car[(size_t)n] + off + 2 * NFFT) % NFFT);
                    cf z = Y[(size_t)s][bin] * std::conj(Y[(size_t)(s - 1)][bin]) * rot;
                    soft[(size_t)((s - 1) * 3072 + n)] = z.real();
                    soft[(size_t)((s - 1) * 3072 + 1536 + n)] = z.imag();
                }
            }
            // Scale so the Viterbi metric is not dominated by a few strong carriers
            double mean = 0;
            for (float v : soft) { mean += std::abs(v); }
            mean /= soft.size();
            for (auto& v : soft) { v = (float)std::clamp(v / mean, -3.0, 3.0); }
            int good = 0, bad = 0;
            for (int b = 0; b < 4; b++) {
                std::vector<std::vector<uint8_t>> fibs;
                decodeFicBlock(&soft[(size_t)b * 2304], fibs);
                for (auto& f : fibs) {
                    if (f.empty()) {
                        bad++;
                        continue;
                    }
                    good++;
                    fibsOk++;
                    handleFib(f);
                }
            }
            if (good) {
                fibsBad += bad;
                intOffset = off;
                return;
            }
        }
        fibsBad += 12;   // no offset gave a good FIB
    }

    void DabMode::handleFib(const std::vector<uint8_t>& b) {
        size_t i = 0;
        while (i < 30) {
            if (b[i] == 0xFF) { break; }
            int type = b[i] >> 5, len = b[i] & 31;
            if (i + 1 + len > 30) { break; }
            const uint8_t* d = &b[i + 1];
            if (type == 1 && len >= 20) {
                int charset = d[0] >> 4, ext = d[0] & 7;
                (void)charset;
                uint32_t id = (uint32_t)(d[1] << 8 | d[2]);
                std::string label;
                for (int k = 0; k < 16; k++) {
                    char c = (char)d[3 + k];
                    label += (c >= 32 && c < 127) ? c : '?';
                }
                while (!label.empty() && label.back() == ' ') { label.pop_back(); }
                if (ext == 0 && (ensemble != label || eid != id)) {
                    ensemble = label;
                    eid = id;
                    emit("DAB ensemble", label, fmt("ensemble ID 0x%04X (country code %X)", id, id >> 12));
                }
                if (ext == 1 && services[id] != label) {
                    bool fresh = services[id].empty();
                    services[id] = label;
                    if (fresh) { emit("DAB station", label, fmt("service ID 0x%04X%s", id, ensemble.empty() ? "" : (" in " + ensemble).c_str())); }
                }
            }
            i += 1 + len;
        }
    }

    std::string DabMode::status() {
        if (!frames) { return "Looking for DAB frames (null symbols)"; }
        return fmt("%d frames, FIBs %d good / %d bad; %s, %d stations", frames, fibsOk, fibsBad, ensemble.empty() ? "ensemble name not yet" : ensemble.c_str(),
                   (int)services.size());
    }
}
