#include "wspr.h"
#include <algorithm>
#include <chrono>
#include <set>

namespace util {
    void fft(std::vector<std::complex<float>>& a);

    namespace wspr {
        const uint8_t SYNC[NSYM] = {
            1, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 1, 1, 1, 0, 0, 0, 1, 0, 0, 1, 0, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0,
            1, 0, 1, 0, 0, 0, 0, 0, 0, 1, 0, 1, 1, 0, 0, 1, 1, 0, 1, 0, 0, 0, 1, 1, 0, 1, 0, 0, 0, 0, 1, 1, 0, 1, 0, 1, 0,
            1, 0, 1, 0, 0, 1, 0, 0, 1, 0, 1, 1, 0, 0, 0, 1, 1, 0, 1, 0, 1, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1, 0, 0, 1, 0, 0, 1,
            1, 1, 0, 1, 1, 0, 0, 1, 1, 0, 1, 0, 0, 0, 1, 1, 1, 0, 0, 0, 0, 0, 1, 0, 1, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 1,
            1, 0, 1, 0, 1, 1, 0, 0, 0, 1, 1, 0, 0, 0
        };
        static const uint32_t P1 = 0xF2D05351u, P2 = 0xE4613C47u;
        static const int NBITS = 81;   // 50 data + 31 tail

        static int parity32(uint32_t x) {
            x ^= x >> 16;
            x ^= x >> 8;
            x ^= x >> 4;
            x ^= x >> 2;
            x ^= x >> 1;
            return (int)(x & 1);
        }

        // Channel index of coded bit i (bit-reversed index, skipping those >= 162)
        static const std::vector<int>& interleave() {
            static std::vector<int> t;
            if (t.empty()) {
                for (int j = 0; j < 256 && (int)t.size() < NSYM; j++) {
                    int r = 0;
                    for (int k = 0; k < 8; k++) {
                        if (j & (1 << k)) { r |= 1 << (7 - k); }
                    }
                    if (r < NSYM) { t.push_back(r); }
                }
            }
            return t;
        }

        static int code(char c) {
            if (c >= '0' && c <= '9') { return c - '0'; }
            if (c >= 'A' && c <= 'Z') { return c - 'A' + 10; }
            return 36;
        }
        static char uncode(int v) { return v < 10 ? (char)('0' + v) : (v < 36 ? (char)('A' + v - 10) : ' '); }

        static bool validPower(int dbm) {
            if (dbm < 0 || dbm > 60) { return false; }
            int r = dbm % 10;
            return r == 0 || r == 3 || r == 7;
        }

        bool encode(const std::string& callIn, const std::string& grid, int dbm, uint8_t sym[NSYM]) {
            std::string c = callIn;
            if (c.size() >= 3 && !(c[2] >= '0' && c[2] <= '9') && c[1] >= '0' && c[1] <= '9') { c = " " + c; }
            while (c.size() < 6) { c += ' '; }
            if (c.size() > 6 || grid.size() < 4 || !validPower(dbm)) { return false; }
            uint32_t n = code(c[0]);
            n = n * 36 + code(c[1]);
            n = n * 10 + code(c[2]);
            n = n * 27 + (code(c[3]) - 10);
            n = n * 27 + (code(c[4]) - 10);
            n = n * 27 + (code(c[5]) - 10);
            uint32_t m = ((179 - 10 * (grid[0] - 'A') - (grid[2] - '0')) * 180) + (10 * (grid[1] - 'A')) + (grid[3] - '0');
            m = (m * 128) + dbm + 64;
            uint8_t b[11] = { 0 };
            b[0] = (uint8_t)(n >> 20);
            b[1] = (uint8_t)(n >> 12);
            b[2] = (uint8_t)(n >> 4);
            b[3] = (uint8_t)(((n & 0x0f) << 4) | ((m >> 18) & 0x0f));
            b[4] = (uint8_t)(m >> 10);
            b[5] = (uint8_t)(m >> 2);
            b[6] = (uint8_t)((m & 3) << 6);
            uint8_t s[NSYM];
            uint32_t reg = 0;
            int k = 0;
            for (int i = 0; i < NBITS; i++) {
                int bit = (b[i / 8] >> (7 - i % 8)) & 1;
                reg = (reg << 1) | (uint32_t)bit;
                s[k++] = (uint8_t)parity32(reg & P1);
                s[k++] = (uint8_t)parity32(reg & P2);
            }
            const auto& il = interleave();
            uint8_t d[NSYM];
            for (int i = 0; i < NSYM; i++) { d[il[i]] = s[i]; }
            for (int i = 0; i < NSYM; i++) { sym[i] = (uint8_t)(SYNC[i] + 2 * d[i]); }
            return true;
        }

        // Fano sequential decoding of the K=32 code. llr: per coded bit, positive favours 1.
        static bool fano(const std::vector<float>& llr, uint8_t bits[NBITS], int& cycles) {
            // Branch metric for one coded bit: log2(2 P(c | r)) - 1/2 (Fano metric at rate 1/2)
            auto met = [&](int c, float l) {
                double p = 1.0 / (1.0 + std::exp(-(c ? l : -l)));
                return std::log2(std::max(1e-9, 2.0 * p)) - 0.5;
            };
            struct Node {
                uint32_t state = 0;     // register before this node's bit
                double gamma = 0;       // path metric up to this node
                double tm[2];           // branch metrics, best first
                int bitFor[2];
                int i = 0;              // which branch is being tried
            };
            std::vector<Node> nd(NBITS + 1);
            auto branches = [&](int k) {
                Node& n = nd[k];
                double m[2];
                for (int b = 0; b < 2; b++) {
                    uint32_t r = (n.state << 1) | (uint32_t)b;
                    m[b] = met(parity32(r & P1), llr[2 * k]) + met(parity32(r & P2), llr[2 * k + 1]);
                }
                if (k >= NBITS - 31) {
                    // Tail: only 0
                    n.tm[0] = m[0];
                    n.tm[1] = -1e30;
                    n.bitFor[0] = 0;
                    n.bitFor[1] = 1;
                }
                else if (m[0] >= m[1]) {
                    n.tm[0] = m[0];
                    n.tm[1] = m[1];
                    n.bitFor[0] = 0;
                    n.bitFor[1] = 1;
                }
                else {
                    n.tm[0] = m[1];
                    n.tm[1] = m[0];
                    n.bitFor[0] = 1;
                    n.bitFor[1] = 0;
                }
                n.i = 0;
            };
            const double delta = 2.0;
            double t = 0;
            int k = 0;
            branches(0);
            int maxCycles = 20000 * NBITS;
            for (cycles = 0; cycles < maxCycles; cycles++) {
                double ng = nd[k].gamma + nd[k].tm[nd[k].i];
                if (ng >= t) {
                    if (nd[k].gamma < t + delta) {
                        while (ng >= t + delta) { t += delta; }
                    }
                    nd[k + 1].gamma = ng;
                    nd[k + 1].state = (nd[k].state << 1) | (uint32_t)nd[k].bitFor[nd[k].i];
                    if (++k == NBITS) {
                        for (int j = 0; j < NBITS; j++) { bits[j] = (uint8_t)nd[j].bitFor[nd[j].i]; }
                        return true;
                    }
                    branches(k);
                    continue;
                }
                for (;;) {
                    if (k == 0 || nd[k - 1].gamma < t) {
                        t -= delta;
                        nd[k].i = 0;
                        break;
                    }
                    k--;
                    if (k < NBITS - 31 && nd[k].i == 0) {
                        nd[k].i = 1;
                        break;
                    }
                }
            }
            return false;
        }

        bool decodeSoft(const float soft[NSYM], std::string& call, std::string& grid, int& dbm, int& cycles) {
            const auto& il = interleave();
            std::vector<float> llr(NSYM);
            for (int i = 0; i < NSYM; i++) { llr[i] = soft[il[i]]; }
            uint8_t bits[NBITS];
            if (!fano(llr, bits, cycles)) { return false; }
            uint32_t n = 0, m = 0;
            for (int i = 0; i < 28; i++) { n = n << 1 | bits[i]; }
            for (int i = 28; i < 50; i++) { m = m << 1 | bits[i]; }
            int pw = (int)(m & 127) - 64;
            uint32_t mg = m >> 7;
            if (!validPower(pw) || mg >= 180 * 180) { return false; }
            char c[7] = { 0 };
            c[5] = uncode((int)(n % 27) + 10);
            n /= 27;
            c[4] = uncode((int)(n % 27) + 10);
            n /= 27;
            c[3] = uncode((int)(n % 27) + 10);
            n /= 27;
            c[2] = uncode((int)(n % 10));
            n /= 10;
            c[1] = uncode((int)(n % 36));
            n /= 36;
            if (n > 36) { return false; }
            c[0] = uncode((int)n);
            std::string s = c;
            s.erase(0, s.find_first_not_of(' '));
            s.erase(s.find_last_not_of(' ') + 1);
            if (s.size() < 3 || s.find(' ') != std::string::npos) { return false; }
            int x = (int)(mg / 180), y = (int)(mg % 180);
            int a = (179 - x) / 10, cc = (179 - x) % 10, b = y / 10, d = y % 10;
            if (a < 0 || a > 17 || b > 17) { return false; }
            grid = { (char)('A' + a), (char)('A' + b), (char)('0' + cc), (char)('0' + d) };
            call = s;
            dbm = pw;
            return true;
        }
    }

    const double WsprMode::IQ_RATE = wspr::RATE;

    WsprMode::WsprMode() { reset(); }

    void WsprMode::reset() {
        slot.clear();
        slotStart = -1;
        decoded = false;
        if (!fixedTime) { sampleUtc = -1; }
    }

    void WsprMode::setTime(double utc) {
        sampleUtc = utc;
        fixedTime = true;
        slot.clear();
        slotStart = -1;
    }

    void WsprMode::process(const cf* iq, int n) {
        if (!fixedTime) {
            using namespace std::chrono;
            sampleUtc = duration_cast<microseconds>(system_clock::now().time_since_epoch()).count() / 1e6 - n / IQ_RATE;
        }
        for (int i = 0; i < n; i++) {
            double t = sampleUtc + i / IQ_RATE;
            double s = std::floor(t / 120.0) * 120.0;
            if (slotStart < 0) {
                if (t - s > 1.0 / IQ_RATE) { continue; }
                slotStart = s;
            }
            if (s > slotStart + 60) {
                // A new slot: decode the last one if it was cut short (a gap in the samples)
                if (!decoded) { decodeSlot(slot); }
                slot.clear();
                decoded = false;
                slotStart = s;
            }
            if (!decoded) {
                slot.push_back(iq[i]);
                if (slot.size() == (size_t)(116 * IQ_RATE)) {
                    decodeSlot(slot);
                    decoded = true;
                }
            }
        }
        sampleUtc += n / IQ_RATE;
    }

    int WsprMode::decodeSlot(const std::vector<cf>& x) {
        using namespace wspr;
        if (x.size() < (size_t)(NSYM * SPS)) { return 0; }
        // Spectrogram: 512-point FFTs of 256-sample windows every 64 samples: bins of 0.73 Hz (half a tone)
        const int NF = 512, HOP = SPS / 4;
        int frames = (int)((x.size() - SPS) / HOP) + 1;
        std::vector<std::vector<float>> S(frames, std::vector<float>(NF));
        std::vector<std::complex<float>> buf(NF);
        for (int f = 0; f < frames; f++) {
            std::fill(buf.begin(), buf.end(), std::complex<float>(0, 0));
            for (int i = 0; i < SPS; i++) { buf[i] = x[(size_t)f * HOP + i]; }
            fft(buf);
            for (int b = 0; b < NF; b++) { S[f][b] = std::norm(buf[(b + NF / 2) % NF]); }   // bin NF/2 = 0 Hz
        }
        // Normalise each bin by its median over time (flattens the noise floor)
        for (int b = 0; b < NF; b++) {
            std::vector<float> col(frames);
            for (int f = 0; f < frames; f++) { col[f] = S[f][b]; }
            std::nth_element(col.begin(), col.begin() + frames / 2, col.end());
            float med = std::max(1e-20f, col[frames / 2]);
            for (int f = 0; f < frames; f++) { S[f][b] /= med; }
        }
        const double binHz = RATE / NF;   // 0.732
        // Sync search: start 0..4 s (nominal 1 s), tone 0 from -110 to +105 Hz
        struct Cand {
            double score;
            int f0, b0;
        };
        std::vector<Cand> cands;
        int maxStart = std::min(frames - 4 * NSYM, (int)(4.0 * RATE / HOP));
        int bLo = NF / 2 + (int)(-110 / binHz), bHi = NF / 2 + (int)(105 / binHz);
        for (int b0 = bLo; b0 <= bHi; b0++) {
            for (int f0 = 0; f0 <= maxStart; f0++) {
                double ss = 0, tot = 0;
                for (int j = 0; j < NSYM; j++) {
                    const float* r = S[f0 + 4 * j].data();
                    double p0 = r[b0], p1 = r[b0 + 2], p2 = r[b0 + 4], p3 = r[b0 + 6];
                    ss += ((p1 + p3) - (p0 + p2)) * (SYNC[j] ? 1 : -1);
                    tot += p0 + p1 + p2 + p3;
                }
                double sc = ss / std::max(1e-9, tot);
                if (sc > 0.2) { cands.push_back({ sc, f0, b0 }); }
            }
        }
        std::sort(cands.begin(), cands.end(), [](const Cand& a, const Cand& b) { return a.score > b.score; });
        std::set<std::string> seen;
        std::vector<std::pair<int, int>> tried;
        int count = 0;
        for (const auto& c : cands) {
            bool near = false;
            for (auto& t : tried) {
                if (std::abs(t.first - c.b0) <= 3 && std::abs(t.second - c.f0) <= 4) { near = true; }
            }
            if (near) { continue; }
            if (tried.size() >= 40) { break; }
            tried.push_back({ c.b0, c.f0 });
            float soft[NSYM];
            double rms = 0;
            for (int j = 0; j < NSYM; j++) {
                const float* r = S[c.f0 + 4 * j].data();
                double lo = std::sqrt(r[c.b0 + (SYNC[j] ? 2 : 0)]), hi = std::sqrt(r[c.b0 + (SYNC[j] ? 6 : 4)]);
                soft[j] = (float)(hi - lo);
                rms += soft[j] * soft[j];
            }
            rms = std::sqrt(rms / NSYM);
            for (int j = 0; j < NSYM; j++) { soft[j] = (float)(3.0 * soft[j] / std::max(1e-9, rms)); }
            std::string call, grid;
            int dbm, cyc;
            if (!decodeSoft(soft, call, grid, dbm, cyc)) { continue; }
            std::string text = call + " " + grid + " " + std::to_string(dbm);
            if (!seen.insert(text).second) { continue; }
            double audioHz = 1500.0 + (c.b0 - NF / 2) * binHz + 1.5 * 1.4648;   // centre of the 4 tones
            double watts = std::pow(10.0, (dbm - 30) / 10.0);
            emit("WSPR", text, fmt("%s, %.1f Hz audio, dt %+.1f s", watts >= 1 ? fmt("%.0f W", watts).c_str() : fmt("%.0f mW", watts * 1000).c_str(),
                                   audioHz, c.f0 * HOP / RATE - 1.0));
            count++;
        }
        slots++;
        lastCount = count;
        return count;
    }

    std::string WsprMode::status() {
        if (slots == 0) { return "Waiting for the next even minute (needs the PC clock right to a second)"; }
        return fmt("%d slots decoded, %d spots in the last", slots, lastCount);
    }
}
