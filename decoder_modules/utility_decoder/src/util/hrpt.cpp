#include "hrpt.h"
#include "hell.h"
#include "ft8.h"
#include <bitset>
#include <ctime>

namespace util {
    namespace hrpt {
        const uint16_t SYNC[6] = { 0x284, 0x16F, 0x35C, 0x19D, 0x20F, 0x095 };
        std::vector<uint16_t> frameWords(int line, uint16_t (*f)(int, int, int)) {
            std::vector<uint16_t> w((size_t)WORDS, 0x155);
            for (int i = 0; i < 6; i++) { w[(size_t)i] = SYNC[i]; }
            for (int p = 0; p < PIXELS; p++) {
                for (int c = 0; c < 5; c++) { w[(size_t)(750 + 5 * p + c)] = (uint16_t)(f(line, p, c) & 0x3FF); }
            }
            return w;
        }
    }

    using namespace hrpt;

    static const uint64_t SYNC60 = 0xA116FD719D83C95ull;
    static const uint64_t MASK60 = (1ull << 60) - 1;

    HrptMode::HrptMode() { reset(); }
    HrptMode::~HrptMode() { save(); }

    void HrptMode::reset() {
        save();
        ncoPh = ncoFreq = 0;
        acquired = false;
        coarse.clear();
        prevD = 0;
        bitPos = 0;
        acc1 = acc2 = 0;
        sh = 0;
        inFrame = false;
        lines.clear();
        file.clear();
        frames = 0;
    }

    void HrptMode::process(const cf* iq, int cnt) {
        // First a coarse carrier frequency: split-phase PM keeps a strong carrier line (cos 67 deg of the power)
        if (!acquired) {
            coarse.insert(coarse.end(), iq, iq + cnt);
            if (coarse.size() < 65536) { return; }
            std::vector<cf> v(coarse.begin(), coarse.begin() + 65536);
            fft(v);
            size_t arg = 0;
            for (size_t k = 1; k < v.size(); k++) {
                if (std::norm(v[k]) > std::norm(v[arg])) { arg = k; }
            }
            double f = (arg < v.size() / 2 ? (double)arg : (double)arg - (double)v.size()) / v.size();
            ncoFreq = 2 * PI * f;
            acquired = true;
            std::vector<cf> held;
            held.swap(coarse);
            process(held.data(), (int)held.size());
            return;
        }
        const double spb = rate / BITRATE;   // 3.6 samples a bit
        for (int i = 0; i < cnt; i++) {
            // PLL on the residual carrier: phase error = the modulation, averaged out by a slow loop
            cf z = iq[i] * std::polar(1.0f, (float)-ncoPh);
            double ph = std::arg(z);
            double err = ph;   // split-phase data has no DC, so the mean phase error is the carrier's
            ncoFreq += 1e-5 * err;
            ncoPh += ncoFreq + 0.01 * err;
            if (ncoPh > PI) { ncoPh -= 2 * PI; }
            if (ncoPh < -PI) { ncoPh += 2 * PI; }
            double d = std::sin(ph);
            // Interpolated value at the bit's middle (found on the previous sample): every bit changes level
            // there, so it should be zero; still on the first half's level means we are early
            if (midPending) {
                double mid = prevD + (d - prevD) * midFrac;
                double sgn = acc1 >= 0 ? 1.0 : -1.0;
                bitPos -= 0.01 * mid * sgn;
                midPending = false;
            }
            // Integrate the two halves of each bit (samples split at the middle)
            double next = bitPos + 1.0;
            double half = spb / 2;
            if (next <= half) { acc1 += d; }
            else if (bitPos >= half) { acc2 += d; }
            else {
                double f = half - bitPos;
                acc1 += d * f;
                acc2 += d * (1 - f);
                midPending = true;
                midFrac = f;
            }
            prevD = d;
            bitPos = next;
            if (bitPos >= spb) {
                bitPos -= spb;
                bit(acc1 - acc2 > 0 ? 1 : 0);
                acc1 = acc2 = 0;
            }
            n++;
        }
    }

    void HrptMode::bit(int b) {
#ifdef HRPT_DEBUG
        dbgBits.push_back((uint8_t)b);
#endif
        if (inFrame) {
            cur = (uint16_t)(cur << 1 | (uint16_t)(b ^ (inverted ? 1 : 0)));
            if (++wordBits == 10) {
                words.push_back(cur & 0x3FF);
                wordBits = 0;
                cur = 0;
                if ((int)words.size() == WORDS - 6) {
                    frameDone();
                    inFrame = false;
                }
            }
            return;
        }
        sh = ((sh << 1) | (uint64_t)b) & MASK60;
        int e = (int)std::bitset<64>((sh ^ SYNC60) & MASK60).count(), ei = (int)std::bitset<64>((sh ^ ~SYNC60) & MASK60).count();
        if (e <= 4 || ei <= 4) {
            inFrame = true;
            inverted = ei < e;
            words.clear();
            wordBits = 0;
            cur = 0;
        }
    }

    void HrptMode::frameDone() {
        frames++;
        std::vector<uint16_t> line(PIXELS);
        for (int p = 0; p < PIXELS; p++) { line[(size_t)p] = words[(size_t)(750 - 6 + 5 * p + 1)]; }   // channel 2
        lines.push_back(line);
        if (frames == 1) {
            emit("HRPT", "frames found", "AVHRR picture being built (channel 2)");
            time_t tt = time(nullptr);
            struct tm tmv;
#ifdef _WIN32
            gmtime_s(&tmv, &tt);
#else
            gmtime_r(&tt, &tmv);
#endif
            char name[64];
            std::strftime(name, sizeof(name), "hrpt_%Y%m%d_%H%M%S.png", &tmv);
            file = name;
        }
        if (frames % 60 == 0) { save(); }   // every 10 s
    }

    void HrptMode::save() {
        if (lines.empty() || outDir.empty() || file.empty()) { return; }
        std::vector<uint8_t> px;
        px.reserve(lines.size() * PIXELS);
        for (auto& l : lines) {
            for (uint16_t v : l) { px.push_back((uint8_t)(v >> 2)); }
        }
        if (writePngGrey(outDir + "/" + file, px, PIXELS, (int)lines.size()) && frames % 60 == 0) {
            emit("HRPT", fmt("%d lines", (int)lines.size()), "saved " + file);
        }
    }

    std::string HrptMode::status() {
        if (!frames) { return fmt("Looking for frame sync (carrier %+.1f kHz)", ncoFreq * rate / (2 * PI) / 1000.0); }
        return fmt("%d lines", frames);
    }
}
