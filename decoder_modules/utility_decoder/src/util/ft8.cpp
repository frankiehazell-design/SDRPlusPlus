#include "ft8.h"
#include <algorithm>
#include <chrono>
#include <cstring>

extern "C" {
#include "../ft8lib/decode.h"
#include "../ft8lib/message.h"
}

namespace util {
    void fft(std::vector<std::complex<float>>& a) {
        size_t n = a.size();
        for (size_t i = 1, j = 0; i < n; i++) {
            size_t bit = n >> 1;
            for (; j & bit; bit >>= 1) { j ^= bit; }
            j ^= bit;
            if (i < j) { std::swap(a[i], a[j]); }
        }
        for (size_t len = 2; len <= n; len <<= 1) {
            double ang = -2 * PI / (double)len;
            std::complex<float> wl((float)std::cos(ang), (float)std::sin(ang));
            for (size_t i = 0; i < n; i += len) {
                std::complex<float> w(1, 0);
                for (size_t k = 0; k < len / 2; k++) {
                    std::complex<float> u = a[i + k], v = a[i + k + len / 2] * w;
                    a[i + k] = u + v;
                    a[i + k + len / 2] = u - v;
                    w *= wl;
                }
            }
        }
    }

    // Symbol blocks of 2048 samples (FT8, 0.16 s) or 512 (FT4, 0.048 s), so the FFT (2 blocks: half-tone bins)
    // is a power of two
    double FtxMode::iqRate(bool ft4) { return ft4 ? 512.0 / 0.048 : 2048.0 / 0.160; }

    FtxMode::FtxMode(bool ft4) : ft4(ft4) {
        rate = iqRate(ft4);
        slotSec = ft4 ? 7.5 : 15.0;
        slotLen = (int)std::lround(rate * slotSec);
        reset();
    }

    void FtxMode::reset() {
        slot.clear();
        slotStart = -1;
        if (!fixedTime) { sampleUtc = -1; }
        mixPh = 0;
        for (int k = 0; k < 2; k++) {
            lpI[k].lowpass(1550.0, rate, k ? 1.31 : 0.54);
            lpQ[k].lowpass(1550.0, rate, k ? 1.31 : 0.54);
            lpI[k].reset();
            lpQ[k].reset();
        }
    }

    void FtxMode::setTime(double utc) {
        sampleUtc = utc;
        fixedTime = true;
        slot.clear();
        slotStart = -1;
    }

    static double nowUtc() {
        using namespace std::chrono;
        return duration_cast<microseconds>(system_clock::now().time_since_epoch()).count() / 1e6;
    }

    void FtxMode::process(const cf* iq, int n) {
        if (!fixedTime) {
            // Live: the clock at the end of this block, less its length
            sampleUtc = nowUtc() - n / rate;
        }
        double dph = 2 * PI * 1500.0 / rate;
        for (int i = 0; i < n; i++) {
            double t = sampleUtc + i / rate;
            double s = std::floor(t / slotSec) * slotSec;
            if (slotStart < 0) {
                // Wait for the next boundary
                if (t - s > 1.0 / rate) { continue; }
                slotStart = s;
            }
            if (s > slotStart + 0.5 * slotSec) {
                // A new slot began: decode the last one (a slot cut short by a gap still decodes what it holds)
                decodeSlot(slot);
                slot.clear();
                slotStart = s;
            }
            // USB audio: shift the -1.5..+1.5 kHz baseband up by 1.5 kHz and take the real part
            mixPh += dph;
            if (mixPh > PI) { mixPh -= 2 * PI; }
            float zi = lpI[1].step(lpI[0].step(iq[i].real())), zq = lpQ[1].step(lpQ[0].step(iq[i].imag()));
            cf z = cf(zi, zq) * cf((float)std::cos(mixPh), (float)std::sin(mixPh));
            if ((int)slot.size() < slotLen) { slot.push_back(z.real()); }
        }
        sampleUtc += n / rate;
    }

    int FtxMode::decodeSlot(const std::vector<float>& audio) {
        const int block = ft4 ? 512 : 2048, nfft = 2 * block, sub = block / 2;   // time_osr 2, freq_osr 2
        const int minBin = (int)(200 * (ft4 ? 0.048 : 0.160)), maxBin = (int)(3000 * (ft4 ? 0.048 : 0.160)) + 1;
        const int numBins = maxBin - minBin;
        const int maxBlocks = (int)(slotSec / (ft4 ? 0.048 : 0.160));
        if ((int)audio.size() < block * 20) { return 0; }

        std::vector<uint8_t> mag((size_t)maxBlocks * 2 * 2 * numBins);
        ftx_waterfall_t wf;
        wf.max_blocks = maxBlocks;
        wf.num_blocks = 0;
        wf.num_bins = numBins;
        wf.time_osr = 2;
        wf.freq_osr = 2;
        wf.block_stride = 2 * 2 * numBins;
        wf.mag = mag.data();
        wf.protocol = ft4 ? FTX_PROTOCOL_FT4 : FTX_PROTOCOL_FT8;

        std::vector<float> win(nfft), last(nfft, 0.0f);
        for (int i = 0; i < nfft; i++) {
            float x = (float)std::sin(PI * i / nfft);
            win[i] = 2.0f / nfft * x * x;
        }
        std::vector<std::complex<float>> buf(nfft);
        size_t pos = 0;
        while (wf.num_blocks < maxBlocks && pos + block <= audio.size()) {
            int off = wf.num_blocks * wf.block_stride;
            for (int ts = 0; ts < 2; ts++) {
                std::copy(last.begin() + sub, last.end(), last.begin());
                std::copy(audio.begin() + pos, audio.begin() + pos + sub, last.end() - sub);
                pos += sub;
                for (int i = 0; i < nfft; i++) { buf[i] = std::complex<float>(win[i] * last[i], 0); }
                fft(buf);
                for (int fs = 0; fs < 2; fs++) {
                    for (int bin = minBin; bin < maxBin; bin++) {
                        float m2 = std::norm(buf[bin * 2 + fs]);
                        float db = 10.0f * std::log10(1e-12f + m2);
                        int scaled = (int)(2 * db + 240);
                        mag[off++] = (uint8_t)std::clamp(scaled, 0, 255);
                    }
                }
            }
            wf.num_blocks++;
        }

        const int maxCand = 140;
        std::vector<ftx_candidate_t> cand(maxCand);
        int nc = ftx_find_candidates(&wf, maxCand, cand.data(), 10);
        std::set<std::string> seen;
        int count = 0;
        for (int i = 0; i < nc; i++) {
            ftx_message_t msg;
            ftx_decode_status_t st;
            if (!ftx_decode_candidate(&wf, &cand[i], 25, &msg, &st)) { continue; }
            char text[64] = { 0 };
            ftx_message_offsets_t offs;
            if (ftx_message_decode(&msg, NULL, text, &offs) != FTX_MESSAGE_RC_OK) { continue; }
            if (!seen.insert(text).second) { continue; }
            float hz = (minBin + (cand[i].freq_offset + cand[i].freq_sub / 2.0f)) / (ft4 ? 0.048f : 0.160f);
            float dt = (cand[i].time_offset + cand[i].time_sub / 2.0f) * (ft4 ? 0.048f : 0.160f) - (ft4 ? 0.5f : 0.5f);
            emit(ft4 ? "FT4" : "FT8", text, fmt("%.0f Hz audio, dt %+.1f s, score %d", hz, dt, cand[i].score));
            count++;
        }
        slots++;
        lastCount = count;
        return count;
    }

    std::string FtxMode::status() {
        if (slots == 0) { return fmt("Waiting for the next %s slot (needs the PC clock right to a second)", ft4 ? "7.5 s" : "15 s"); }
        return fmt("%d slots decoded, %d messages in the last", slots, lastCount);
    }
}
