#include "demod.h"
#include <cmath>

namespace sonde {
    static const double PI = 3.14159265358979323846;

    static int popcount64(uint64_t v) {
        int c = 0;
        while (v) {
            v &= v - 1;
            c++;
        }
        return c;
    }

    void Rs41Demod::reset() {
        // Channel filter: 6.5 kHz low-pass (GFSK +-2.4 kHz at 4800 Bd, plus some frequency error), Hamming window
        const int N = 33;
        taps.clear();
        double fc = 6500.0 / SAMPLE_RATE, sum = 0;
        for (int i = 0; i < N; i++) {
            double m = i - (N - 1) / 2.0;
            double h = (m == 0) ? 2 * fc : std::sin(2 * PI * fc * m) / (PI * m);
            h *= 0.54 - 0.46 * std::cos(2 * PI * i / (N - 1));
            taps.push_back((float)h);
            sum += h;
        }
        for (auto& t : taps) { t /= (float)sum; }
        hist.assign(2 * N, 0);
        histPos = 0;
        dc = 0;
        powerAvg = 0;
        for (auto& b : box) { b = 0; }
        boxPos = 0;
        lastV = 0;
        bitPhase = 0;
        shreg = 0;
        inFrame = false;
        raw.clear();
        // Header bytes go out LSB first; in shreg the oldest bit is the highest
        headerBits = 0;
        for (int i = 0; i < 8; i++) {
            for (int b = 0; b < 8; b++) { headerBits = (headerBits << 1) | ((RS41_HEADER_RAW[i] >> b) & 1); }
        }
    }

    void Rs41Demod::pushBit(int bit) {
        if (inFrame) {
            if (inverted) { bit ^= 1; }
            int byte = bitCount >> 3;
            if ((bitCount & 7) == 0) { raw.push_back(0); }
            if (bit) { raw[byte] |= (uint8_t)(1 << (bitCount & 7)); }
            bitCount++;
            // The frame-type byte (0x38) says whether this is a 320 or 518 byte frame
            if (bitCount == 0x39 * 8) {
                uint8_t type = raw[0x38] ^ RS41_MASK[0x38 % 64];
                frameLen = (type == 0xF0) ? RS41_FRAME_EXT : RS41_FRAME_STD;
            }
            if (bitCount == frameLen * 8) {
                inFrame = false;
                std::vector<uint8_t> frame(frameLen);
                for (int i = 0; i < frameLen; i++) { frame[i] = raw[i] ^ RS41_MASK[i % 64]; }
                frames++;
                if (onFrame) { onFrame(frame); }
            }
            return;
        }
        shreg = (shreg << 1) | (uint64_t)bit;
        // Allow a few bit errors in the 64-bit header; either FM polarity
        int e = popcount64(shreg ^ headerBits);
        int ei = popcount64(~shreg ^ headerBits);
        if (e <= 4 || ei <= 4) {
            inverted = ei < e;
            inFrame = true;
            raw.assign(RS41_HEADER_RAW, RS41_HEADER_RAW + 8);
            bitCount = 64;
            frameLen = RS41_FRAME_STD;
        }
    }

    void Rs41Demod::process(const std::complex<float>* in, int count) {
        const double step = BAUD / SAMPLE_RATE;
        for (int i = 0; i < count; i++) {
            const int N = (int)taps.size();
            hist[histPos] = in[i];
            hist[histPos + N] = in[i];
            histPos = (histPos + 1) % N;
            std::complex<float> y = 0;
            const std::complex<float>* h = &hist[histPos];
            for (int k = 0; k < N; k++) { y += h[k] * taps[k]; }
            float d = std::arg(y * std::conj(last));
            last = y;
            powerAvg += 0.001f * (std::norm(in[i]) - powerAvg);
            // The scrambled data is balanced, so the mean is the frequency offset
            dc += 0.0005f * (d - dc);
            // About half a bit of smoothing
            box[boxPos] = d - dc;
            boxPos = (boxPos + 1) % 5;
            float v = box[0] + box[1] + box[2] + box[3] + box[4];

            if ((v > 0) != (lastV > 0)) {
                double err = bitPhase < 0.5 ? bitPhase : bitPhase - 1.0;
                bitPhase -= 0.2 * err;
            }
            lastV = v;
            double before = bitPhase;
            bitPhase += step;
            if (before < 0.5 && bitPhase >= 0.5) { pushBit(v > 0 ? 1 : 0); }
            if (bitPhase >= 1.0) { bitPhase -= 1.0; }
            if (bitPhase < 0) { bitPhase += 1.0; }
        }
        freqOffsetHz = (float)(dc * SAMPLE_RATE / (2 * PI));
        levelDb = 10.0f * std::log10(powerAvg + 1e-12f);
    }
}
