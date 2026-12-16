#include "demod.h"
#include <cmath>

namespace aprs {
    static const double PI = 3.14159265358979323846;

    AfskSlicer::AfskSlicer(float spaceGain) : spaceGain(spaceGain) {}

    void AfskSlicer::reset() {
        last = 0;
        bitPhase = 0;
        hdlc.reset();
    }

    void AfskSlicer::push(float markPower, float spacePower) {
        float v = markPower - spaceGain * spacePower;
        // Bit clock: transitions should fall on bit boundaries (phase 0); sample in the middle (phase 0.5)
        if ((v > 0) != (last > 0)) {
            double err = bitPhase < 0.5 ? bitPhase : bitPhase - 1.0;
            bitPhase -= 0.25 * err;
        }
        last = v;
        double before = bitPhase;
        bitPhase += BAUD / SAMPLE_RATE;
        if (before < 0.5 && bitPhase >= 0.5) { hdlc.push(v > 0 ? 1 : 0); }
        if (bitPhase >= 1.0) { bitPhase -= 1.0; }
        if (bitPhase < 0) { bitPhase += 1.0; }
    }

    G3ruhSlicer::G3ruhSlicer(double baud) : baud(baud) {
        // Butterworth low-pass at 0.625 x the bit rate (6 kHz at 9600), bilinear transform
        double w = std::tan(PI * 0.625 * baud / SAMPLE_RATE), q = std::sqrt(0.5), n = 1.0 / (1.0 + w / q + w * w);
        b0 = w * w * n;
        b1 = 2 * b0;
        b2 = b0;
        a1 = 2 * (w * w - 1) * n;
        a2 = (1 - w / q + w * w) * n;
        reset();
    }

    void G3ruhSlicer::reset() {
        z1 = z2 = dc = last = bitPhase = 0;
        sr = 0;
        hdlc.reset();
    }

    std::vector<int> G3ruhSlicer::scramble(const std::vector<int>& in) {
        std::vector<int> out;
        uint32_t r = 0;
        for (int b : in) {
            int o = b ^ (int)((r >> 11) & 1) ^ (int)((r >> 16) & 1);
            r = (r << 1) | (uint32_t)o;
            out.push_back(o);
        }
        return out;
    }

    void G3ruhSlicer::push(float x) {
        double y = b0 * x + z1;
        z1 = b1 * x - a1 * y + z2;
        z2 = b2 * x - a2 * y;
        dc += (y - dc) * 0.0005;
        double v = y - dc;
        // Bit clock from zero crossings; at 5 samples a bit, place the crossing between samples
        if ((v > 0) != (last > 0)) {
            double frac = last / (last - v);                       // where between the two samples it crossed
            double ph = bitPhase - (1.0 - frac) * baud / SAMPLE_RATE;
            if (ph < 0) { ph += 1.0; }
            double err = ph < 0.5 ? ph : ph - 1.0;
            bitPhase -= 0.3 * err;
            if (bitPhase < 0) { bitPhase += 1.0; }
        }
        last = v;
        double before = bitPhase;
        bitPhase += baud / SAMPLE_RATE;
        if (bitPhase >= 1.0) { bitPhase -= 1.0; }
        if (before < 0.5 && (bitPhase >= 0.5 || bitPhase < before)) {
            int in = v > 0 ? 1 : 0;
            int out = in ^ (int)((sr >> 11) & 1) ^ (int)((sr >> 16) & 1);
            sr = (sr << 1) | (uint32_t)in;
            hdlc.push(out);
        }
    }

    Demodulator::Demodulator() {
        markStep = std::polar(1.0, -2 * PI * MARK_HZ / SAMPLE_RATE);
        spaceStep = std::polar(1.0, -2 * PI * SPACE_HZ / SAMPLE_RATE);
        // Different mark/space balances: flat audio, and audio with pre-emphasis (space louder) or de-emphasis
        for (float g : { 1.0f, 0.35f, 2.8f }) { slicers.emplace_back(g); }
        for (auto& s : slicers) {
            s.hdlc.onFrame = [this](const std::vector<uint8_t>& b) { frameFound(b, false); };
        }
        g3ruh.hdlc.onFrame = [this](const std::vector<uint8_t>& b) { frameFound(b, true); };
        g3ruh4800.hdlc.onFrame = [this](const std::vector<uint8_t>& b) { frameFound(b, true); };
        reset();
    }

    void Demodulator::reset() {
        for (int i = 0; i < WIN; i++) {
            hist[i] = 0;
            markHist[i] = 0;
            spaceHist[i] = 0;
        }
        markSum = spaceSum = 0;
        markRot = spaceRot = 1;
        pos = 0;
        n = 0;
        recent.clear();
        for (auto& s : slicers) { s.reset(); }
        g3ruh.reset();
        g3ruh4800.reset();
    }

    void Demodulator::frameFound(const std::vector<uint8_t>& bytes, bool fast) {
        uint16_t crc = (uint16_t)(bytes[bytes.size() - 2] | (bytes[bytes.size() - 1] << 8));
        for (auto it = recent.begin(); it != recent.end();) {
            if (n - it->at > 48000) { it = recent.erase(it); }
            else if (it->crc == crc) { return; }
            else { ++it; }
        }
        recent.push_back({ crc, n });
        frames++;
        if (fast) { frames9600++; }
        levelDb = 10.0f * std::log10(powerAvg + 1e-12f);
        if (onFrame) { onFrame(std::vector<uint8_t>(bytes.begin(), bytes.end() - 2)); }
    }

    void Demodulator::processAudio(const float* audio, int count) {
        for (int i = 0; i < count; i++) {
            float x = audio[i];
            // Sliding DFT over one bit for each tone
            std::complex<double> m = markRot * (double)x, s = spaceRot * (double)x;
            markSum += m - markHist[pos];
            spaceSum += s - spaceHist[pos];
            markHist[pos] = m;
            spaceHist[pos] = s;
            pos = (pos + 1) % WIN;
            markRot *= markStep;
            spaceRot *= spaceStep;
            if ((++n & 1023) == 0) {
                // Keep the oscillators on the unit circle and refresh the sums to stop rounding drift
                markRot /= std::abs(markRot);
                spaceRot /= std::abs(spaceRot);
                markSum = spaceSum = 0;
                for (int k = 0; k < WIN; k++) {
                    markSum += markHist[k];
                    spaceSum += spaceHist[k];
                }
            }
            float mp = (float)std::norm(markSum), sp = (float)std::norm(spaceSum);
            for (auto& sl : slicers) { sl.push(mp, sp); }
            g3ruh.push(x);
            g3ruh4800.push(x);
        }
    }

    void Demodulator::process(const std::complex<float>* in, int count) {
        std::vector<float> audio(count);
        for (int i = 0; i < count; i++) {
            audio[i] = std::arg(in[i] * std::conj(lastIq));
            lastIq = in[i];
            powerAvg += 0.001f * (std::norm(in[i]) - powerAvg);
        }
        processAudio(audio.data(), count);
    }
}
