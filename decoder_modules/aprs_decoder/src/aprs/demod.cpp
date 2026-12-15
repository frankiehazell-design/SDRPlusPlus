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

    Demodulator::Demodulator() {
        markStep = std::polar(1.0, -2 * PI * MARK_HZ / SAMPLE_RATE);
        spaceStep = std::polar(1.0, -2 * PI * SPACE_HZ / SAMPLE_RATE);
        // Different mark/space balances: flat audio, and audio with pre-emphasis (space louder) or de-emphasis
        for (float g : { 1.0f, 0.35f, 2.8f }) { slicers.emplace_back(g); }
        for (auto& s : slicers) {
            s.hdlc.onFrame = [this](const std::vector<uint8_t>& b) { frameFound(b); };
        }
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
    }

    void Demodulator::frameFound(const std::vector<uint8_t>& bytes) {
        uint16_t crc = (uint16_t)(bytes[bytes.size() - 2] | (bytes[bytes.size() - 1] << 8));
        for (auto it = recent.begin(); it != recent.end();) {
            if (n - it->at > 48000) { it = recent.erase(it); }
            else if (it->crc == crc) { return; }
            else { ++it; }
        }
        recent.push_back({ crc, n });
        frames++;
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
