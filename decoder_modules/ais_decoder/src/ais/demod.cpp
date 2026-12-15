#include "demod.h"
#include "ais.h"
#include <cmath>

namespace ais {
    static const double PI = 3.14159265358979323846;
    static const int SPS = 5;   // samples per bit at 48 kHz

    void Hdlc::reset() {
        prev = 0;
        shreg = 0;
        ones = 0;
        inFrame = false;
        bits.clear();
    }

    void Hdlc::push(int level) {
        // NRZI: no change = 1, change = 0
        int bit = (level == prev) ? 1 : 0;
        prev = level;
        shreg = ((shreg << 1) | (uint32_t)bit) & 0xFF;

        if (shreg == 0x7E) {
            // Flag: the bits collected so far end with the first 7 bits of this flag
            if (inFrame && bits.size() >= 7 + 72) {
                size_t n = bits.size() - 7;
                if (n % 8 == 0) {
                    std::vector<uint8_t> bytes(n / 8, 0);
                    for (size_t i = 0; i < n; i++) {
                        if (bits[i]) { bytes[i >> 3] |= (uint8_t)(1 << (i & 7)); }   // sent LSB first
                    }
                    if (crc16(bytes.data(), (int)bytes.size()) == CRC_RESIDUE && onFrame) { onFrame(bytes); }
                }
            }
            bits.clear();
            ones = 0;
            inFrame = true;
            return;
        }
        if (!inFrame) { return; }
        if (bit) {
            if (++ones > 6) {   // seven ones: abort
                inFrame = false;
                bits.clear();
                return;
            }
            bits.push_back(1);
        }
        else {
            if (ones == 5) {   // stuffed zero
                ones = 0;
                return;
            }
            ones = 0;
            bits.push_back(0);
        }
        if (bits.size() > 1100) {   // longer than any AIS frame (5 slots)
            inFrame = false;
            bits.clear();
        }
    }

    Channel::Channel(double offsetHz, char name) : name(name) {
        phaseInc = -2.0 * PI * offsetHz / SAMPLE_RATE;
        // Low-pass for one 25 kHz channel: cutoff 10 kHz (room for the HackRF's frequency error) at 96 kHz, Hamming window
        const int N = 41;
        double fc = 10000.0 / SAMPLE_RATE, sum = 0;
        for (int i = 0; i < N; i++) {
            double m = i - (N - 1) / 2.0;
            double h = (m == 0) ? 2 * fc : std::sin(2 * PI * fc * m) / (PI * m);
            h *= 0.54 - 0.46 * std::cos(2 * PI * i / (N - 1));
            taps.push_back((float)h);
            sum += h;
        }
        for (auto& t : taps) { t /= (float)sum; }
        hist.assign(N * 2, 0);
        for (int p = 0; p < SPS; p++) {
            hdlc[p].onFrame = [this, p](const std::vector<uint8_t>& b) { onBits(b, p); };
        }
    }

    void Channel::reset() {
        phase = 0;
        for (auto& h : hist) { h = 0; }
        histPos = 0;
        decim = 0;
        dc = 0;
        powerAvg = 0;
        noiseFloor = 1.0f;
        sampleIndex = 0;
        recent.clear();
        for (auto& h : hdlc) { h.reset(); }
    }

    void Channel::onBits(const std::vector<uint8_t>& bytes, int) {
        uint16_t crc = (uint16_t)(bytes[bytes.size() - 2] | (bytes[bytes.size() - 1] << 8));
        // The same frame is usually found by several sample phases: report it once
        for (auto it = recent.begin(); it != recent.end();) {
            if (sampleIndex - it->at > 2000) { it = recent.erase(it); }
            else if (it->crc == crc) { return; }
            else { ++it; }
        }
        recent.push_back({ crc, sampleIndex });

        Frame f;
        f.payload.assign(bytes.begin(), bytes.end() - 2);
        f.bits = (int)f.payload.size() * 8;
        f.channel = name;
        f.levelDb = 10.0f * std::log10(burstLevel + 1e-12f);
        f.freqOffsetHz = (float)(dc * 48000.0 / (2 * PI));
        levelDb = f.levelDb;
        freqOffsetHz = f.freqOffsetHz;
        if (emit) { emit(f); }
    }

    void Channel::process(const std::complex<float>* in, int count) {
        const int N = (int)taps.size();
        for (int i = 0; i < count; i++) {
            // Shift the channel to 0 Hz
            std::complex<float> rot((float)std::cos(phase), (float)std::sin(phase));
            phase += phaseInc;
            if (phase > PI) { phase -= 2 * PI; }
            else if (phase < -PI) { phase += 2 * PI; }
            std::complex<float> x = in[i] * rot;
            hist[histPos] = x;
            hist[histPos + N] = x;
            histPos = (histPos + 1) % N;
            if (++decim < 2) { continue; }   // 96 kHz -> 48 kHz
            decim = 0;

            std::complex<float> y = 0;
            const std::complex<float>* h = &hist[histPos];
            for (int k = 0; k < N; k++) { y += h[k] * taps[k]; }

            // FM discriminator
            float d = std::arg(y * std::conj(lastSample));
            lastSample = y;
            float pw = std::norm(y);
            powerAvg += 0.05f * (pw - powerAvg);
            // Slowly track the noise floor from below
            if (powerAvg < noiseFloor) { noiseFloor = powerAvg; }
            else { noiseFloor += 0.00002f * (powerAvg - noiseFloor); }
            bool burst = powerAvg > 4.0f * noiseFloor;
            if (burst) {
                // Frequency offset: mean of the discriminator since the burst started (the training sequence is
                // balanced), so it settles within a few bits; later it follows slowly
                if (!inBurst) {
                    inBurst = true;
                    burstSamples = 0;
                    dcSum = 0;
                }
                burstSamples++;
                if (burstSamples <= 400) {
                    dcSum += d;
                    dc = dcSum / burstSamples;
                }
                burstLevel = powerAvg;
            }
            else { inBurst = false; }
            // Post-detection filter about one bit long
            for (int k = 0; k < 4; k++) { smooth[k] = smooth[k + 1]; }
            smooth[4] = d - dc;
            float v = 0.5f * smooth[0] + smooth[1] + smooth[2] + smooth[3] + 0.5f * smooth[4];

            hdlc[sampleIndex % SPS].push(v > 0 ? 1 : 0);
            sampleIndex++;
        }
    }

    Demodulator::Demodulator() : chA(-CHANNEL_OFFSET, 'A'), chB(CHANNEL_OFFSET, 'B') {
        auto f = [this](Frame& fr) {
            frames++;
            if (onFrame) { onFrame(fr); }
        };
        chA.emit = f;
        chB.emit = f;
    }

    void Demodulator::process(const std::complex<float>* in, int count) {
        chA.process(in, count);
        chB.process(in, count);
    }

    void Demodulator::reset() {
        chA.reset();
        chB.reset();
    }
}
