#include "demod.h"
#include "modes.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace adsb {
    // At 4 MHz: 4 samples per microsecond, 2 per half-bit
    static const int PREAMBLE = 32;
    static const int MAX_FRAME = PREAMBLE + 112 * 4 + 8;

    void Demodulator::reset() {
        mag.clear();
        magStart = 0;
        noise = 1e-3f;
    }

    void Demodulator::process(const std::complex<float>* in, int count) {
        size_t old = mag.size();
        mag.resize(old + count);
        for (int i = 0; i < count; i++) { mag[old + i] = std::abs(in[i]); }

        // Noise floor: median of a sparse subset of samples, so aircraft pulses don't pull it up
        if (count >= 256) {
            std::vector<float> s;
            s.reserve(count / 16 + 1);
            for (int i = 0; i < count; i += 16) { s.push_back(mag[old + i]); }
            std::nth_element(s.begin(), s.begin() + s.size() / 2, s.end());
            float med = s[s.size() / 2];
            noise = (noise <= 1e-3f && magStart == 0) ? med : noise + 0.2f * (med - noise);
        }
        noiseDb = 20.0f * std::log10(std::max(noise, 1e-9f));

        const float* m = mag.data();
        size_t pos = 1;
        while (pos + MAX_FRAME < mag.size()) {
            // Preamble: pulses at 0, 1.0, 3.5 and 4.5 us; quiet in between
            float high = (m[pos] + m[pos + 1] + m[pos + 4] + m[pos + 5] + m[pos + 14] + m[pos + 15] + m[pos + 18] + m[pos + 19]) * 0.125f;
            if (high < 2.0f * noise || m[pos] < m[pos - 1]) {
                pos++;
                continue;
            }
            float low = (m[pos + 2] + m[pos + 3] + m[pos + 7] + m[pos + 8] + m[pos + 9] + m[pos + 10] + m[pos + 11] + m[pos + 12] +
                         m[pos + 16] + m[pos + 17] + m[pos + 21] + m[pos + 22] + m[pos + 23] + m[pos + 24] + m[pos + 25] + m[pos + 26]) * 0.0625f;
            float minPulse = std::min(std::min(m[pos] + m[pos + 1], m[pos + 4] + m[pos + 5]),
                                      std::min(m[pos + 14] + m[pos + 15], m[pos + 18] + m[pos + 19])) * 0.5f;
            if (high < 2.0f * low || minPulse < 0.5f * high) {
                pos++;
                continue;
            }
            preambles++;

            // The pulse edges may fall between samples: try the neighbouring alignments too
            bool ok = false;
            for (int off : { 0, 1, -1 }) {
                if (tryDecode(pos + off)) {
                    ok = true;
                    break;
                }
            }
            if (ok) { pos += PREAMBLE + 56 * 4; }   // skip at least a short frame
            else { pos++; }
        }

        // Keep the unprocessed tail
        size_t drop = (pos > 1) ? pos - 1 : 0;
        mag.erase(mag.begin(), mag.begin() + drop);
        magStart += drop;
    }

    bool Demodulator::tryDecode(size_t pos) {
        const float* m = mag.data() + pos + PREAMBLE;
        Frame f;
        memset(f.data, 0, sizeof(f.data));
        float peak = 0.0f;

        auto readBit = [&](int i) {
            float a = m[i * 4] + m[i * 4 + 1];
            float b = m[i * 4 + 2] + m[i * 4 + 3];
            peak += std::max(a, b);
            return a > b ? 1 : 0;
        };

        int df = 0;
        for (int i = 0; i < 5; i++) {
            int b = readBit(i);
            df = (df << 1) | b;
            if (b) { f.data[0] |= (uint8_t)(0x80 >> i); }
        }
        if (!(df == 0 || df == 4 || df == 5 || df == 11 || df == 16 || df == 17 || df == 18 || df == 20 || df == 21)) { return false; }
        f.bits = frameBits(df);
        for (int i = 5; i < f.bits; i++) {
            if (readBit(i)) { f.data[i >> 3] |= (uint8_t)(0x80 >> (i & 7)); }
        }
        f.levelDb = 20.0f * std::log10(std::max(peak / (2.0f * f.bits), 1e-9f));
        f.sample = magStart + pos;
        f.fixedBit = -1;

        uint32_t r = residue(f.data, f.bits);
        uint32_t addr = 0;
        if (df == 17 || df == 18) {
            if (r != 0) {
                f.fixedBit = fixSingleBit(f.data);
                if (f.fixedBit < 0) { return false; }
                // A corrected frame could be a miscorrected two-error frame: only trust it for known aircraft
                if (!isKnown || !isKnown(getBits(f.data, 9, 32))) { return false; }
                framesFixed++;
            }
        }
        else if (df == 11) {
            // The low 7 bits of the parity may carry the interrogator's code
            uint32_t icao = getBits(f.data, 9, 32);
            if (r != 0 && !(r < 0x80 && isKnown && isKnown(icao))) { return false; }
        }
        else {
            // Address/parity: the residue is the aircraft address
            if (!isKnown || !isKnown(r)) { return false; }
            addr = r;
        }

        framesOk++;
        if (onFrame) { onFrame(f, addr); }
        return true;
    }
}
