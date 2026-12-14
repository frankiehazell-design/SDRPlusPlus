#include "demod.h"
#include <algorithm>
#include <cmath>

namespace acars {
    static constexpr double PI = 3.14159265358979323846;
    static constexpr uint32_t SYNC_WORD = 0x011616;         // SYN SYN SOH, first byte in the low bits
    static constexpr uint32_t SYNC_WORD_INV = 0xFEE9E9;     // same, all bits inverted
    static constexpr int MAX_PARITY_ERRORS = 4;             // give up on a block after this many

    Demodulator::Demodulator(double sampleRate) : sampleRate(sampleRate) {
        sps = (int)std::lround(sampleRate / BAUDRATE);
        if (sps < 4) { sps = 4; }

        // Carrier tracker: ~5 ms time constant, fast enough for burst starts
        carrierAlpha = (float)(1.0 / (0.005 * sampleRate));

        oscStep = 2.0 * PI * 1800.0 / sampleRate;

        // Half-sine matched filter over two bit periods (MSK pulse shape)
        int len = 2 * sps + 1;
        taps.resize(len);
        float sum = 0.0f;
        for (int i = 0; i < len; i++) {
            double t = (i - (len - 1) / 2.0) / sampleRate;
            taps[i] = (float)std::max(0.0, std::cos(2.0 * PI * 600.0 * t));
            sum += taps[i];
        }
        for (float& t : taps) { t /= sum; }

        framers.resize(2 * sps);
        reset();
    }

    void Demodulator::reset() {
        carrier = 0.0f;
        oscPhase = 0.0;
        mfBuf.assign(taps.size(), { 0.0f, 0.0f });
        mfPos = 0;
        yHist.assign(sps, { 0.0f, 0.0f });
        yPos = 0;
        for (size_t i = 0; i < framers.size(); i++) {
            framers[i] = Framer();
            framers[i].flipOnPositive = (i & 1);
        }
        sampleCount = 0;
        pending.clear();
        recent.clear();
        receiving = false;
    }

    void Demodulator::process(const std::complex<float>* in, int count) {
        const size_t ntaps = taps.size();
        for (int n = 0; n < count; n++) {
            // 1. AM envelope, normalised by the carrier
            float mag = std::abs(in[n]);
            carrier += carrierAlpha * (mag - carrier);
            float audio = (mag - carrier) / (carrier + 1e-9f);

            // 2. Mix down by 1800 Hz
            std::complex<float> mixed(audio * (float)std::cos(oscPhase), -audio * (float)std::sin(oscPhase));
            oscPhase += oscStep;
            if (oscPhase > 2.0 * PI) { oscPhase -= 2.0 * PI; }

            // Matched filter (circular buffer, oldest sample at mfPos after the write)
            mfBuf[mfPos] = mixed;
            mfPos = (mfPos + 1) % ntaps;
            std::complex<float> y(0.0f, 0.0f);
            for (size_t k = 0; k < ntaps; k++) {
                y += taps[k] * mfBuf[(mfPos + k) % ntaps];
            }

            // 3. Differential detection against the sample one bit earlier
            std::complex<float> prev = yHist[yPos];
            yHist[yPos] = y;
            yPos = (yPos + 1) % sps;
            std::complex<float> z = y * std::conj(prev);
            float q = z.imag() / (std::abs(z) + 1e-20f);

            // 4. Hand the soft value to the two framers of this sampling phase
            int phase = (int)(sampleCount % sps);
            feed(framers[2 * phase], q);
            feed(framers[2 * phase + 1], q);

            sampleCount++;
        }

        flushPending(false);

        carrierDb = (carrier > 1e-9f) ? 20.0f * std::log10(carrier) : -120.0f;
        bool rx = false;
        for (const auto& f : framers) {
            if (f.state != Framer::HUNT && f.parityErrors == 0 && f.block.bytes.size() >= 4) { rx = true; break; }
        }
        receiving = rx;
    }

    void Demodulator::feed(Framer& f, float q) {
        bool changed = f.flipOnPositive ? (q > 0.0f) : (q < 0.0f);
        int bit = f.lastBit ^ (changed ? 1 : 0);
        f.lastBit = bit;
        pushBit(f, bit);
    }

    void Demodulator::resetFramer(Framer& f) {
        f.state = Framer::HUNT;
        f.shift = 0;
        f.cur = 0;
        f.nbits = 0;
        f.parityErrors = 0;
        f.block.bytes.clear();
    }

    void Demodulator::pushBit(Framer& f, int bit) {
        if (f.state == Framer::HUNT) {
            // Bits arrive LSB first; keep the last 24 with the oldest in bit 0
            f.shift = ((f.shift >> 1) | ((uint32_t)bit << 23)) & 0xFFFFFF;
            if (f.shift == SYNC_WORD || f.shift == SYNC_WORD_INV) {
                f.invert = (f.shift == SYNC_WORD_INV);
                f.state = Framer::TEXT;
                f.cur = 0;
                f.nbits = 0;
                f.parityErrors = 0;
                f.block.bytes.clear();
            }
            return;
        }

        if (f.invert) { bit ^= 1; }
        f.cur = (uint8_t)((f.cur >> 1) | (bit << 7));
        if (++f.nbits < 8) { return; }
        f.nbits = 0;
        uint8_t byte = f.cur;

        switch (f.state) {
        case Framer::TEXT:
            f.block.bytes.push_back(byte);
            if (!oddParity(byte) && ++f.parityErrors > MAX_PARITY_ERRORS) {
                resetFramer(f);
                return;
            }
            if (byte == CHR_ETX || byte == CHR_ETB) {
                f.state = Framer::BCS1;
            }
            else if (f.block.bytes.size() > MAX_BLOCK_LEN) {
                resetFramer(f);
            }
            return;
        case Framer::BCS1:
            f.block.bcs[0] = byte;
            f.state = Framer::BCS2;
            return;
        case Framer::BCS2:
            f.block.bcs[1] = byte;
            finishBlock(f);
            resetFramer(f);
            return;
        default:
            return;
        }
    }

    void Demodulator::finishBlock(Framer& f) {
        Message msg;
        BlockResult res = decodeBlock(f.block, msg);
        if (res != BlockResult::OK && res != BlockResult::CORRECTED) { return; }
        msg.levelDb = carrierDb;

        // Neighbouring sampling phases decode the same block a few samples apart.
        // Hold each result briefly and keep the copy that needed the fewest corrections.
        std::string key;
        key += msg.mode;
        key += msg.registration + '\x1f' + msg.label + '\x1f' + msg.blockId + '\x1f' + msg.msgNo + '\x1f' + msg.flightId + '\x1f' + msg.text;

        for (const auto& r : recent) {
            if (r.first == key) { return; }
        }
        for (auto& p : pending) {
            if (p.key == key) {
                if (msg.correctedBits < p.msg.correctedBits) { p.msg = msg; }
                return;
            }
        }
        pending.push_back({ msg, key, sampleCount + (uint64_t)(4 * sps) });
    }

    void Demodulator::flushPending(bool force) {
        // Forget dedupe keys after ~3 seconds
        uint64_t window = (uint64_t)(3.0 * sampleRate);
        recent.erase(std::remove_if(recent.begin(), recent.end(), [&](const std::pair<std::string, uint64_t>& r) {
            return sampleCount > r.second + window;
        }), recent.end());

        for (size_t i = 0; i < pending.size();) {
            if (force || sampleCount >= pending[i].deadline) {
                Pending p = pending[i];
                pending.erase(pending.begin() + i);
                recent.push_back({ p.key, sampleCount });
                if (p.msg.correctedBits) { messagesCorrected++; }
                else { messagesOk++; }
                if (onMessage) { onMessage(p.msg); }
            }
            else {
                i++;
            }
        }
    }
}
