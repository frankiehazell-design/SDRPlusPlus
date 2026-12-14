#pragma once
#include <atomic>
#include <complex>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>
#include "message.h"

// ACARS demodulator: AM envelope -> 2400 bps MSK (1200/2400 Hz tones) -> bits -> blocks.
// Plain C++ with no SDR++ dependencies so it can be unit tested on its own.
//
// How it works:
//  1. AM demodulate the complex channel (magnitude), remove the carrier and normalise by it.
//  2. Mix the audio down by 1800 Hz (the centre of the two MSK tones) and run a
//     half-sine matched filter spanning two bits.
//  3. One-bit differential phase detection: the phase advances by +90 deg over a bit
//     for one tone and -90 deg for the other, so sign(Im(y[n] * conj(y[n-T]))) gives
//     whether the data bit changed.
//  4. Instead of a timing loop, every one of the T sampling phases runs its own
//     framer. ACARS has very little training before the sync bytes, and clock drift
//     over even the longest block is a fraction of a sample, so a fixed phase works.
//     Each phase also tries both tone conventions; SYN SYN SOH and the CRC select the
//     right one. Duplicate decodes from neighbouring phases are merged.
namespace acars {
    class Demodulator {
    public:
        static constexpr double BAUDRATE = 2400.0;

        // sampleRate must be an integer multiple of 2400 (24000 recommended)
        explicit Demodulator(double sampleRate = 24000.0);

        void reset();

        // Complex baseband of one AM channel (carrier near 0 Hz)
        void process(const std::complex<float>* in, int count);

        // Emit any decoded messages still held for deduplication
        void flush() { flushPending(true); }

        // Called from the processing thread for every decoded (deduplicated) message
        std::function<void(const Message&)> onMessage;

        // Status for the UI (safe to read from another thread)
        std::atomic<uint64_t> messagesOk{ 0 };
        std::atomic<uint64_t> messagesCorrected{ 0 };
        std::atomic<float> carrierDb{ -120.0f };
        std::atomic<bool> receiving{ false };

    private:
        struct Framer {
            enum State { HUNT, TEXT, BCS1, BCS2 };
            bool flipOnPositive = false; // which tone means "bit changed"
            int lastBit = 0;
            uint32_t shift = 0;
            State state = HUNT;
            bool invert = false;
            uint8_t cur = 0;
            int nbits = 0;
            int parityErrors = 0;
            RawBlock block;
        };

        struct Pending {
            Message msg;
            std::string key;
            uint64_t deadline;
        };

        void feed(Framer& f, float q);
        void pushBit(Framer& f, int bit);
        void finishBlock(Framer& f);
        void flushPending(bool force);
        static void resetFramer(Framer& f);

        double sampleRate;
        int sps; // samples per bit

        // AM stage
        float carrier = 0.0f;
        float carrierAlpha;

        // Mixer
        double oscPhase = 0.0;
        double oscStep;

        // Matched filter
        std::vector<float> taps;
        std::vector<std::complex<float>> mfBuf;
        size_t mfPos = 0;

        // Differential detector history
        std::vector<std::complex<float>> yHist;
        size_t yPos = 0;

        std::vector<Framer> framers; // 2 per sampling phase
        uint64_t sampleCount = 0;

        std::vector<Pending> pending;
        std::vector<std::pair<std::string, uint64_t>> recent; // recently emitted keys
    };
}
