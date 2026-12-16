#pragma once
#include <complex>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace ism {
    const double SAMPLE_RATE = 250000.0;
    const double US_PER_SAMPLE = 1e6 / SAMPLE_RATE;

    struct Pulse {
        int pulseUs, gapUs;
    };

    // One burst of on-off keyed pulses, with its level and frequency offset
    struct Packet {
        std::vector<Pulse> pulses;
        double rssiDb = 0, snrDb = 0, freqOffsetHz = 0;
    };

    // Finds OOK packets in complex baseband (power threshold above a tracked noise floor)
    class OokDetector {
    public:
        void process(const std::complex<float>* in, int count);
        void reset();
        std::function<void(const Packet&)> onPacket;
        double noiseDb() const;
        float thresholdDb = 6.0f;   // pulse start, above the noise floor
        int endGapUs = 18000;       // keep repeated remote frames with 15-16 ms sync gaps together

    private:
        void finish();
        double noise = 1e-6;
        bool inPacket = false, high = false;
        double highLevel = 0;
        int64_t edge = 0, n = 0;
        int curPulse = 0;
        Packet pkt;
        float avg[16] = {};
        double avgSum = 0;
        int ai = 0;
        std::complex<float> lastIq { 0, 0 };
        std::complex<double> phaseAcc { 0, 0 };
        int phaseN = 0;
    };

    enum class Coding { Unknown, PWM, PPM, Manchester, FSK };
    const char* codingName(Coding c);

    struct Bits {
        std::vector<uint8_t> b;
        std::string hex() const;
        uint32_t get(int at, int n) const;
    };

    struct Analysis {
        Coding coding = Coding::Unknown;
        int shortUs = 0, longUs = 0, gapShortUs = 0, gapLongUs = 0;
        std::vector<Bits> rows;
    };

    // Works out the line coding from the pulse and gap widths and slices the packet into rows of bits
    Analysis analyse(const Packet& p);
}
