#pragma once
#include <complex>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

// Pictures sent as audio tones: SSTV (slow-scan TV, amateurs and the ISS) and HF weather fax (WEFAX).
// Both are frequency-modulated audio between 1500 Hz (black) and 2300 Hz (white), so both decoders work from
// one instantaneous-frequency track. The front end takes 48 kS/s IQ from a VFO and handles both ways the audio
// is carried: SSB on HF (the IQ already is the audio, shifted) and FM on VHF (the ISS uses FM).
namespace img {
    typedef std::complex<float> cf;
    const double IQ_RATE = 48000.0;
    const double FS = 12000.0;        // tracker rate
    const double CENTRE = 1900.0;     // audio frequency that sits at 0 Hz after the front end

    // 48 kS/s IQ -> 12 kS/s complex audio, 1900 Hz at 0 Hz. USB: put the VFO centre on the middle of the
    // signal (the 1900 Hz point). FM: put the VFO on the carrier.
    class Frontend {
    public:
        Frontend();
        void process(const cf* in, int n, bool fm, std::vector<cf>& out);

    private:
        std::vector<float> taps;
        std::vector<cf> hist;
        size_t phaseIn = 0;
        cf prevIq = 0;
        double mixPh = 0;
    };

    // Complex audio -> audio frequency in Hz, one value per sample
    class FreqTracker {
    public:
        void process(const cf* x, int n, std::vector<float>& f);

    private:
        cf prev = 0, z1 = 0, z2 = 0;
    };

    // ---- SSTV ----------------------------------------------------------------------------------------
    enum Family { FAM_MARTIN, FAM_SCOTTIE, FAM_ROBOT36, FAM_PD };

    struct SstvMode {
        const char* name;
        int vis;
        Family family;
        int width, height;
        double syncMs, porchMs, scanMs, sepMs;
        double lineMs() const;       // one transmitted line (PD: a pair of image lines)
        double syncOffsetMs() const; // where the sync pulse sits inside the line
    };
    const std::vector<SstvMode>& sstvModes();
    const SstvMode* sstvModeByVis(int vis);

    class Sstv {
    public:
        void reset();
        void process(const float* f, int n);
        // Start receiving now without a VIS header (tuned in late, or VIS lost)
        void forceStart(int modeIndex);

        bool receiving() const { return rx; }
        const SstvMode* mode() const { return md; }
        int linesDone() const { return lineDone; }
        double slantPpm() const { return ppm; }

        // The current picture, RGB, mode width x height
        std::vector<uint8_t> image;
        int width = 0, height = 0;
        std::function<void(const SstvMode&)> onStart;
        std::function<void()> onLine;
        std::function<void(bool complete)> onEnd;

    private:
        double meanF(long long a, long long b) const;     // mean frequency over [a, b) (absolute sample index)
        double belowSync(long long a, long long b) const;  // share of samples under 1350 Hz
        void tryVis();
        void startImage(const SstvMode* m, long long startSample);
        void decodeLines();
        bool findSync(long long expect, long long win, long long& at);
        void decodeLine(int k, long long lineStart);
        void pixelRow(long long start, double durMs, int w, std::vector<uint8_t>& out) const;
        void finish(bool complete);

        std::vector<double> cumF;     // prefix sums from sample index 'base'
        std::vector<int> cumLow;
        long long base = 0, total = 0;
        bool rx = false;
        const SstvMode* md = nullptr;
        long long t0 = 0;             // expected sync of line 0
        int lineK = 0, lineDone = 0, misses = 0;
        std::vector<std::pair<int, double>> syncs;   // accepted (line, sample)
        double fitA = 0, fitB = 0;
        int sinceVisCheck = 0;
        long long visChecked = 0;
        double ppm = 0;
        std::vector<uint8_t> chromaR;  // Robot 36: R-Y row waiting for its B-Y partner
        std::vector<uint8_t> prevY;    // and that line's luminance
    };

    // ---- WEFAX ---------------------------------------------------------------------------------------
    class Wefax {
    public:
        void reset();
        void process(const float* f, int n);
        void forceStart();            // free-running lines from now (no start tone heard)
        void stop();

        double lpm = 120.0;           // lines per minute
        double ppm = 0.0;             // receiver clock correction (slant)
        static const int WIDTH = 1809;   // IOC 576

        enum State { IDLE, START_TONE, PHASING, IMAGE };
        State state() const { return st; }
        std::vector<uint8_t> image;   // grey, WIDTH x lines
        int lines() const { return (int)(image.size() / WIDTH); }
        int phaseOffset() const { return offset; }
        std::function<void()> onStart, onLine;
        std::function<void(bool complete)> onEnd;

    private:
        void block();                 // tone detection every 0.25 s
        void takeLines();
        std::vector<float> buf;       // frequency samples not yet used for lines
        std::vector<float> blk;
        State st = IDLE;
        int startBlocks = 0, stopBlocks = 0, quietBlocks = 0;
        double linePos = 0;           // fractional sample position of the next line start in buf
        int offset = 0;               // phasing: pixel where the line starts
        std::vector<std::vector<uint8_t>> phasing;
        bool phasingDone = false;
    };

    // ---- Shared --------------------------------------------------------------------------------------
    void ycrcbToRgb(int y, int cr, int cb, uint8_t* rgb);
    bool writePng(const std::string& path, const std::vector<uint8_t>& px, int w, int h, int channels);

    // ---- Test signal generators: audio frequency per sample at FS, and conversion to IQ --------------
    std::vector<float> makeSstv(const SstvMode& m, const std::vector<uint8_t>& rgb, bool vis = true);
    std::vector<float> makeWefax(const std::vector<uint8_t>& grey, int lines, double lpm = 120.0, double phasingS = 10.0);
    std::vector<cf> toBaseband(const std::vector<float>& freqHz);                      // 12 kS/s complex audio
    std::vector<cf> toIq(const std::vector<float>& freqHz, bool fm, double clockPpm = 0); // 48 kS/s IQ
}
