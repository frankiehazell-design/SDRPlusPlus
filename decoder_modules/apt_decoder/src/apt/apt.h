#pragma once
#include <complex>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace apt {
    const int LINE_PX = 2080;            // pixels per line (two lines per second)
    const double PIXEL_RATE = 4160.0;
    const double SUBCARRIER = 2400.0;
    const int CH_A_START = 86, CH_B_START = 1126, CH_WIDTH = 909;
    const double IQ_RATE = 48000.0;

    // Sync A / sync B pixel patterns (39 pixels each, 1 = high)
    const std::vector<int>& syncA();
    const std::vector<int>& syncB();

    // FM-demodulated audio (any rate) -> 4160 pixel/s envelope of the 2400 Hz subcarrier
    class Envelope {
    public:
        explicit Envelope(double audioRate);
        void push(float audio, std::vector<float>& pixels);

    private:
        double rate, ph = 0, phStep, rs = 0, rsStep;
        std::vector<float> taps;
        std::vector<std::complex<float>> hist;
        int pos = 0;
        float prev = 0;
    };

    // Finds sync A, cuts the pixel stream into lines and stretches each to 2080 pixels (Doppler, clock error)
    class LineSync {
    public:
        void push(const std::vector<float>& px);
        void reset();
        std::function<void(const std::vector<float>& line, float quality)> onLine;
        bool locked() const { return lock; }

    private:
        float corrAt(size_t at) const;
        std::vector<float> buf;
        bool lock = false, confirmed = false;
        int misses = 0;
    };

    // Complete receiver for 48 kHz complex baseband (FM)
    class Receiver {
    public:
        Receiver();
        void process(const std::complex<float>* in, int count);
        void reset();
        LineSync sync;
        uint64_t lines = 0;

    private:
        Envelope env;
        std::complex<float> last { 1, 0 };
        std::vector<float> px;
    };

    // Decode a WAV file of FM-demodulated APT audio (16-bit PCM, mono or stereo, any rate)
    bool decodeAudioWav(const std::string& path, std::function<void(const std::vector<float>&, float)> onLine, std::string& error);

    // Telemetry frame: 16 wedges of 8 lines beside each channel, repeating every 128 lines. Wedges 1-8 are a grey
    // staircase (1/8 .. 8/8 of full scale), wedge 9 is zero, 10-15 carry thermistor readings and wedge 16 repeats the
    // wedge (1-6) that names the sensor channel in use.
    const int TELEMETRY_START_A = CH_A_START + CH_WIDTH, TELEMETRY_START_B = CH_B_START + CH_WIDTH, TELEMETRY_WIDTH = 45;
    struct Telemetry {
        bool valid = false;
        int phase = 0;        // line of the first wedge-1 line, modulo 128
        int frames = 0;       // complete telemetry frames averaged
        float score = 0;      // correlation of wedges 1-9 with the expected staircase
        float wedge[2][16] = {};
        int channelId[2] = {};   // AVHRR channel: 1, 2, 3 (3A), 4, 5, 6 (3B); 0 = unknown
    };
    Telemetry analyseTelemetry(const std::vector<std::vector<float>>& lines);
    // Raw pixel value of channel ch (0 = A, 1 = B) to 0..1 of full scale, using wedges 1-9 (piecewise linear)
    float calibrated(const Telemetry& t, int ch, float raw);
    const char* channelName(int id);
    // False colour from the visible (0..1) and infrared (0..1, bright = cold) channels
    void falseColour(float vis, float ir, uint8_t rgb[3]);

    // 8-bit greyscale PNG (uncompressed deflate)
    bool writePngGrey(const std::string& path, const std::vector<uint8_t>& px, int w, int h);
    // 24-bit colour PNG (rgb: 3 bytes per pixel)
    bool writePngRgb(const std::string& path, const std::vector<uint8_t>& rgb, int w, int h);
}
