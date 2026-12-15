#pragma once
#include <complex>
#include <functional>
#include <string>
#include <vector>

// Text modes heard on HF and VHF: Morse (CW), RTTY (Baudot FSK) and PSK31 (BPSK with Varicode).
// Everything runs on complex baseband at 8 kS/s from a VFO placed on the signal; a short FFT keeps the
// decoder centred on the tone, so the VFO only needs to be within about 1.5 kHz of it.
namespace text {
    typedef std::complex<float> cf;
    const double FS = 8000.0;

    enum Mode { MODE_CW, MODE_RTTY, MODE_PSK31, MODE_COUNT };
    const char* modeName(int m);

    // ---- Tables -------------------------------------------------------------------------------------
    // Morse: ".-" -> 'A' (0 when unknown)
    char morseChar(const std::string& code);
    std::string morseCode(char c);              // for tests and the encoder
    // ITA2 / US-TTY Baudot: 5-bit code, shift state (false letters, true figures) -> char (0: none)
    char baudotChar(int code, bool figures);
    int baudotCode(char c, bool& figures);      // -1 when the character has no code
    // PSK31 Varicode
    const char* varicode(int ascii);            // "1011" for 'a'
    int varicodeChar(const std::string& bits);  // -1 when unknown

    // ---- Frequency finder ---------------------------------------------------------------------------
    // Keeps the last ~1 s of samples and estimates the tone frequency (Hz offset from the VFO centre)
    class ToneFinder {
    public:
        void push(const cf* x, int n);
        // CW: strongest tone. PSK31: strongest line of the squared signal / 2 (removes the BPSK phase flips).
        // RTTY: centre of the two tones shiftHz apart with the most combined power.
        bool find(int mode, double shiftHz, double& freqHz, double& snrDb, double searchHz = 1500.0);
        void clear() { buf.clear(); }
        const std::vector<cf>& samples() const { return buf; }

    private:
        std::vector<cf> buf;
    };

    // ---- Decoders -----------------------------------------------------------------------------------
    typedef std::function<void(const std::string&)> TextSink;

    class CwDecoder {
    public:
        void reset();
        void restart();   // start decoding afresh but keep the learned speed and levels
        void process(const cf* x, int n, double toneHz);   // toneHz: tone offset to decode
        float wpm() const { return 1200.0f / dotMs; }
        bool keyDown() const { return down; }
        TextSink onText;

    private:
        void emit(const std::string& s) {
            if (onText) { onText(s); }
        }
        void flushChar();
        double phase = 0;
        cf acc1 = 0, acc2 = 0;
        int accN = 0;
        std::vector<cf> box1, box2;
        size_t bi1 = 0, bi2 = 0;
        cf sum1 = 0, sum2 = 0;
        float peak = 0, floor = 0;
        std::vector<float> env;
        size_t envIdx = 0, envFill = 0;
        int sinceLevels = 0;
        bool down = false;
        double runMs = 0;       // length of the current mark or space
        float dotMs = 60;       // 20 WPM to start
        std::string sym;
        bool wordSent = true;
        int decim = 0;
    };

    class RttyDecoder {
    public:
        void reset();
        void process(const cf* x, int n, double centreHz);
        double baud = 45.45, shiftHz = 170.0;
        bool reverse = false, unshiftOnSpace = true;
        TextSink onText;
        int frames = 0, framingErrors = 0;

    private:
        double phM = 0, phS = 0;
        std::vector<float> histM, histS;   // one bit of |tone|^2 terms
        std::vector<cf> bm, bs;
        size_t bi = 0;
        cf sm = 0, ss = 0;
        float prev = 0;
        int state = 0;          // 0 idle, 1 in a character
        double t = 0;           // samples since the start bit edge
        int bits = 0, nbits = 0;
        bool figs = false;
        float level = 0;
    };

    class PskDecoder {
    public:
        void reset();
        void process(const cf* x, int n, double carrierHz);
        TextSink onText;
        float quality() const { return q; }     // 0..1, how cleanly the phase is 0 or 180 degrees
        double freqError() const { return fineHz; }

    private:
        double phase = 0;
        std::vector<cf> box;
        size_t bi = 0;
        cf sum = 0;
        std::vector<float> energy;   // per timing phase (32 bins of 8 samples)
        long long n0 = 0;
        cf prevSym = 0;
        bool havePrev = false;
        std::string bits;
        float q = 0;
        double fineHz = 0;
        int zeros = 0;
        int countdown = 256;
    };

    // ---- Receiver: frequency tracking plus the chosen decoder -------------------------------------------
    class Receiver {
    public:
        Receiver();
        void setMode(int m);
        int mode() const { return md; }
        void process(const cf* x, int n);
        void reset();
        TextSink onText;
        bool afc = true;
        double toneHz = 0;       // tracked tone / centre offset
        double snrDb = 0;
        bool locked = false;
        CwDecoder cw;
        RttyDecoder rtty;
        PskDecoder psk;

    private:
        void decode(const cf* x, int n);
        int md = MODE_CW;
        ToneFinder finder;
        int sinceFind = 0;
        int misses = 0;
        size_t undecoded = 0;
    };

    // ---- Test signal generators (used by the tests and the --wav writer) -----------------------------
    std::vector<cf> makeCw(const std::string& msg, double wpm, double toneHz, double amp = 1.0);
    std::vector<cf> makeRtty(const std::string& msg, double baud, double shiftHz, double centreHz, double amp = 1.0, bool reverse = false);
    std::vector<cf> makePsk31(const std::string& msg, double carrierHz, double amp = 1.0);
}
