#pragma once
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>
#include "dsp_util.h"

// Signal identifier core: finds signals in a block of wideband IQ, measures each one
// and labels the likely signal type. Plain C++ so it can be tested without SDR++.
namespace sigid {
    // ---- Detection ----------------------------------------------------------

    struct Detection {
        double offsetHz = 0.0;     // centre, relative to the capture centre
        double bandwidthHz = 0.0;  // occupied bandwidth (above floor + 3 dB)
        float snrDb = 0.0f;        // mean in-band power over the noise floor
        float peakDb = 0.0f;       // strongest bin over the noise floor
    };

    struct DetectorConfig {
        float thresholdDb = 10.0f;     // a bin must be this far above the floor to start a detection
        double minBandwidthHz = 300.0; // smaller detections are dropped
        double mergeGapHz = 1500.0;    // detections closer than this are merged
        double resolutionHz = 500.0;   // target FFT bin width
        // Leave out FFT segments hit by broadband impulses (electrical interference): they lift a quarter of the
        // band at once for a few ms and would otherwise show up as dozens of short-lived narrow "signals".
        // The analyzer turns this off when 1090 MHz is in view (ADS-B replies are broadband pulses too).
        bool rejectImpulses = true;
    };

    // Welch PSD + rolling noise floor + threshold
    std::vector<Detection> detectSignals(const cf* x, size_t len, double sampleRate, const DetectorConfig& cfg);

    // ---- Features -----------------------------------------------------------

    struct Features {
        double bandwidthHz = 0.0;
        float snrDb = 0.0f;
        float envelopeCv = 0.0f;      // std/mean of |x|: ~0 for FM/FSK, large for AM and linear PSK
        float envelopeCvNoise = 0.0f; // the part of envelopeCv expected from noise alone
        float carrierRatio = 0.0f;    // share of channel power in a narrow line at the centre (AM carrier)
        double symbolRate = 0.0;      // 0 when no clear symbol-rate line was found
        float symbolLineDb = 0.0f;    // how far the symbol-rate line stands above its surroundings
        bool symbolLineFromEnvelope = false; // line came from |x|^2 (linear mod) rather than the FM discriminator
        int fskLevels = 0;            // 2 or 4 when the FSK level analysis was conclusive
        float pi4Metric = 0.0f;       // signed 4th-power phase metric: < 0 means pi/4-DQPSK-like, > 0 QPSK-like
        bool acarsTones = false;      // AM audio with MSK lines at 2400 and 4800 Hz
        bool stereoPilot = false;     // 19 kHz pilot in the FM discriminator
        float fmDeviationHz = 0.0f;   // RMS instantaneous frequency
        float voiceBandShare = 0.0f; // FM audio power at 300-3000 Hz relative to 100-8000 Hz
        float dominantToneShare = 0.0f;
        // Extra statistics used by the learned classifier
        float envKurtosis = 0.0f;     // E[p^2]/E[p]^2 of the instantaneous power: 1 constant, 2 Gaussian, higher for bursts/OOK
        float freqKurtosis = 0.0f;    // E[f^4]/E[f^2]^2 of the instantaneous frequency: ~1 for 2FSK, ~3 for speech/noise
        float spectralFlatness = 0.0f;// geometric / arithmetic mean of the in-band spectrum (1 = flat)
        float burstSeconds = 0.0f;    // length of a burst that started and ended inside the window (0: none)
        bool onThroughout = false;    // on for the whole window (no gap at all)
        int burstCount = 0;           // bursts that started and ended inside the window
        float burstOnSec = 0.0f;      // their median length
        float burstPeriodSec = 0.0f;  // median time from one burst's start to the next (0: fewer than 2 bursts)
        // Chirp spread spectrum (LoRa): the instantaneous frequency sweeps linearly across the band and wraps
        float chirpLinearity = 0.0f;  // share of short steps that rise (or fall) at the common sweep rate
        double chirpRateHzPerS = 0.0; // sweep rate; negative for down-chirps
        double chirpSpanHz = 0.0;     // range of frequencies the sweep covers
        // Digital voice frame sync found in the FM discriminator (DMR, P25, YSF, NXDN, dPMR), or empty
        std::string syncProtocol;
        int syncHits = 0;
        // Signalling in the audio of an FM channel: "afsk1200" (1200/1800 Hz data: MDC1200, FleetSync, packet),
        // "dtmf" (a keypad tone pair), "tone" (one pure tone of a selcall table; audioToneHz says which), or empty
        std::string audioContent;
        float audioToneHz = 0.0f;
        // Learned classifier output (filled by classify)
        int learnedFamily = -1;
        float learnedProb = 0.0f;
    };

    Features extractFeatures(const std::vector<cf>& ch, double fs, const Detection& det);
    bool broadcastPilot(const cf* x, size_t len, double fs, double offsetHz);

    // ---- Classification -----------------------------------------------------

    struct Classification {
        std::string label;     // e.g. "TETRA"
        std::string details;   // e.g. "pi/4-DQPSK, 18.0 kBd, 25 kHz"
        std::string decoder;   // SDR++ module that can decode it ("acars_decoder", "pager_decoder", "radio:NFM" ...), or empty
        float confidence = 0.0f;
        // Set when confidence is under 0.6: what else it might be and why the answer is uncertain, e.g.
        // "might be QPSK digital (40%) or pi/4-DQPSK digital (35%); no symbol rate found, weak (8 dB)"
        std::string unsure;
    };

    Classification classify(Features& f, double absFreqHz);

    // ---- Analyzer with tracking ---------------------------------------------

    struct TrackedSignal {
        int id = 0;
        double freqHz = 0.0;      // absolute centre frequency
        double bandwidthHz = 0.0;
        float snrDb = 0.0f;
        Classification cls;
        Features feat;
        uint64_t firstSeen = 0;   // analysis pass counters
        uint64_t lastSeen = 0;
        int timesSeen = 0;
        bool activeNow = false;
    };

    struct AnalyzerConfig {
        DetectorConfig detector;
        int maxAnalyzedPerPass = 16;   // the strongest N detections get full feature analysis
        double maxChannelBandwidthHz = 400000.0; // wider ones are labelled from bandwidth/frequency only
        int forgetAfterPasses = 120;   // drop signals not seen for this many passes
    };

    class Analyzer {
    public:
        explicit Analyzer(AnalyzerConfig cfg = AnalyzerConfig()) : cfg(cfg) {}

        // Analyse one block of wideband IQ captured around centerFreqHz. Thread-safe.
        void analyze(const cf* x, size_t len, double sampleRate, double centerFreqHz);

        std::vector<TrackedSignal> signals();
        void clear();
        void setConfig(const AnalyzerConfig& c);
        AnalyzerConfig getConfig();
        uint64_t passCount();

    private:
        struct Track {
            TrackedSignal sig;
            std::vector<std::pair<Classification, float>> votes; // label -> accumulated score
            int shortBursts = 0;   // passes that saw a whole burst shorter than 0.4 s
            int onThroughout = 0;  // passes in which the signal never stopped (longer than any telemetry burst)
        };

        void update(Track& t, double freq, const Detection& d, const Features* f, const Classification& c);

        std::mutex mtx;
        AnalyzerConfig cfg;
        std::vector<Track> tracks;
        uint64_t pass = 0;
        int nextId = 1;
    };
}
