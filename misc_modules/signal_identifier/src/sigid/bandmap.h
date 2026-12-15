#pragma once
#include "sigid.h"
#include <string>
#include <vector>

// Band scanning: the receiver steps across a range one sample-rate-wide window at a time, and every signal the
// analyzer sees is merged into a persistent band map (what is out there, where, and how often).
namespace sigid {
    // Centre frequencies that cover [startHz, stopHz] with windows of usable * sampleRate (edges of the
    // passband are left out: the anti-alias filter rolls off there). Odd sweeps are shifted by half a step,
    // so a signal sitting on one sweep's window centre (the receiver's DC spike) is clear of it on the next.
    std::vector<double> scanCentres(double startHz, double stopHz, double sampleRate, double usable = 0.8, int sweep = 0);

    struct MapEntry {
        int id = 0;
        double freqHz = 0, bandwidthHz = 0;
        float snrDb = 0, bestSnrDb = 0;
        Classification cls;
        int hits = 0;            // analysis passes it was seen in
        int sweepsSeen = 0;      // sweeps it was seen in (how persistent it is)
        int lastSweep = -1;
        double firstSeen = 0, lastSeen = 0;   // seconds (caller's clock)
    };

    class BandMap {
    public:
        // centreHz/sampleRate: the window the analysis came from; only signals inside its usable part count
        void addPass(const std::vector<TrackedSignal>& sigs, double centreHz, double sampleRate, double now, int sweep,
                     double usable = 0.8);
        void add(const TrackedSignal& s, double now, int sweep);
        const std::vector<MapEntry>& entries() const { return list; }
        void clear() { list.clear(); }
        bool writeCsv(const std::string& path) const;

    private:
        std::vector<MapEntry> list;   // sorted by frequency
        int nextId = 1;
    };

    // Short family name for colouring and filtering ("voice", "digital", "decoder", "carrier", "unknown")
    std::string signalGroup(const Classification& c);
}
