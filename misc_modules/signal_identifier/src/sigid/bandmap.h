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
        // Entries inside the window's usable part that were seen before visitStart (an earlier visit) but not
        // since: intermittent signals the scanner can wait for
        int missingSince(double centreHz, double sampleRate, double visitStart, double usable = 0.8) const;
        void clear() { list.clear(); }
        bool writeCsv(const std::string& path) const;

    private:
        std::vector<MapEntry> list;   // sorted by frequency
        int nextId = 1;
    };

    // How many signals came or went between two passes over the same window (frequencies of the active
    // signals in each pass; a signal counts as the same one within max(3 kHz, half its bandwidth))
    int activityChange(const std::vector<TrackedSignal>& before, const std::vector<TrackedSignal>& after);

    // Dwell rule for scanning: always take basePasses at a window; then keep going, up to maxPasses, while
    // the window is lively (signals came or went in the last pass) or a signal seen there on an earlier
    // sweep has not shown up yet on this visit. Pagers, trunked control bursts and DMR beacons transmit
    // every few seconds; a fixed short dwell misses them.
    bool stayLonger(int passesHere, int basePasses, int maxPasses, int changedLastPass, int missing);

    // Short family name for colouring and filtering ("voice", "digital", "decoder", "carrier", "unknown")
    std::string signalGroup(const Classification& c);
}
