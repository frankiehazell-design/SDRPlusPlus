#pragma once

#include <functional>
#include <string>
#include <vector>
#include <cstdint>

namespace receiver {
    // UI-thread requests are consumed outside the spectrum's callback iteration
    // and before any pointers to the current channels are taken for this frame.
    void defer(std::function<void()> action);
    void update();
    void requestEmitter(double hz, double width, float level);
    void drawDetails(void*);
    void drawRanges();
    void showRanges();
    void setScanRange(const std::string& name, double low, double high);
    bool scanActive();
    void toggleScan();
    std::string scanRangeText();
    void leaveEmitter();
    bool temporaryDecoder(const std::string& name);

    enum IdentifierCommand { BeginQuery, PollQuery, EndQuery, Decode, StopScan, ReadScan };
    struct Signal {
        double hz = 0, width = 0;
        float level = 0, confidence = 0, snr = 0;
        std::string label, details, unsure, decoder, decoderPanel;
        bool fmPilot = false;
    };
    struct ScanFrame {
        uint64_t pass = 0;
        std::vector<Signal> signals;
    };
}
