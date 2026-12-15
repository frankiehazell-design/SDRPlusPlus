#pragma once
// Names the TETRA cell a spotted TETRA signal belongs to, from the cells the TETRA decoder has decoded.
// A downlink matches a cell on its own frequency. An uplink matches a cell whose SYSINFO gives that uplink
// frequency, or else whose downlink is the usual duplex spacing above it (10 MHz in the 380-470 MHz bands,
// 45 MHz at 870-876 MHz). No GUI code, so it can be tested on its own.
#include "../../../../decoder_modules/tetra_decoder/src/tetra_decoder_interface.h"
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace sigid {

    // The cell for a signal at freqHz, or nullptr. uplink: the signal is a handset's uplink.
    inline const TetraCellSummary* findTetraCell(const std::vector<TetraCellSummary>& cells, double freqHz, bool uplink) {
        const double tol = 7000.0;   // under a third of a 25 kHz channel
        const TetraCellSummary* best = nullptr;
        double bestErr = tol;
        auto consider = [&](const TetraCellSummary& c, double err) {
            if (err < bestErr) {
                bestErr = err;
                best = &c;
            }
        };
        for (const auto& c : cells) {
            if (!uplink) {
                consider(c, std::abs(c.downlinkHz - freqHz));
                continue;
            }
            if (c.uplinkHz > 0.0) {
                consider(c, std::abs(c.uplinkHz - freqHz));
                continue;
            }
            double f = freqHz / 1e6;
            double dl = (f >= 380.0 && f < 385.0) || (f >= 410.0 && f < 420.0) || (f >= 450.0 && f < 460.0) ? freqHz + 10e6
                        : (f >= 870.0 && f < 876.0)                                                      ? freqHz + 45e6
                                                                                                        : 0.0;
            if (dl > 0.0) { consider(c, std::abs(c.downlinkHz - dl)); }
        }
        return best;
    }

    // One line about the cell, e.g. "Cell MCC 234 (United Kingdom) MNC 14, location area 1001, colour code 5,
    // downlink 390.5125 MHz (decoded 3 min ago)"
    inline std::string tetraCellText(const TetraCellSummary& c, bool uplink, int64_t nowUnix) {
        char b[96];
        snprintf(b, sizeof(b), "Cell MCC %d", c.mcc);
        std::string s = b;
        if (!c.country.empty()) { s += " (" + c.country + ")"; }
        s += " MNC " + std::to_string(c.mnc);
        if (c.locationArea >= 0) { s += ", location area " + std::to_string(c.locationArea); }
        s += ", colour code " + std::to_string(c.colourCode);
        if (uplink) {
            snprintf(b, sizeof(b), ", downlink %.4f MHz", c.downlinkHz / 1e6);
            s += b;
        }
        long long age = (long long)(nowUnix - c.lastSeenUnix);
        s += age < 5 ? " (decoding now)" : age < 120 ? " (decoded " + std::to_string(age) + " s ago)" : " (decoded " + std::to_string(age / 60) + " min ago)";
        if (c.encryptedShare >= 0.0) {
            snprintf(b, sizeof(b), "; %.0f%% of its traffic headers marked encrypted", c.encryptedShare * 100.0);
            s += b;
        }
        return s;
    }

    // What to say for a TETRA signal: its cell if decoded, else how to find out
    inline std::string tetraCellNote(const std::vector<TetraCellSummary>& cells, const std::string& label, double freqHz, int64_t nowUnix) {
        bool uplink = label.find("TETRA uplink") != std::string::npos;
        if (!uplink && label.find("TETRA") == std::string::npos) { return ""; }
        const TetraCellSummary* c = findTetraCell(cells, freqHz, uplink);
        if (c) { return tetraCellText(*c, uplink, nowUnix); }
        if (uplink) { return "Cell not known yet: decode its base station with the TETRA decoder to name it"; }
        return "Cell not known yet: open the TETRA decoder on it";
    }
}
