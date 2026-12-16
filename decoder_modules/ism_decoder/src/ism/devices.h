#pragma once
#include "pulse.h"
#include <string>
#include <vector>

namespace ism {
    struct RemoteBurst {
        int symbols = 0, repeats = 0, periodUs = 0;
        bool fsk = false;        // symbols are FSK bits and periodUs the bit time
        int deviationHz = 0;
        bool newPress = true;    // false for further repeats already counted
    };
    // Timing evidence only. A matching waveform does not identify the appliance.
    RemoteBurst remoteBurst(const Packet& packet);

    struct Reading {
        std::string model;   // e.g. "Nexus-TH"
        std::string id;      // device identity shown to the user
        int channel = -1;
        bool hasTemp = false, hasHumidity = false, batteryOk = true, hasBattery = false;
        double tempC = 0;
        int humidity = 0;
        std::string extra;   // button, code...
    };

    // Rows that appear at least `n` times in the packet (sensors repeat their message for reliability)
    std::vector<Bits> repeatedRows(const Analysis& a, int bitCount, int n);

    // Tries the known device formats; empty if none matched
    std::vector<Reading> decodeDevices(const Analysis& a);
}
