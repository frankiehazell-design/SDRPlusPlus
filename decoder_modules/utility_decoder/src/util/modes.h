#pragma once
#include "common.h"

namespace util {
    struct Preset {
        const char* label;
        double hz;
    };

    struct ModeInfo {
        const char* id;      // stable key: config, the identifier's "utility_decoder:<id>"
        const char* name;
        const char* group;
        double iqRate;       // complex samples a second the mode wants
        double bandwidth;    // VFO width shown on the waterfall
        std::vector<Preset> presets;
        const char* note;    // one line shown under the picker
        std::unique_ptr<Mode> (*make)();
    };

    const std::vector<ModeInfo>& modes();
    int modeIndex(const std::string& id);   // -1 when unknown
}
