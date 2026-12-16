#pragma once
#include "sigid.h"
#include <vector>

namespace sigid {
    inline const char* overlayName(const Classification& c) {
        return c.label == "ISM device (433/868 MHz)" ? "ISM activity" : c.label.c_str();
    }

    // Screen-space suppression only. Keep the original detections available to the decoder.
    struct LabelLayout {
        struct Box { float x, y, w, h; bool ism; };
        std::vector<Box> placed;

        bool place(float x, float y, float w, float h, const Classification& c) {
            if (c.label.empty() || c.label == "Signal") { return false; }
            const bool ism = c.decoder == "ism_decoder";
            for (const auto& b : placed) {
                const float pad = ism && b.ism ? h * 3 : 4;
                const float gap = ism && b.ism ? h * 2 : 1;
                if (x < b.x+b.w+pad && x+w+pad > b.x && y < b.y+b.h+gap && y+h+gap > b.y) { return false; }
            }
            placed.push_back({x,y,w,h,ism});
            return true;
        }
    };
}
