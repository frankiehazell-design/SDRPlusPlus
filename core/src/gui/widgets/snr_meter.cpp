#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <gui/widgets/snr_meter.h>
#include <gui/style.h>
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ImGui {
    void SNRMeter(float val, const ImVec2& size_arg) {
        const float s = style::uiScale;
        ImVec2 pos = GetCursorScreenPos();
        float width = size_arg.x > 0 ? size_arg.x : CalcItemWidth();
        float height = size_arg.y > 0 ? size_arg.y : 34*s;
        Dummy(ImVec2(width, height));
        auto draw = GetWindowDrawList();
        const bool available = std::isfinite(val);
        char value[32] = "-- dB";
        if (available) { snprintf(value, sizeof(value), "%.1f dB", val); }
        draw->AddText(pos, GetColorU32(ImGuiCol_TextDisabled), "SNR");
        draw->AddText(ImVec2(pos.x + width - CalcTextSize(value).x, pos.y), GetColorU32(ImGuiCol_Text), value);

        const int bars = std::max(1, (int)(width / (7*s)));
        const float step = width / bars;
        float ratio = available ? std::clamp(val / 90, 0.0f, 1.0f) : 0;
        for (int i = 0; i < bars; ++i) {
            ImU32 col = i < ratio * bars ? GetColorU32(ImGuiCol_PlotHistogram) : GetColorU32(ImGuiCol_TextDisabled, 0.28f);
            draw->AddRectFilled(ImVec2(pos.x + i * step, pos.y + height - 8*s),
                                ImVec2(pos.x + (i+1) * step - 2*s, pos.y + height), col, s);
        }
        if (IsItemHovered()) { SetTooltip("Signal-to-noise ratio of the selected channel (0 to 90 dB)"); }
    }
}
