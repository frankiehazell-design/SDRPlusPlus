#include <gui/style.h>
#include <imgui.h>
#include <imgui_internal.h>
#include <config.h>
#include <utils/flog.h>
#include <filesystem>
#include <algorithm>

namespace style {
    ImFont* baseFont;
    ImFont* titleFont;
    ImFont* bigFont;
    ImFont* hugeFont;
    ImVector<ImWchar> baseRanges;
    ImVector<ImWchar> bigRanges;
    ImVector<ImWchar> hugeRanges;

#ifndef __ANDROID__
    float uiScale = 1.0f;
#else
    float uiScale = 3.0f;
#endif

    bool loadFonts(std::string resDir) {
        ImFontAtlas* fonts = ImGui::GetIO().Fonts;
        if (!std::filesystem::is_directory(resDir)) {
            flog::error("Invalid resource directory: {0}", resDir);
            return false;
        }

        // Each backend loads fonts once per new ImGui context, including Android resume.
        auto& ui = ImGui::GetStyle();
        ui.WindowRounding = 6;
        ui.FrameRounding = 4;
        ui.GrabRounding = 4;
        ui.PopupRounding = 6;
        ui.ScrollbarRounding = 6;
        ui.ScrollbarSize = 11;
        ui.FramePadding = ImVec2(8, 5);
        ui.ItemSpacing = ImVec2(8, 6);
        ui.ItemInnerSpacing = ImVec2(6, 4);
        ui.WindowPadding = ImVec2(10, 10);
        ui.ScaleAllSizes(uiScale);

        // Create base font range
        ImFontGlyphRangesBuilder baseBuilder;
        baseBuilder.AddRanges(fonts->GetGlyphRangesDefault());
        baseBuilder.AddRanges(fonts->GetGlyphRangesCyrillic());
        baseBuilder.BuildRanges(&baseRanges);

        // Create big font range
        ImFontGlyphRangesBuilder bigBuilder;
        const ImWchar bigRange[] = { '.', '9', 0 };
        bigBuilder.AddRanges(bigRange);
        bigBuilder.BuildRanges(&bigRanges);

        // Create huge font range
        ImFontGlyphRangesBuilder hugeBuilder;
        const ImWchar hugeRange[] = { 'S', 'S', 'D', 'D', 'R', 'R', '+', '+', ' ', ' ', 0 };
        hugeBuilder.AddRanges(hugeRange);
        hugeBuilder.BuildRanges(&hugeRanges);
        
        // Add bigger fonts for frequency select and title
        baseFont = fonts->AddFontFromFileTTF(((std::string)(resDir + "/fonts/Roboto-Medium.ttf")).c_str(), 16.0f * uiScale, NULL, baseRanges.Data);
        titleFont = fonts->AddFontFromFileTTF((resDir + "/fonts/Roboto-Medium.ttf").c_str(), 21.0f * uiScale);
        bigFont = fonts->AddFontFromFileTTF(((std::string)(resDir + "/fonts/Roboto-Medium.ttf")).c_str(), 41.0f * uiScale, NULL, bigRanges.Data);
        hugeFont = fonts->AddFontFromFileTTF(((std::string)(resDir + "/fonts/Roboto-Medium.ttf")).c_str(), 128.0f * uiScale, NULL, hugeRanges.Data);

        return true;
    }

    void beginDisabled() {
        ImGui::PushItemFlag(ImGuiItemFlags_Disabled, true);
        auto& style = ImGui::GetStyle();
        ImVec4* colors = style.Colors;
        ImVec4 btnCol = colors[ImGuiCol_Button];
        ImVec4 frameCol = colors[ImGuiCol_FrameBg];
        ImVec4 textCol = colors[ImGuiCol_Text];
        btnCol.w = 0.15f;
        frameCol.w = 0.30f;
        textCol.w = 0.65f;
        ImGui::PushStyleColor(ImGuiCol_Button, btnCol);
        ImGui::PushStyleColor(ImGuiCol_FrameBg, frameCol);
        ImGui::PushStyleColor(ImGuiCol_Text, textCol);
    }

    void endDisabled() {
        ImGui::PopItemFlag();
        ImGui::PopStyleColor(3);
    }
}

namespace ImGui {
    // Keep native keyboard/mouse behavior and a full-height hit area around the track.
    bool TrackSlider(const char* id, float* value, float min, float max, float width) {
        float s = style::uiScale;
        ImGui::SetNextItemWidth(width);
        ImGui::PushStyleVar(ImGuiStyleVar_Alpha, 0.0f);
        bool changed = ImGui::SliderFloat(id, value, min, max, "", ImGuiSliderFlags_NoInput | ImGuiSliderFlags_AlwaysClamp);
        ImGui::PopStyleVar();
        if (!ImGui::IsItemVisible()) { return changed; }
        const bool active = ImGui::IsItemActive() || ImGui::IsItemHovered();
        auto start = ImGui::GetItemRectMin();
        auto end = ImGui::GetItemRectMax();
        float y = floorf((start.y + end.y) * 0.5f);
        float inset = ImGui::GetStyle().GrabMinSize * 0.5f + 2.0f;
        float x = start.x + inset + std::clamp((*value - min) / (max - min), 0.0f, 1.0f) * (width - inset * 2);
        auto draw = ImGui::GetWindowDrawList();
        ImU32 accent = ImGui::GetColorU32(active ? ImGuiCol_SliderGrabActive : ImGuiCol_SliderGrab);
        draw->AddRectFilled(ImVec2(start.x, y - 2*s), ImVec2(end.x, y + 2*s), ImGui::GetColorU32(ImGuiCol_TextDisabled, 0.34f), 2*s);
        draw->AddRectFilled(ImVec2(start.x, y - 2*s), ImVec2(x, y + 2*s), accent, 2*s);
        if (active) { draw->AddCircleFilled(ImVec2(x, y), 10*s, ImGui::GetColorU32(ImGuiCol_CheckMark, 0.22f)); }
        draw->AddCircleFilled(ImVec2(x, y), (active ? 6 : 5)*s, accent);
        return changed;
    }

    void LeftLabel(const char* text) {
        float vpos = ImGui::GetCursorPosY();
        ImGui::SetCursorPosY(vpos + GImGui->Style.FramePadding.y);
        ImGui::TextUnformatted(text);
        ImGui::SameLine();
        ImGui::SetCursorPosY(vpos);
    }

    void FillWidth() {
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
    }
}
