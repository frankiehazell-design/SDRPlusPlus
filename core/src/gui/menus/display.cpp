#include <gui/menus/display.h>
#include <gui/receiver_actions.h>
#include <imgui.h>
#include <gui/gui.h>
#include <core.h>
#include <gui/colormaps.h>
#include <signal_path/signal_path.h>
#include <gui/style.h>
#include <utils/optionlist.h>
#include <algorithm>
#include <cstdio>

namespace displaymenu {
    bool showWaterfall;
    bool fullWaterfallUpdate = true;
    int colorMapId = 0;
    OptionList<std::string, const colormaps::Map*> palettes;
    int selectedWindow = 0;
    int fftRate = 20;
    int fftSizeId = 0;
    int uiScaleId = 0;
    bool fftHold = false;
    int fftHoldSpeed = 60;
    bool fftSmoothing = false;
    int fftSmoothingSpeed = 100;
    bool snrSmoothing = false;
    int snrSmoothingSpeed = 20;

    OptionList<int, int> fftSizes;
    OptionList<float, float> uiScales;

    const IQFrontEnd::FFTWindow fftWindowList[] = {
        IQFrontEnd::FFTWindow::RECTANGULAR,
        IQFrontEnd::FFTWindow::BLACKMAN,
        IQFrontEnd::FFTWindow::NUTTALL
    };

    void updateFFTSpeeds() {
        gui::waterfall.setFFTHoldSpeed((float)fftHoldSpeed / ((float)fftRate * 10.0f));
        gui::waterfall.setFFTSmoothingSpeed(std::min<float>((float)fftSmoothingSpeed / (float)(fftRate * 10.0f), 1.0f));
        gui::waterfall.setSNRSmoothingSpeed(std::min<float>((float)snrSmoothingSpeed / (float)(fftRate * 10.0f), 1.0f));
    }

    void init() {
        // Define FFT sizes
        fftSizes.define(524288, "524288", 524288);
        fftSizes.define(262144, "262144", 262144);
        fftSizes.define(131072, "131072", 131072);
        fftSizes.define(65536, "65536", 65536);
        fftSizes.define(32768, "32768", 32768);
        fftSizes.define(16384, "16384", 16384);
        fftSizes.define(8192, "8192", 8192);
        fftSizes.define(4096, "4096", 4096);
        fftSizes.define(2048, "2048", 2048);
        fftSizes.define(1024, "1024", 1024);

        showWaterfall = core::configManager.conf["showWaterfall"];
        showWaterfall ? gui::waterfall.showWaterfall() : gui::waterfall.hideWaterfall();
        // Keep the waterfall's built-in palette if no valid maps were installed.
        for (auto const& [name, map] : colormaps::maps) {
            if (map.map && map.entryCount > 0) { palettes.define(name, &map); }
        }
        if (!palettes.empty()) {
            std::string selected = core::configManager.conf["colorMap"];
            if (!palettes.keyExists(selected)) { selected = "Classic"; }
            colorMapId = palettes.keyExists(selected) ? palettes.keyId(selected) : 0;
            const auto* palette = palettes.value(colorMapId);
            gui::waterfall.updatePalletteFromArray(palette->map, palette->entryCount);
        }

        fullWaterfallUpdate = core::configManager.conf["fullWaterfallUpdate"];
        gui::waterfall.setFullWaterfallUpdate(fullWaterfallUpdate);

        fftSizeId = fftSizes.valueId(65536);
        int size = core::configManager.conf["fftSize"];
        if (fftSizes.keyExists(size)) {
            fftSizeId = fftSizes.keyId(size);
        }
        sigpath::iqFrontEnd.setFFTSize(fftSizes.value(fftSizeId));

        fftRate = std::max<int>(1, core::configManager.conf["fftRate"].get<int>());
        sigpath::iqFrontEnd.setFFTRate(fftRate);

        selectedWindow = std::clamp<int>((int)core::configManager.conf["fftWindow"], 0, (sizeof(fftWindowList) / sizeof(IQFrontEnd::FFTWindow)) - 1);
        sigpath::iqFrontEnd.setFFTWindow(fftWindowList[selectedWindow]);

        gui::menu.locked = core::configManager.conf["lockMenuOrder"];

        fftHold = core::configManager.conf["fftHold"];
        fftHoldSpeed = std::max<int>(0, core::configManager.conf["fftHoldSpeed"].get<int>());
        gui::waterfall.setFFTHold(fftHold);
        fftSmoothing = core::configManager.conf["fftSmoothing"];
        fftSmoothingSpeed = std::max<int>(1, core::configManager.conf["fftSmoothingSpeed"].get<int>());
        gui::waterfall.setFFTSmoothing(fftSmoothing);
        snrSmoothing = core::configManager.conf["snrSmoothing"];
        snrSmoothingSpeed = std::max<int>(1, core::configManager.conf["snrSmoothingSpeed"].get<int>());
        gui::waterfall.setSNRSmoothing(snrSmoothing);
        updateFFTSpeeds();

        // Define and load UI scales
        uiScales.define(1.0f, "100%", 1.0f);
        uiScales.define(1.25f, "125%", 1.25f);
        uiScales.define(1.50f, "150%", 1.50f);
        uiScales.define(1.75f, "175%", 1.75f);
        uiScales.define(2.0f, "200%", 2.0f);
        uiScales.define(3.0f, "300%", 3.0f);
        uiScales.define(4.0f, "400%", 4.0f);
        if (!uiScales.valueExists(style::uiScale)) {
            char custom[64];
            std::snprintf(custom, sizeof(custom), "Custom (%.1f%%)", style::uiScale * 100);
            uiScales.define(style::uiScale, custom, style::uiScale);
        }
        uiScaleId = uiScales.valueId(style::uiScale);
    }

    void setWaterfallShown(bool shown) {
        showWaterfall = shown;
        showWaterfall ? gui::waterfall.showWaterfall() : gui::waterfall.hideWaterfall();
        core::configManager.acquire();
        core::configManager.conf["showWaterfall"] = showWaterfall;
        core::configManager.release(true);
    }

    void checkKeybinds() {
        if (ImGui::IsKeyPressed(ImGuiKey_Home, false)) {
            setWaterfallShown(!showWaterfall);
        }
    }

    static void save(const char* key, const json& value) {
        core::configManager.acquire();
        core::configManager.conf[key] = value;
        core::configManager.release(true);
    }

    static void fieldLabel(const char* label) {
        const float labelWidth = ImGui::CalcTextSize("Interface scale").x + ImGui::GetStyle().ItemSpacing.x;
        if (ImGui::GetContentRegionAvail().x >= labelWidth + 4.5f * ImGui::GetFrameHeight()) {
            const float fieldX = ImGui::GetCursorPosX() + labelWidth;
            ImGui::LeftLabel(label);
            ImGui::SetCursorPosX(fieldX);
        }
        else {
            ImGui::TextUnformatted(label);
        }
        ImGui::FillWidth();
    }

    static void drawPalette() {
        if (palettes.empty()) {
            ImGui::TextDisabled("Using the built-in palette");
            return;
        }
        fieldLabel("Color map");
        if (ImGui::Combo("##palette", &colorMapId, palettes.txt)) {
            const auto* palette = palettes.value(colorMapId);
            gui::waterfall.updatePalletteFromArray(palette->map, palette->entryCount);
            save("colorMap", palettes.key(colorMapId));
        }
        const auto& map = *palettes.value(colorMapId);
        ImGui::TextDisabled("Weak");
        ImGui::SameLine();
        const float width = ImGui::GetContentRegionAvail().x - ImGui::CalcTextSize("Strong").x - ImGui::GetStyle().ItemSpacing.x;
        const float height = ImGui::GetTextLineHeight();
        ImGui::Dummy(ImVec2(std::max<float>(1.0f, width), height));
        if (ImGui::IsItemVisible() && width > 0) {
            // Match WaterFall::updatePalletteFromArray, including the solid final stop.
            const auto stop = [&](int i) {
                const float* rgb = map.map + 3 * i;
                return IM_COL32((int)rgb[0], (int)rgb[1], (int)rgb[2], 255);
            };
            auto draw = ImGui::GetWindowDrawList();
            const auto pos = ImGui::GetItemRectMin();
            const float step = width / map.entryCount;
            for (int i = 0; i < map.entryCount; i++) {
                const auto left = stop(i);
                const auto right = stop(std::min<int>(i + 1, map.entryCount - 1));
                draw->AddRectFilledMultiColor(ImVec2(pos.x + i * step, pos.y + height * 0.2f),
                                              ImVec2(pos.x + (i + 1) * step, pos.y + height * 0.8f),
                                              left, right, right, left);
            }
        }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s by %s", map.name.c_str(), map.author.c_str()); }
        ImGui::SameLine();
        ImGui::TextDisabled("Strong");
    }

    static void drawResponse(const char* key, int& speed) {
        fieldLabel("Response");
        ImGui::PushID(key);
        if (ImGui::InputInt("##speed", &speed)) {
            speed = std::max<int>(1, speed);
            updateFFTSpeeds();
            save(key, speed);
        }
        ImGui::PopID();
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Lower values give a steadier reading. Higher values respond faster."); }
    }

    static void drawFFTSettings() {
        if (!ImGui::TreeNodeEx("Advanced FFT settings", ImGuiTreeNodeFlags_SpanAvailWidth |
                               ImGuiTreeNodeFlags_FramePadding | ImGuiTreeNodeFlags_NoTreePushOnOpen)) { return; }

        fieldLabel("Rate (fps)");
        if (ImGui::InputInt("##fftRate", &fftRate, 1, 10)) {
            fftRate = std::max<int>(1, fftRate);
            sigpath::iqFrontEnd.setFFTRate(fftRate);
            updateFFTSpeeds();
            save("fftRate", fftRate);
        }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Spectrum updates per second. Higher rates use more CPU."); }

        fieldLabel("FFT size");
        if (ImGui::Combo("##fftSize", &fftSizeId, fftSizes.txt)) {
            sigpath::iqFrontEnd.setFFTSize(fftSizes.value(fftSizeId));
            save("fftSize", fftSizes.key(fftSizeId));
        }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Larger transforms provide finer frequency spacing and use more memory."); }

        fieldLabel("FFT window");
        if (ImGui::Combo("##fftWindow", &selectedWindow, "Rectangular\0Blackman\0Nuttall\0")) {
            sigpath::iqFrontEnd.setFFTWindow(fftWindowList[selectedWindow]);
            save("fftWindow", selectedWindow);
        }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Blackman and Nuttall reduce leakage around strong signals."); }

        if (ImGui::Checkbox("Smooth spectrum", &fftSmoothing)) {
            gui::waterfall.setFFTSmoothing(fftSmoothing);
            save("fftSmoothing", fftSmoothing);
        }
        if (fftSmoothing) { drawResponse("fftSmoothingSpeed", fftSmoothingSpeed); }

        if (ImGui::Checkbox("Smooth SNR meter", &snrSmoothing)) {
            gui::waterfall.setSNRSmoothing(snrSmoothing);
            save("snrSmoothing", snrSmoothing);
        }
        if (snrSmoothing) { drawResponse("snrSmoothingSpeed", snrSmoothingSpeed); }

        if (ImGui::Checkbox("Redraw waterfall history", &fullWaterfallUpdate)) {
            gui::waterfall.setFullWaterfallUpdate(fullWaterfallUpdate);
            save("fullWaterfallUpdate", fullWaterfallUpdate);
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("Recalculate earlier rows when you zoom, pan or change the level range.\nThis can be slower on large displays.");
        }
    }

    void draw(void* ctx) {
        if (ImGui::Button("Frequency ranges")) { receiver::showRanges(); }
        if (ImGui::Checkbox("Show waterfall", &showWaterfall)) { setWaterfallShown(showWaterfall); }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Press Home to switch between spectrum only and spectrum with waterfall."); }
        drawPalette();

        if (ImGui::Checkbox("Mark signal peaks", &gui::waterfall.showSignalMarkers)) {
            save("showSignalMarkers", gui::waterfall.showSignalMarkers);
        }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Right-click a red box in the spectrum to tune to the estimated signal center."); }

        if (ImGui::Checkbox("Hold spectrum peaks", &fftHold)) {
            gui::waterfall.setFFTHold(fftHold);
            save("fftHold", fftHold);
        }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Keep a trace of the strongest recent signals."); }
        if (fftHold) {
            fieldLabel("Decay speed");
            if (ImGui::InputInt("##holdSpeed", &fftHoldSpeed)) {
                fftHoldSpeed = std::max<int>(0, fftHoldSpeed);
                updateFFTSpeeds();
                save("fftHoldSpeed", fftHoldSpeed);
            }
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("The trace falls by %.1f dB per second. Set 0 to hold peaks indefinitely.", fftHoldSpeed / 10.0f);
            }
        }
        ImGui::Separator();

        fieldLabel("Interface scale");
        if (ImGui::Combo("##uiScale", &uiScaleId, uiScales.txt)) { save("uiScale", uiScales.value(uiScaleId)); }
        if (uiScales.value(uiScaleId) != style::uiScale) {
            ImGui::TextWrapped("Restart SDR++ to apply the new scale.");
        }

        if (ImGui::Checkbox("Lock panel order", &gui::menu.locked)) { save("lockMenuOrder", gui::menu.locked); }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Prevent dragging panel headers to rearrange them."); }
        drawFFTSettings();
    }
}
