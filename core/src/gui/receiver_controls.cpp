#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <gui/main_window.h>
#include <gui/receiver_actions.h>
#include <gui/gui.h>
#include <gui/icons.h>
#include <gui/dialogs/credits.h>
#include <gui/style.h>
#include <gui/menus/display.h>
#include <gui/menus/source.h>
#include <gui/widgets/snr_meter.h>
#include <signal_path/signal_path.h>
#include <utils/hrfreq.h>
#include <core.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>

namespace {
    void hint(const char* text) {
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) { ImGui::SetTooltip("%s", text); }
    }

    void setPosition(float x, float y) {
        ImGui::SetCursorPos(ImVec2(std::round(x), std::round(y)));
    }

    void divider(float x, float mid, float height) {
        ImGui::GetWindowDrawList()->AddLine(ImVec2(x, mid - height / 2), ImVec2(x, mid + height / 2),
                                             ImGui::GetColorU32(ImGuiCol_Separator), style::uiScale);
    }

    // The toolbar and plot controls are laid out in the main window's coordinate system.
    void bar(float left, float top, float width, float height) {
        auto draw = ImGui::GetWindowDrawList();
        draw->AddRectFilled(ImVec2(left, top), ImVec2(left + width, top + height), ImGui::GetColorU32(ImGuiCol_MenuBarBg));
        draw->AddLine(ImVec2(left, top + height), ImVec2(left + width, top + height), ImGui::GetColorU32(ImGuiCol_Separator));
    }

    bool toolbarButton(const char* id, float width, float height, bool active = false) {
        const float s = style::uiScale;
        bool result = ImGui::InvisibleButton(id, ImVec2(width, height));
        const bool hover = ImGui::IsItemHovered();
        if (hover || active || ImGui::IsItemActive()) {
            ImU32 color = hover ? ImGui::GetColorU32(ImGuiCol_ButtonHovered) : ImGui::GetColorU32(ImGuiCol_CheckMark, 0.15f);
            ImGui::GetWindowDrawList()->AddRectFilled(ImGui::GetItemRectMin(), ImGui::GetItemRectMax(), color, 5*s);
        }
        if (hover) { ImGui::SetMouseCursor(ImGuiMouseCursor_Hand); }
        return result;
    }

    bool transportButton(bool playing, bool compact) {
        const float s = style::uiScale;
        const float width = (compact ? 38 : 92) * s;
        const ImVec2 pos = ImGui::GetCursorScreenPos();
        const bool pressed = ImGui::InvisibleButton("##transport", ImVec2(width, 38*s));
        auto draw = ImGui::GetWindowDrawList();
        const bool active = ImGui::IsItemActive();
        const bool hovered = ImGui::IsItemHovered();
        if (hovered) { ImGui::SetMouseCursor(ImGuiMouseCursor_Hand); }
        ImVec4 fill = playing ? ImVec4(1.0f, 0.46f, 0.43f, 1) : ImGui::GetStyleColorVec4(ImGuiCol_CheckMark);
        fill.w = active ? 0.65f : hovered ? 0.85f : 1.0f;
        ImU32 ink = ImGui::GetColorU32(fill.x*0.3f + fill.y*0.6f + fill.z*0.1f > 0.57f
                                            ? ImVec4(0.03f, 0.08f, 0.13f, 1) : ImVec4(1, 1, 1, 1));
        draw->AddRectFilled(pos, ImGui::GetItemRectMax(), ImGui::GetColorU32(fill), 6*s);
        const float x = pos.x + (compact ? 19 : 23)*s, y = pos.y + 19*s;
        if (playing) {
            draw->AddRectFilled(ImVec2(x-6*s, y-6*s), ImVec2(x+6*s, y+6*s), ink, 2*s);
        }
        else {
            draw->AddTriangleFilled(ImVec2(x-5*s, y-7*s), ImVec2(x+7*s, y), ImVec2(x-5*s, y+7*s), ink);
        }
        if (!compact) {
            draw->AddText(ImVec2(pos.x + 39*s, y - ImGui::GetTextLineHeight()/2), ink, playing ? "Stop" : "Start");
        }
        return pressed;
    }

    std::string shortFrequency(double hz) {
        char buf[32];
        if (hz >= 1e6) { snprintf(buf, sizeof(buf), "%.4g MHz", hz / 1e6); }
        else if (hz >= 1e3) { snprintf(buf, sizeof(buf), "%.4g kHz", hz / 1e3); }
        else { snprintf(buf, sizeof(buf), "%.4g Hz", hz); }
        return buf;
    }
}

void MainWindow::setMenuVisible(bool visible) {
    if (showMenu == visible) { return; }
    showMenu = visible;
    grabbingMenu = false;
    core::configManager.acquire();
    core::configManager.conf["showMenu"] = showMenu;
    core::configManager.release(true);
}

void MainWindow::openPanel(const std::string& name) {
    setMenuVisible(true);
    gui::menu.focusPanel(name);
}

void MainWindow::drawTuningControls(float width, float mid, float left) {
    const float s = style::uiScale;
    const bool modeLabel = width >= 492*s;
    const float modeWidth = (modeLabel ? 110 : 34)*s;
    const float unitWidth = width > 344*s ? 32*s : 0;
    const float digits = std::clamp(width - 86*s - modeWidth - unitWidth, 60*s, 276*s);
    setPosition(left, mid - 21*s);
    gui::freqSelect.draw(digits);
    if (ImGui::IsItemHovered() && GImGui->HoveredIdTimer > 0.7f) {
        ImGui::SetTooltip("Scroll or click the top or bottom of a digit to tune.\nRight-click to clear from that digit.  Ctrl+L to enter a frequency.");
    }
    float x = left + digits + 5*s;
    if (unitWidth) {
        setPosition(x, mid - 4*s);
        ImGui::TextDisabled("Hz");
        x += unitWidth;
    }
    setPosition(x, mid - 16*s);
    if (ImGui::Button("Tune", ImVec2(58*s, 32*s))) { openTuning = true; }
    hint("Enter a frequency  (Ctrl+L)");

    x += 66*s;
    setPosition(x, mid - 16*s);
    const bool centered = tuningMode == tuner::TUNER_MODE_CENTER;
    if (toolbarButton("##tuningMode", modeWidth, 32*s, centered)) {
        tuningMode = centered ? tuner::TUNER_MODE_NORMAL : tuner::TUNER_MODE_CENTER;
        gui::waterfall.VFOMoveSingleClick = !centered;
        if (!centered) {
            tuner::tune(tuningMode, gui::waterfall.selectedVFO, gui::freqSelect.frequency);
        }
        core::configManager.acquire();
        core::configManager.conf["centerTuning"] = !centered;
        core::configManager.conf["frequency"] = gui::waterfall.getCenterFrequency();
        if (!centered && !gui::waterfall.selectedVFO.empty()) {
            core::configManager.conf["vfoOffsets"][gui::waterfall.selectedVFO] = 0;
        }
        core::configManager.release(true);
    }
    hint(centered ? "Center tuning is on. Click to move freely across the spectrum."
                  : "Keep the selected frequency at the center of the spectrum.");
    auto color = ImGui::GetColorU32(centered ? ImGuiCol_CheckMark : ImGuiCol_Text);
    auto draw = ImGui::GetWindowDrawList();
    draw->AddImage(centered ? icons::CENTER_TUNING : icons::NORMAL_TUNING, ImVec2(x + 6*s, mid - 11*s),
                   ImVec2(x + 28*s, mid + 11*s), ImVec2(0, 0), ImVec2(1, 1), color);
    if (modeLabel) { draw->AddText(ImVec2(x + 33*s, mid - 8*s), color, centered ? "Centered" : "Free tune"); }
}

void MainWindow::drawReceiverBar(bool shortcuts, float height) {
    const float s = style::uiScale;
    const float width = ImGui::GetWindowWidth();
    const bool wrap = width < 780*s;
    const bool brand = width >= 1000*s;
    const bool compact = width < 390*s;
    const float mid = wrap ? 25*s : height / 2;
    auto draw = ImGui::GetWindowDrawList();
    bar(0, 0, width, height);

    setPosition(10*s, mid - 18*s);
    if (toolbarButton("##sidebar", 36*s, 36*s, showMenu) ||
        (shortcuts && (ImGui::IsKeyPressed(ImGuiKey_Menu, false) || (ImGui::GetIO().KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_B, false))))) {
        setMenuVisible(!showMenu);
    }
    hint(showMenu ? "Hide panels  (Ctrl+B)" : "Show panels  (Ctrl+B)");
    ImU32 icon = ImGui::GetColorU32(showMenu ? ImGuiCol_CheckMark : ImGuiCol_Text);
    draw->AddRect(ImVec2(19*s, mid - 8*s), ImVec2(37*s, mid + 8*s), icon, 2*s, 0, 1.6f*s);
    draw->AddLine(ImVec2(25*s, mid - 8*s), ImVec2(25*s, mid + 8*s), icon, 1.6f*s);
    float left = 56*s;
    if (brand) {
        setPosition(left, mid - 19*s);
        if (toolbarButton("##about", 112*s, 38*s)) { showCredits = true; }
        hint("About SDR++");
        draw->AddImageRounded(icons::LOGO, ImVec2(left + 5*s, mid - 15*s), ImVec2(left + 35*s, mid + 15*s),
                              ImVec2(0, 0), ImVec2(1, 1), IM_COL32_WHITE, 6*s);
        draw->AddText(style::titleFont, style::titleFont->FontSize, ImVec2(left + 43*s, mid - 11*s), ImGui::GetColorU32(ImGuiCol_Text), "SDR++");
        left += 124*s;
    }

    setPosition(left, mid - 19*s);
    const bool blocked = !playing && (playButtonLocked || sourcemenu::selectedSource.empty());
    ImGui::BeginDisabled(blocked);
    bool playClicked = transportButton(playing, compact);
    ImGui::EndDisabled();
    hint(blocked ? "Choose an available input in Source first" : playing ? "Stop receiving  (End)" : "Start receiving  (End)");
    if (!blocked && (playClicked || (shortcuts && ImGui::IsKeyPressed(ImGuiKey_End, false)))) {
        setPlayState(!playing);
    }
    if (autostart) {
        autostart = false;
        if (!blocked) { setPlayState(true); }
    }

    left += (compact ? 46 : 112)*s;
    setPosition(width - 46*s, mid - 18*s);
    if (toolbarButton("##guide", 36*s, 36*s) || (shortcuts && ImGui::IsKeyPressed(ImGuiKey_F1, false))) { openGuide = true; }
    hint("Quick guide and keyboard shortcuts  (F1)");
    draw->AddCircle(ImVec2(width - 28*s, mid), 10*s, ImGui::GetColorU32(ImGuiCol_TextDisabled), 24, 1.6f*s);
    draw->AddText(ImVec2(width - 28*s - ImGui::CalcTextSize("?").x / 2, mid - 8*s), ImGui::GetColorU32(ImGuiCol_Text), "?");

    float right = width - 60*s;
    const float volumeWidth = std::min((width >= 1120*s || wrap ? 192 : 140)*s, right - left);
    right -= volumeWidth;
    setPosition(right, mid - 17*s);
    sigpath::sinkManager.showVolumeSlider(gui::waterfall.selectedVFO, "##main_volume", volumeWidth, 22*s, (int)(6*s), true);
    right -= 18*s;

    float space = right - left;
    const float reserved = wrap ? 0 : 445*s;
    if (space >= reserved + 140*s) {
        divider(right, mid, 30*s);
        float meterWidth = std::min(225*s, space - reserved - 35*s);
        right -= meterWidth + 18*s;
        setPosition(right, mid - 16*s);
        ImGui::SNRMeter(playing && !gui::waterfall.selectedVFO.empty() ? gui::waterfall.selectedVFOSNR :
                        std::numeric_limits<float>::quiet_NaN(), ImVec2(meterWidth, 32*s));
        right -= 16*s;
    }
    if (shortcuts && ImGui::GetIO().KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_L, false)) { openTuning = true; }
    if (shortcuts && ImGui::GetIO().KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_G, false)) { receiver::showRanges(); }
    if (shortcuts && ImGui::IsKeyPressed(ImGuiKey_F6, false)) { receiver::toggleScan(); }
    if (wrap) {
        float available = std::min(width - 20*s, 518*s);
        drawTuningControls(available, height - 27*s, (width - available)/2);
    }
    else {
        divider(left - 10*s, mid, 32*s);
        left += 12*s;
        float freeSpace = right - left;
        drawTuningControls(freeSpace, mid, left + std::max(0.0f, freeSpace - 515*s)*0.35f);
    }
}

void MainWindow::drawSpectrumBar(float left, float top, float width) {
    const float s = style::uiScale;
    const float mid = top + 22*s;
    auto draw = ImGui::GetWindowDrawList();
    const bool full = width >= 805*s;
    const bool showBand = width >= 620*s;
    const bool showDisplay = width >= 490*s;
    bar(left, top, width, 44*s);
    float x = left + 14*s;
    if (full) {
        ImVec2 wave[] = { {x, mid+3*s}, {x+4*s, mid+3*s}, {x+7*s, mid-3*s}, {x+11*s, mid+7*s},
                          {x+15*s, mid-8*s}, {x+19*s, mid+3*s}, {x+25*s, mid+3*s} };
        draw->AddPolyline(wave, IM_ARRAYSIZE(wave), ImGui::GetColorU32(ImGuiCol_CheckMark), 0, 2*s);
        x += 34*s;
        setPosition(x, mid - 8*s);
        ImGui::TextUnformatted("Spectrum");
        x += 80*s;
        divider(x, mid, 17*s);
        x += 14*s;
    }
    const auto& channel = gui::waterfall.selectedVFO;
    if (!gui::waterfall.vfos.empty()) {
        float channelWidth = std::clamp(width - (full ? 695 : showBand ? 560 : showDisplay ? 385 : 313)*s, 76*s, 162*s);
        setPosition(x, mid - ImGui::GetFrameHeight() / 2);
        ImGui::SetNextItemWidth(channelWidth);
        if (ImGui::BeginCombo("##channel", channel.c_str(), ImGuiComboFlags_HeightLarge)) {
            for (const auto& [name, vfo] : gui::waterfall.vfos) {
                if (ImGui::Selectable(name.c_str(), channel == name)) {
                    gui::waterfall.selectVFO(name);
                }
                if (channel == name) { ImGui::SetItemDefaultFocus(); }
            }
            ImGui::EndCombo();
        }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Selected channel (VFO)\n%s", channel.c_str()); }
        x += channelWidth + 16*s;
    }
    float right = left + width - 10*s;
    if (showDisplay) {
        right -= 72*s;
        setPosition(right, mid - 14*s);
        if (ImGui::Button("Display", ImVec2(72*s, 28*s))) { openPanel("Display"); }
        hint("Spectrum, waterfall and interface settings");
        right -= 7*s;
    }
    if (showBand) {
        right -= 86*s;
        setPosition(right, mid - 14*s);
        if (ImGui::Button("Band plan", ImVec2(86*s, 28*s))) { openPanel("Band Plan"); }
        hint("Choose a region, overlay detail and click-to-tune behavior");
        right -= 7*s;
    }
    right -= 103*s;
    setPosition(right, mid - 14*s);
    if (toolbarButton("##waterfall", 103*s, 28*s, displaymenu::showWaterfall)) {
        displaymenu::setWaterfallShown(!displaymenu::showWaterfall);
    }
    hint(displaymenu::showWaterfall ? "Hide signal history  (Home)" : "Show signal history  (Home)");
    ImU32 fg = ImGui::GetColorU32(displaymenu::showWaterfall ? ImGuiCol_CheckMark : ImGuiCol_TextDisabled);
    for (int i = -1; i <= 1; ++i) {
        draw->AddLine(ImVec2(right + 10*s, mid + i*4*s), ImVec2(right + (i == 0 ? 20 : 24)*s, mid + i*4*s), fg, 2*s);
    }
    draw->AddText(ImVec2(right + 31*s, mid - 8*s), fg, "Waterfall");

    if (right - x > 278*s) {
        right -= 100*s;
        setPosition(right, mid - 14*s);
        if (toolbarButton("##signals", 93*s, 28*s, gui::waterfall.showSignalMarkers)) {
            gui::waterfall.showSignalMarkers = !gui::waterfall.showSignalMarkers;
            core::configManager.acquire();
            core::configManager.conf["showSignalMarkers"] = gui::waterfall.showSignalMarkers;
            core::configManager.release(true);
        }
        hint("Mark signals on the spectrum. Right-click a red box to tune to its estimated center.");
        ImU32 color = gui::waterfall.showSignalMarkers ? IM_COL32(255, 85, 89, 255) : ImGui::GetColorU32(ImGuiCol_TextDisabled);
        draw->AddRect(ImVec2(right + 10*s, mid - 6*s), ImVec2(right + 23*s, mid + 6*s), color, 2*s, 0, 1.8f*s);
        draw->AddText(ImVec2(right + 31*s, mid - 8*s), ImGui::GetColorU32(ImGuiCol_Text), "Signals");
    }
    if (right - x >= 174*s) {
        setPosition(x, mid - 14*s);
        if (ImGui::Button("Ranges", ImVec2(76*s, 28*s))) { receiver::showRanges(); }
        hint("Jump to a band or save a custom frequency range  (Ctrl+G)");
        x += 83*s;
    }
    if (right - x >= 62*s) {
        setPosition(x, mid - 14*s);
        const bool scanning = receiver::scanActive();
        const float button = std::min(90*s,right-x-4*s);
        if (toolbarButton("##scan",button,28*s,scanning)) { receiver::toggleScan(); }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s  (F6)\n%s",scanning ? "Stop scan" : "Scan for signals",receiver::scanRangeText().c_str()); }
        const char* label = scanning ? (button >= 80*s ? "Stop scan" : "Stop") : "Scan";
        draw->AddText(ImVec2(x+(button-ImGui::CalcTextSize(label).x)/2,mid-8*s),
            ImGui::GetColorU32(ImGuiCol_CheckMark),label);
        x += button + 12*s;
    }
    const auto metric = [&](const std::string& text, const char* help) {
        float size = ImGui::CalcTextSize(text.c_str()).x;
        if (x + size < right - 10*s) {
            setPosition(x, mid - 8*s);
            ImGui::TextDisabled("%s", text.c_str());
            hint(help);
            x += size + 20*s;
        }
    };
    metric("Span  " + shortFrequency(gui::waterfall.getViewBandwidth()), "Frequency range currently visible on screen");
    auto selected = gui::waterfall.vfos.find(channel);
    if (selected != gui::waterfall.vfos.end()) {
        metric("Step  " + shortFrequency(selected->second->snapInterval), "Tuning step for the selected channel");
    }
}

void MainWindow::drawViewControls(float left, float top, float width) {
    const float s = style::uiScale;
    const float mid = top + 29*s;
    const bool compact = width < 590*s;
    const float gap = 16*s;
    float x = left + gap;
    const bool fitButton = width >= 267*s;
    const float sliderWidth = compact ? width - (fitButton ? 226 : 168)*s : (width - 13*gap) / 3;
    const float zoomWidth = std::max(42*s, sliderWidth);
    bar(left, top, width, 58*s);
    auto draw = ImGui::GetWindowDrawList();
    draw->AddLine(ImVec2(left, top), ImVec2(left + width, top), ImGui::GetColorU32(ImGuiCol_Separator));

    const auto label = [&](const char* name, const char* value, float trackWidth) {
        setPosition(x, top + 9*s);
        ImGui::TextDisabled("%s", name);
        const float size = ImGui::CalcTextSize(value).x;
        if (size + ImGui::CalcTextSize(name).x + 4*s <= trackWidth) {
            setPosition(x + trackWidth - size, top + 9*s);
            ImGui::TextUnformatted(value);
        }
        setPosition(x, top + 25*s);
    };

    const double bandwidth = gui::waterfall.getBandwidth();
    char value[48];
    snprintf(value, sizeof(value), "%.1fx", bandwidth / std::max(1.0, gui::waterfall.getViewBandwidth()));
    label("Zoom", value, zoomWidth);
    bool zoom = ImGui::TrackSlider("##zoom", &bw, 1, 0, zoomWidth);
    hint("Zoom in on the selected channel");
    x += zoomWidth + 10*s;
    if (fitButton) {
        setPosition(x, mid - 14*s);
        if (ImGui::Button("Fit", ImVec2(42*s, 28*s))) {
            bw = 1;
            zoom = true;
        }
        hint("Show the full input bandwidth");
        x += 42*s + gap;
    }
    if (zoom) {
        double span = std::min(1000.0 + bw*bw * (bandwidth - 1000.0), bandwidth);
        gui::waterfall.setViewBandwidth(span);
        auto vfo = gui::waterfall.vfos.find(gui::waterfall.selectedVFO);
        if (vfo != gui::waterfall.vfos.end()) { gui::waterfall.setViewOffset(vfo->second->centerOffset); }
    }

    bool changed = false;
    if (compact) {
        setPosition(x, mid - 14*s);
        if (ImGui::Button("Levels", ImVec2(62*s, 28*s))) { ImGui::OpenPopup("##levels"); }
        if (ImGui::BeginPopup("##levels")) {
            ImGui::TextUnformatted("Signal range");
            ImGui::SetNextItemWidth(185*s);
            changed |= ImGui::SliderFloat("Floor", &fftMin, -160, fftMax - 10, "%.0f dB", ImGuiSliderFlags_AlwaysClamp);
            ImGui::SetNextItemWidth(185*s);
            changed |= ImGui::SliderFloat("Ceiling", &fftMax, fftMin + 10, 0, "%.0f dB", ImGuiSliderFlags_AlwaysClamp);
            ImGui::EndPopup();
        }
    }
    else {
        divider(x, mid, 33*s);
        x += gap;
        snprintf(value, sizeof(value), "%.0f dB", fftMin);
        label("Floor", value, sliderWidth);
        if (ImGui::TrackSlider("##floor", &fftMin, -160, 0, sliderWidth)) {
            fftMin = std::min(fftMin, fftMax - 10);
            changed = true;
        }
        hint("Lowest displayed level. Raise it to darken background noise.");
        x += sliderWidth + gap*1.5f;
        snprintf(value, sizeof(value), "%.0f dB", fftMax);
        label("Ceiling", value, sliderWidth);
        if (ImGui::TrackSlider("##ceiling", &fftMax, -160, 0, sliderWidth)) {
            fftMax = std::max(fftMax, fftMin + 10);
            changed = true;
        }
        hint("Highest displayed level. Lower it to brighten weaker signals.");
    }
    setPosition(left + width - 68*s, mid - 14*s);
    ImGui::BeginDisabled(!gui::waterfall.hasSpectrum());
    if (ImGui::Button("Auto", ImVec2(54*s, 28*s))) {
        gui::waterfall.autoRange();
        fftMin = gui::waterfall.getFFTMin();
        fftMax = gui::waterfall.getFFTMax();
        changed = true;
    }
    else if (changed) { gui::waterfall.setSignalRange(fftMin, fftMax, !playing); }
    ImGui::EndDisabled();
    hint("Set the floor and ceiling from the current spectrum");
    if (changed) {
        core::configManager.acquire();
        core::configManager.conf["min"] = fftMin;
        core::configManager.conf["max"] = fftMax;
        core::configManager.release(true);
    }
}

void MainWindow::drawDialogs() {
    receiver::drawRanges();
    const float s = style::uiScale;
    ImVec2 screen = ImGui::GetIO().DisplaySize;
    auto center = [&](float width) {
        ImGui::SetNextWindowPos(ImVec2(screen.x * 0.5f, screen.y * 0.5f), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
        ImGui::SetNextWindowSize(ImVec2(std::min(width*s, screen.x - 16*s), 0));
        ImGui::SetNextWindowSizeConstraints(ImVec2(0, 0), ImVec2(screen.x, screen.y - 16*s));
    };
    const auto flags = ImGuiWindowFlags_NoMove | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoResize;
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(18*s, 16*s));
    if (openTuning) {
        openTuning = false;
        snprintf(tuneInput, sizeof(tuneInput), "%s", hrfreq::toString(gui::freqSelect.frequency).c_str());
        ImGui::OpenPopup("Tune to frequency");
    }
    center(390);
    if (ImGui::BeginPopupModal("Tune to frequency", nullptr, flags)) {
        lockWaterfallControls = true;
        ImGui::TextWrapped("Enter a frequency in MHz or include the unit.");
        ImGui::Spacing();
        if (ImGui::IsWindowAppearing()) { ImGui::SetKeyboardFocusHere(); }
        ImGui::FillWidth();
        bool enter = ImGui::InputTextWithHint("##tuneInput", "100.5 MHz", tuneInput, sizeof(tuneInput),
                                               ImGuiInputTextFlags_AutoSelectAll | ImGuiInputTextFlags_EnterReturnsTrue);
        double hz = 0;
        bool valid = hrfreq::parseTuningInput(tuneInput, hz);
        if (valid) {
            ImGui::TextColored(ImGui::GetStyleColorVec4(ImGuiCol_CheckMark), "%.0f Hz", hz);
        }
        else { ImGui::TextWrapped("Try 100.5, 810 kHz or 145500000 Hz."); }
        ImGui::Spacing();
        ImGui::BeginDisabled(!valid);
        if (ImGui::Button("Tune", ImVec2(95*s, 0)) || (enter && valid)) {
            gui::freqSelect.setFrequency((int64_t)hz);
            gui::freqSelect.frequencyChanged = true;
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        if (ImGui::Button("Cancel", ImVec2(85*s, 0)) || ImGui::IsKeyPressed(ImGuiKey_Escape, false)) {
            ImGui::CloseCurrentPopup();
        }
        if (ImGui::GetContentRegionAvail().x > 295*s) { ImGui::SameLine(); }
        if (ImGui::Button("Ranges")) {
            ImGui::CloseCurrentPopup();
            receiver::showRanges();
        }
        ImGui::EndPopup();
    }

    if (openGuide) {
        openGuide = false;
        ImGui::OpenPopup("Quick guide");
    }
    center(510);
    if (ImGui::BeginPopupModal("Quick guide", nullptr, flags)) {
        lockWaterfallControls = true;
        ImGui::PushFont(style::titleFont);
        ImGui::TextUnformatted("Getting started");
        ImGui::PopFont();
        ImGui::TextWrapped("Choose an input in Source, then press Start. Select a radio mode such as WFM for broadcast FM. Use Tune to enter a frequency.");
        ImGui::Spacing();
        ImGui::TextWrapped("Right-click a red box and choose Tune to emitter to identify the signal and set up the radio or decoder. Choose Tune frequency only to keep your settings.");
        ImGui::Spacing();
        ImGui::TextWrapped("Drag the frequency ruler to pan. Scroll over the spectrum to tune or drag the sides of a channel to change its bandwidth. Auto adjusts the display levels.");
        ImGui::Spacing();
        ImGui::Separator();
        ImGui::Spacing();
        const char* keys[][2] = {
            { "Ctrl+G", "Browse bands and saved frequency ranges" },
            { "F6", "Scan the selected range or stop scanning" },
            { "Ctrl+L", "Enter frequency" }, { "Ctrl+F", "Find a panel across all tabs" },
            { "Ctrl+B", "Show or hide panels" }, { "End", "Start or stop receiving" },
            { "Home", "Show or hide the waterfall" }, { "Shift + scroll", "Tune in larger steps" },
            { "Alt + scroll", "Tune in smaller steps" }, { "F1", "Open this guide" }
        };
        if (ImGui::BeginTable("##shortcuts", 2, ImGuiTableFlags_RowBg)) {
            ImGui::TableSetupColumn("Key", ImGuiTableColumnFlags_WidthFixed, 110*s);
            ImGui::TableSetupColumn("Action", ImGuiTableColumnFlags_WidthStretch);
            for (const auto& key : keys) {
                ImGui::TableNextColumn();
                ImGui::TextColored(ImGui::GetStyleColorVec4(ImGuiCol_CheckMark), "%s", key[0]);
                ImGui::TableNextColumn();
                ImGui::TextWrapped("%s", key[1]);
            }
            ImGui::EndTable();
        }
        ImGui::Spacing();
        if (ImGui::Button("Close", ImVec2(90*s, 0)) || ImGui::IsKeyPressed(ImGuiKey_Escape, false)) { ImGui::CloseCurrentPopup(); }
        ImGui::SameLine();
        if (ImGui::Button("About SDR++")) {
            ImGui::CloseCurrentPopup();
            showCredits = true;
        }
        ImGui::EndPopup();
    }
    if (showCredits) {
        showCredits = false;
        ImGui::OpenPopup("About SDR++");
    }
    if (ImGui::IsPopupOpen("About SDR++")) {
        lockWaterfallControls = true;
        center(540);
        credits::show();
    }
    ImGui::PopStyleVar();
}
