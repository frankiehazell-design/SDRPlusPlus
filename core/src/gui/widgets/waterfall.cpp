#include <gui/widgets/waterfall.h>
#include <gui/receiver_actions.h>
#include <imgui.h>
#include <imgui_internal.h>
#include <imutils.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <volk/volk.h>
#include <utils/flog.h>
#include <gui/gui.h>
#include <gui/style.h>
#include <gui/tuner.h>
#include <core.h>
#undef min
#undef max
#include <gui/widgets/signal_detection.h>

float DEFAULT_COLOR_MAP[][3] = {
    { 0x00, 0x00, 0x20 },
    { 0x00, 0x00, 0x30 },
    { 0x00, 0x00, 0x50 },
    { 0x00, 0x00, 0x91 },
    { 0x1E, 0x90, 0xFF },
    { 0xFF, 0xFF, 0xFF },
    { 0xFF, 0xFF, 0x00 },
    { 0xFE, 0x6D, 0x16 },
    { 0xFF, 0x00, 0x00 },
    { 0xC6, 0x00, 0x00 },
    { 0x9F, 0x00, 0x00 },
    { 0x75, 0x00, 0x00 },
    { 0x4A, 0x00, 0x00 }
};

// TODO: Fix this hacky BS

double freq_ranges[] = {
    1.0, 2.0, 2.5, 5.0,
    10.0, 20.0, 25.0, 50.0,
    100.0, 200.0, 250.0, 500.0,
    1000.0, 2000.0, 2500.0, 5000.0,
    10000.0, 20000.0, 25000.0, 50000.0,
    100000.0, 200000.0, 250000.0, 500000.0,
    1000000.0, 2000000.0, 2500000.0, 5000000.0,
    10000000.0, 20000000.0, 25000000.0, 50000000.0
};

inline double findBestRange(double bandwidth, int maxSteps) {
    for (int i = 0; i < 32; i++) {
        if (bandwidth / freq_ranges[i] < (double)maxSteps) {
            return freq_ranges[i];
        }
    }
    return 50000000.0;
}

// Use enough decimals to distinguish neighbouring ticks even at high zoom.
static void formatFrequency(char (&buf)[64], double hz, double stepHz = 1.0) {
    const double magnitude = std::abs(hz);
    const double unit = magnitude >= 1e9 ? 1e9 : magnitude >= 1e6 ? 1e6 : magnitude >= 1e3 ? 1e3 : 1.0;
    const char* suffix = unit == 1e9 ? "GHz" : unit == 1e6 ? "MHz" : unit == 1e3 ? "kHz" : "Hz";
    double step = stepHz / unit;
    int decimals = 0;
    while (decimals < 10 && std::abs(step - std::round(step)) > 1e-12) {
        step *= 10;
        ++decimals;
    }
    snprintf(buf, sizeof(buf), "%.*f %s", decimals, hz / unit, suffix);
}

inline void doZoom(int offset, int width, int inSize, int outSize, float* in, float* out) {
    if (inSize <= 0 || outSize <= 0) { return; }
    offset = std::clamp(offset, 0, inSize - 1);
    width = std::clamp(width, 1, inSize - offset);

    float factor = (float)width / (float)outSize;
    float sFactor = ceilf(factor);
    float uFactor;
    float id = offset;
    float maxVal;
    int sId;
    for (int i = 0; i < outSize; i++) {
        maxVal = -INFINITY;
        sId = std::min((int)id, inSize - 1);
        uFactor = (sId + sFactor > inSize) ? sFactor - ((sId + sFactor) - inSize) : sFactor;
        for (int j = 0; j < uFactor; j++) {
            if (in[sId + j] > maxVal) { maxVal = in[sId + j]; }
        }
        out[i] = maxVal;
        id += factor;
    }
}

namespace ImGui {
    WaterFall::WaterFall() {
        fftMin = -70.0;
        fftMax = 0.0;
        waterfallMin = -70.0;
        waterfallMax = 0.0;
        FFTAreaHeight = 300;
        newFFTAreaHeight = FFTAreaHeight;
        fftHeight = FFTAreaHeight - 50;
        dataWidth = 600;
        lastWidgetPos.x = 0;
        lastWidgetPos.y = 0;
        lastWidgetSize.x = 0;
        lastWidgetSize.y = 0;
        latestFFT = new float[dataWidth];
        latestFFTHold = new float[dataWidth];
        std::fill_n(latestFFT, dataWidth, -1000.0f);
        std::fill_n(latestFFTHold, dataWidth, -1000.0f);
        waterfallFb = new uint32_t[dataWidth]{};

        viewBandwidth = 1.0;
        wholeBandwidth = 1.0;

        updatePallette(DEFAULT_COLOR_MAP, 13);
    }

    void WaterFall::init() {
        glGenTextures(1, &textureId);
    }

    void WaterFall::drawScales() {
        ImDrawList* dl = window->DrawList;
        const float s = style::uiScale;
        const ImU32 grid = GetColorU32(ImGuiCol_Text, 0.11f);
        const ImU32 tick = GetColorU32(ImGuiCol_Text, 0.38f);
        const ImU32 label = GetColorU32(ImGuiCol_Text, 0.78f);
        const float textY = roundf((freqAreaMin.y + freqAreaMax.y - GetTextLineHeight()) * 0.5f);
        dl->AddRectFilled(ImVec2(widgetPos.x, freqAreaMin.y), ImVec2(widgetEndPos.x, freqAreaMax.y), GetColorU32(ImGuiCol_Text, 0.045f));
        dl->AddText(ImVec2(fftAreaMin.x - CalcTextSize("dBFS").x - 8 * s, textY), label, "dBFS");

        const float scale = fftHeight / (fftMax - fftMin);
        char buf[64];
        for (float db = floorf(fftMax / vRange) * vRange; db > fftMin; db -= vRange) {
            const float y = roundf(fftAreaMax.y - (db - fftMin) * scale);
            dl->AddLine(ImVec2(fftAreaMin.x, y), ImVec2(fftAreaMax.x, y), grid, s);
            dl->AddLine(ImVec2(fftAreaMin.x - 4 * s, y), ImVec2(fftAreaMin.x, y), tick, s);
            snprintf(buf, sizeof(buf), "%g", db);
            ImVec2 size = CalcTextSize(buf);
            if (y + size.y * 0.5f < freqAreaMin.y) {
                dl->AddText(ImVec2(std::max(widgetPos.x, fftAreaMin.x - size.x - 8 * s), roundf(y - size.y * 0.5f)), label, buf);
            }
        }

        // Reserve space in the ruler, keeping the signal and any module overlays unobscured.
        float cursorLeft = 0, cursorRight = 0;
        if ((mouseInFFT || mouseInWaterfall) && IsWindowHovered() && !IsMouseDown(ImGuiMouseButton_Left)) {
            const int column = std::clamp<int>(GetMousePos().x - fftAreaMin.x, 0, dataWidth - 1);
            const float x = fftAreaMin.x + column;
            formatFrequency(buf, lowerFreq + column * viewBandwidth / dataWidth);
            char readout[100];
            const char* value = buf;
            if (mouseInFFT && fftLines > 0 && std::isfinite(latestFFT[column]) && latestFFT[column] > -1000.0f) {
                snprintf(readout, sizeof(readout), "%s   %.1f dBFS", buf, latestFFT[column]);
                if (CalcTextSize(readout).x + 16 * s <= dataWidth) { value = readout; }
            }
            const float width = CalcTextSize(value).x + 16 * s;
            if (width <= dataWidth) {
                cursorLeft = std::clamp(x - width * 0.5f, fftAreaMin.x, fftAreaMax.x - width);
                cursorRight = cursorLeft + width;
                dl->AddLine(ImVec2(x, fftAreaMin.y), ImVec2(x, fftAreaMax.y), tick, s);
                dl->AddRectFilled(ImVec2(cursorLeft, textY - 4 * s), ImVec2(cursorRight, textY + GetTextLineHeight() + 4 * s),
                                  GetColorU32(ImGuiCol_CheckMark, 0.20f), 4 * s);
                dl->AddText(ImVec2(cursorLeft + 8 * s, textY), GetColorU32(ImGuiCol_Text), value);
            }
        }

        // Start one interval early so the partial interval at the left has minor ticks too.
        const double pixelsPerHz = dataWidth / viewBandwidth;
        float nextLabel = fftAreaMin.x;
        bool labelled = false;
        for (double freq = std::floor(lowerFreq / range) * range; freq <= upperFreq; freq += range) {
            const float x = roundf(fftAreaMin.x + (freq - lowerFreq) * pixelsPerHz);
            for (int i = 1; i < 5; ++i) {
                const float minor = roundf(x + i * range * pixelsPerHz / 5);
                if (minor > fftAreaMin.x && minor < fftAreaMax.x) {
                    dl->AddLine(ImVec2(minor, fftAreaMax.y), ImVec2(minor, fftAreaMax.y + 3 * s), tick, s);
                }
            }
            if (x < fftAreaMin.x) { continue; }
            dl->AddLine(ImVec2(x, fftAreaMin.y), ImVec2(x, fftAreaMax.y), grid, s);
            dl->AddLine(ImVec2(x, fftAreaMax.y), ImVec2(x, fftAreaMax.y + 6 * s), tick, s);
            formatFrequency(buf, freq, range);
            const float width = CalcTextSize(buf).x;
            const float left = roundf(x - width * 0.5f);
            if (left < nextLabel || left + width > fftAreaMax.x) { continue; }
            if (left < cursorRight + 6 * s && left + width > cursorLeft - 6 * s) { continue; }
            dl->AddText(ImVec2(left, textY), label, buf);
            nextLabel = left + width + 12 * s;
            labelled = true;
        }
        if (!labelled && cursorRight == 0) {
            formatFrequency(buf, (lowerFreq + upperFreq) * 0.5);
            float width = CalcTextSize(buf).x;
            if (width <= dataWidth) { dl->AddText(ImVec2(fftAreaMin.x + (dataWidth - width) * 0.5f, textY), label, buf); }
        }
    }

    void WaterFall::drawFFT() {
        std::lock_guard<std::recursive_mutex> lck(latestFFTMtx);
        float scaleFactor = fftHeight / (fftMax - fftMin);
        ImU32 trace = ImGui::GetColorU32(ImGuiCol_PlotLines);
        ImU32 traceHold = ImGui::ColorConvertFloat4ToU32(gui::themeManager.fftHoldColor);
        ImU32 shadow = ImGui::GetColorU32(ImGuiCol_PlotLines, 0.16f);
        drawScales();

        // Data
        if (latestFFT != NULL && fftLines > 0) {
            for (int i = 1; i < dataWidth; i++) {
                double aPos = fftAreaMax.y - ((latestFFT[i - 1] - fftMin) * scaleFactor);
                double bPos = fftAreaMax.y - ((latestFFT[i] - fftMin) * scaleFactor);
                aPos = std::clamp<double>(aPos, fftAreaMin.y + 1, fftAreaMax.y);
                bPos = std::clamp<double>(bPos, fftAreaMin.y + 1, fftAreaMax.y);
                window->DrawList->AddLine(ImVec2(fftAreaMin.x + i - 1, roundf(aPos)),
                                          ImVec2(fftAreaMin.x + i, roundf(bPos)), trace, 1.0);
                window->DrawList->AddLine(ImVec2(fftAreaMin.x + i, roundf(bPos)),
                                          ImVec2(fftAreaMin.x + i, fftAreaMax.y), shadow, 1.0);
            }
        }

        // Hold
        if (fftHold && latestFFT != NULL && latestFFTHold != NULL && fftLines > 0) {
            for (int i = 1; i < dataWidth; i++) {
                double aPos = fftAreaMax.y - ((latestFFTHold[i - 1] - fftMin) * scaleFactor);
                double bPos = fftAreaMax.y - ((latestFFTHold[i] - fftMin) * scaleFactor);
                aPos = std::clamp<double>(aPos, fftAreaMin.y + 1, fftAreaMax.y);
                bPos = std::clamp<double>(bPos, fftAreaMin.y + 1, fftAreaMax.y);
                window->DrawList->AddLine(ImVec2(fftAreaMin.x + i - 1, roundf(aPos)),
                                          ImVec2(fftAreaMin.x + i, roundf(bPos)), traceHold, 1.0);
            }
        }

        FFTRedrawArgs args;
        args.min = fftAreaMin;
        args.max = fftAreaMax;
        args.lowFreq = lowerFreq;
        args.highFreq = upperFreq;
        args.freqToPixelRatio = dataWidth / viewBandwidth;
        args.pixelToFreqRatio = viewBandwidth / (double)dataWidth;
        args.window = window;
        onFFTRedraw.emit(args);

        ImU32 axis = ImGui::GetColorU32(ImGuiCol_Text, 0.24f);
        window->DrawList->AddLine(ImVec2(fftAreaMin.x, fftAreaMax.y),
                                  ImVec2(fftAreaMax.x, fftAreaMax.y),
                                  axis, style::uiScale);
        window->DrawList->AddLine(ImVec2(fftAreaMin.x, fftAreaMin.y),
                                  ImVec2(fftAreaMin.x, fftAreaMax.y - 1),
                                  axis, style::uiScale);
    }

    void WaterFall::drawWaterfall() {
        const float s = style::uiScale;
        const float midX = (wfMin.x + wfMax.x) * 0.5f;
        const float split = freqAreaMax.y;
        const bool resizing = mouseInFFTResize || fftResizeSelect;
        window->DrawList->AddLine(ImVec2(widgetPos.x, split), ImVec2(widgetEndPos.x, split),
                                  resizing ? GetColorU32(ImGuiCol_CheckMark) : GetColorU32(ImGuiCol_Text, 0.15f), s);
        window->DrawList->AddRectFilled(ImVec2(midX - 16 * s, split - 3 * s), ImVec2(midX + 16 * s, split),
                                        GetColorU32(resizing ? ImGuiCol_CheckMark : ImGuiCol_TextDisabled), 2 * s);
        if (!fftLines && !gui::mainWindow.isPlaying()) {
            const char* hint = "Select a source and press Start";
            const ImVec2 size = CalcTextSize(hint);
            const float midY = (wfMin.y + wfMax.y) * 0.5f;
            if (size.x + 16 * s <= dataWidth && waterfallHeight >= 72 * s) {
                constexpr int heights[] = { 3, 6, 10, 5, 14, 8, 4, 7, 3 };
                for (int i = 0; i < 9; ++i) {
                    const float x = midX + (i - 4) * 5 * s;
                    const float y = midY - 12 * s;
                    window->DrawList->AddRectFilled(ImVec2(x - 1.5f * s, y - heights[i] * s),
                                                    ImVec2(x + 1.5f * s, y + heights[i] * s), GetColorU32(ImGuiCol_CheckMark, 0.7f), 1.5f * s);
                }
                window->DrawList->AddText(ImVec2(midX - size.x * 0.5f, midY + 12 * s), GetColorU32(ImGuiCol_Text, 0.7f), hint);
            }
            return;
        }
        if (waterfallUpdate) {
            waterfallUpdate = false;
            updateWaterfallTexture();
        }
        {
            std::lock_guard<std::mutex> lck(texMtx);
            window->DrawList->AddImage((void*)(intptr_t)textureId, wfMin, wfMax);
        }
        
        ImVec2 mPos = ImGui::GetMousePos();

        if (IS_IN_AREA(mPos, wfMin, wfMax) && !gui::mainWindow.lockWaterfallControls && !inputHandled) {
            for (auto const& [name, vfo] : vfos) {
                window->DrawList->AddRectFilled(vfo->wfRectMin, vfo->wfRectMax, vfo->color);
                if (!vfo->lineVisible) { continue; }
                window->DrawList->AddLine(vfo->wfLineMin, vfo->wfLineMax, GetColorU32(name == selectedVFO ? ImGuiCol_PlotLinesHovered : ImGuiCol_PlotHistogram), s);
            }
        }
    }

    void WaterFall::drawSignalMarkers() {
        if (!showSignalMarkers || !rawFFTs || !fftLines || rawFFTSize < 5 ||
            wholeBandwidth <= 0 || viewBandwidth <= 0 || fftMax <= fftMin) {
            markers.clear();
            markerSpectrum.clear();
            return;
        }
        const double now = ImGui::GetTime();
        const bool reset = markerSpectrum.empty() || markerLow != lowerFreq || markerSpan != viewBandwidth;
        if (reset || (fftGeneration != markerGeneration && now - markerTime >= 0.075)) {
            markerTime = now;
            markerGeneration = fftGeneration;
            markerLow = lowerFreq;
            markerSpan = viewBandwidth;
            // Preserve narrow carriers while bounding the detector cost at large FFT sizes.
            const double bin = wholeBandwidth / rawFFTSize;
            const double base = centerFreq - wholeBandwidth * 0.5;
            const int first = std::clamp(int(std::floor((lowerFreq - base) / bin)), 0, rawFFTSize - 1);
            const int end = std::clamp(int(std::ceil((upperFreq - base) / bin)), first + 1, rawFFTSize);
            const int stride = (end - first + 4095) / 4096;
            const int count = (end - first + stride - 1) / stride;
            const bool smooth = !reset && markerSpectrum.size() == size_t(count);
            markerSpectrum.resize(count);
            const float* raw = rawFFTs + currentFFTLine * rawFFTSize;
            const int rows = waterfallVisible ? std::min(fftLines, 4) : 1;
            for (int i = 0; i < count; ++i) {
                const int start = first + i * stride;
                float db = 0;
                for (int r = 0; r < rows; ++r) {
                    const float* line = r == 0 ? raw : rawFFTs + ((currentFFTLine + r) % waterfallHeight) * rawFFTSize;
                    db += *std::max_element(line + start, line + std::min(end, start + stride));
                }
                db /= rows;
                float& value = markerSpectrum[i];
                value = smooth && std::isfinite(value) ? value * 0.62f + db * 0.38f : db;
            }
            markers.clear();
            for (const auto& peak : signal_detection::findPeaks(markerSpectrum.data(), count)) {
                double index = first + peak.center * stride + (stride - 1) * 0.5;
                if (stride > 1 && peak.right - peak.left <= 1) {
                    const float* begin = raw + first + peak.left * stride;
                    const float* limit = raw + std::min(end, first + (peak.right + 1) * stride);
                    index = std::max_element(begin, limit) - raw;
                }
                const double hz = base + index * bin;
                if (hz >= 0 && hz >= lowerFreq && hz <= upperFreq) {
                    markers.push_back({hz, (peak.right - peak.left + 1) * stride * bin, peak.level});
                }
            }
        }

        const float s = style::uiScale;
        const float half = 9 * s;
        const double px = dataWidth / viewBandwidth;
        const ImVec2 mouse = ImGui::GetMousePos();
        const bool interactive = !gui::mainWindow.lockWaterfallControls && !inputHandled &&
            ImGui::IsWindowHovered() && IS_IN_AREA(mouse, fftAreaMin, fftAreaMax);
        const SignalMarker* hovered = nullptr;
        float best = 1e9f;
        window->DrawList->PushClipRect(fftAreaMin, fftAreaMax, true);
        for (const auto& mark : markers) {
            if (mark.level < fftMin) { continue; }
            const float x = fftAreaMin.x + (mark.frequency - lowerFreq) * px;
            const float y = std::max(fftAreaMin.y + half + s, fftAreaMax.y - (mark.level - fftMin) * fftHeight / (fftMax - fftMin));
            const float w = std::clamp(float(mark.width * px / 2) + 3*s, half, 24*s);
            const float dx = std::abs(mouse.x - x), dy = std::abs(mouse.y - y);
            const bool hit = interactive && dx <= w + 5*s && dy <= half + 7*s;
            if (hit && dx + dy < best) { hovered = &mark; best = dx + dy; }
            const ImVec2 a(x-w, y-half), b(x+w, y+half);
            window->DrawList->AddRectFilled(a, b, IM_COL32(255, 50, 60, hit ? 75 : 20), 2*s);
            window->DrawList->AddRect(a, b, IM_COL32(255, 70, 75, 255), 2*s, 0, (hit ? 2.5f : 1.7f)*s);
        }
        window->DrawList->PopClipRect();
        char label[64];
        if (hovered) {
            formatFrequency(label, std::round(hovered->frequency));
            ImGui::SetTooltip("Estimated center  %s\nRight-click to tune", label);
            if (ImGui::IsMouseClicked(ImGuiMouseButton_Right)) {
                // Freeze the estimate while new FFT frames arrive behind the menu.
                popupSignal = *hovered;
                popupSignal.frequency = std::round(popupSignal.frequency);
                ImGui::OpenPopup("##emitter");
            }
        }
        if (ImGui::BeginPopup("##emitter")) {
            formatFrequency(label, popupSignal.frequency);
            ImGui::TextDisabled("Estimated center");
            ImGui::TextUnformatted(label);
            ImGui::TextDisabled("%.2f kHz   %.1f dBFS", popupSignal.width / 1000, popupSignal.level);
            ImGui::Separator();
            if (ImGui::MenuItem("Tune to emitter")) {
                receiver::requestEmitter(popupSignal.frequency, popupSignal.width, popupSignal.level);
            }
            if (ImGui::MenuItem("Tune frequency only")) {
                gui::freqSelect.setFrequency((int64_t)popupSignal.frequency);
                gui::freqSelect.frequencyChanged = true;
            }
            ImGui::EndPopup();
        }
    }

    void WaterFall::drawVFOs() {
        for (auto const& [name, vfo] : vfos) {
            vfo->draw(window, name == selectedVFO);
        }
    }

    void WaterFall::addVFO(const std::string& name, WaterfallVFO* vfo) {
        std::lock_guard<std::recursive_mutex> lock(buf_mtx);
        vfos[name] = vfo;
    }

    void WaterFall::removeVFO(const std::string& name) {
        std::lock_guard<std::recursive_mutex> lock(buf_mtx);
        auto entry = vfos.find(name);
        if (entry == vfos.end()) { return; }
        if (relatedVfo == entry->second) {
            relatedVfo = nullptr;
            vfoBorderSelect = false;
        }
        vfos.erase(entry);
        if (selectedVFO == name) { selectFirstVFO(); }
    }

    void WaterFall::selectVFO(const std::string& name) {
        std::lock_guard<std::recursive_mutex> lock(buf_mtx);
        if (vfos.find(name) == vfos.end()) { return; }
        selectedVFO = name;
        selectedVFOChanged = true;
    }

    void WaterFall::selectFirstVFO() {
        std::lock_guard<std::recursive_mutex> lock(buf_mtx);
        selectedVFO = vfos.empty() ? "" : vfos.begin()->first;
        selectedVFOChanged = true;
    }

    void WaterFall::processInputs() {
        // Pre calculate useful values
        WaterfallVFO* selVfo = NULL;
        if (selectedVFO != "") {
            selVfo = vfos[selectedVFO];
        }
        ImVec2 mousePos = ImGui::GetMousePos();
        ImVec2 drag = ImGui::GetMouseDragDelta(ImGuiMouseButton_Left);
        ImVec2 dragOrigin(mousePos.x - drag.x, mousePos.y - drag.y);

        bool mouseHovered, mouseHeld;
        bool mouseClicked = ImGui::ButtonBehavior(ImRect(fftAreaMin, wfMax), GetID("WaterfallID"), &mouseHovered, &mouseHeld,
                                                  ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_PressedOnClick);

        const bool overView = ImGui::IsWindowHovered() || mouseHeld;
        mouseInFFTResize = overView && waterfallVisible && dragOrigin.x > widgetPos.x && dragOrigin.x < widgetEndPos.x &&
                           fabsf(dragOrigin.y - freqAreaMax.y) <= 4 * style::uiScale;
        mouseInFreq = overView && !mouseInFFTResize && IS_IN_AREA(dragOrigin, freqAreaMin, freqAreaMax);
        mouseInFFT = overView && IS_IN_AREA(dragOrigin, fftAreaMin, fftAreaMax);
        mouseInWaterfall = overView && waterfallVisible && !mouseInFFTResize && IS_IN_AREA(dragOrigin, wfMin, wfMax);

        int mouseWheel = ImGui::GetIO().MouseWheel;

        bool mouseMoved = false;
        if (mousePos.x != lastMousePos.x || mousePos.y != lastMousePos.y) { mouseMoved = true; }
        lastMousePos = mousePos;

        std::string hoveredVFOName = "";
        for (auto const& [name, _vfo] : vfos) {
            if (ImGui::IsMouseHoveringRect(_vfo->rectMin, _vfo->rectMax) || ImGui::IsMouseHoveringRect(_vfo->wfRectMin, _vfo->wfRectMax)) {
                hoveredVFOName = name;
                break;
            }
        }

        // Deselect everything if the mouse is released
        if (!ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
            if (fftResizeSelect) {
                FFTAreaHeight = newFFTAreaHeight;
                onResize();
            }

            fftResizeSelect = false;
            freqScaleSelect = false;
            vfoSelect = false;
            vfoBorderSelect = false;
            lastDrag = 0;
        }

        bool targetFound = false;

        // If the mouse was clicked anywhere in the waterfall, check if the resize was clicked
        if (mouseInFFTResize) {
            ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNS);
            if (ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
                fftResizeSelect = true;
                targetFound = true;
            }
        }
        else if (mouseInFreq) {
            ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
        }

        // If mouse was clicked inside the central part, check what was clicked
        if (mouseClicked && !targetFound) {
            mouseDownPos = mousePos;

            // First, check if a VFO border was selected
            for (auto const& [name, _vfo] : vfos) {
                if (_vfo->bandwidthLocked) { continue; }
                if (_vfo->rectMax.x - _vfo->rectMin.x < 10) { continue; }
                bool resizing = false;
                if (_vfo->reference != REF_LOWER) {
                    if (IS_IN_AREA(mousePos, _vfo->lbwSelMin, _vfo->lbwSelMax)) { resizing = true; }
                    else if (IS_IN_AREA(mousePos, _vfo->wfLbwSelMin, _vfo->wfLbwSelMax)) {
                        resizing = true;
                    }
                }
                if (_vfo->reference != REF_UPPER) {
                    if (IS_IN_AREA(mousePos, _vfo->rbwSelMin, _vfo->rbwSelMax)) { resizing = true; }
                    else if (IS_IN_AREA(mousePos, _vfo->wfRbwSelMin, _vfo->wfRbwSelMax)) {
                        resizing = true;
                    }
                }
                if (!resizing) { continue; }
                relatedVfo = _vfo;
                vfoBorderSelect = true;
                targetFound = true;
                break;
            }

            // Next, check if a VFO was selected
            if (!targetFound && hoveredVFOName != "") {
                selectedVFO = hoveredVFOName;
                selectedVFOChanged = true;
                targetFound = true;
                return;
            }

            // Now, check frequency scale
            if (!targetFound && mouseInFreq) {
                freqScaleSelect = true;
            }
        }

        // If the FFT resize bar was selected, resize FFT accordingly
        if (fftResizeSelect) {
            ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNS);
            newFFTAreaHeight = clampSplitHeight(mousePos.y - widgetPos.y);
            ImGui::GetForegroundDrawList()->AddLine(ImVec2(widgetPos.x, newFFTAreaHeight + widgetPos.y), ImVec2(widgetEndPos.x, newFFTAreaHeight + widgetPos.y),
                                                    ImGui::GetColorU32(ImGuiCol_SeparatorActive), style::uiScale);
            return;
        }

        // If a vfo border is selected, resize VFO accordingly
        if (vfoBorderSelect) {
            ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
            double dist = (relatedVfo->reference == REF_CENTER) ? fabsf(mousePos.x - relatedVfo->lineMin.x) : (mousePos.x - relatedVfo->lineMin.x);
            if (relatedVfo->reference == REF_UPPER) { dist = -dist; }
            double hzDist = dist * (viewBandwidth / (double)dataWidth);
            if (relatedVfo->reference == REF_CENTER) {
                hzDist *= 2.0;
            }
            hzDist = std::clamp<double>(hzDist, relatedVfo->minBandwidth, relatedVfo->maxBandwidth);
            relatedVfo->setBandwidth(hzDist);
            relatedVfo->onUserChangedBandwidth.emit(hzDist);
            return;
        }

        // If the frequency scale is selected, move it
        if (freqScaleSelect) {
            ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
            double deltax = drag.x - lastDrag;
            lastDrag = drag.x;
            double viewDelta = deltax * (viewBandwidth / (double)dataWidth);

            viewOffset -= viewDelta;

            if (viewOffset + (viewBandwidth / 2.0) > wholeBandwidth / 2.0) {
                double freqOffset = (viewOffset + (viewBandwidth / 2.0)) - (wholeBandwidth / 2.0);
                viewOffset = (wholeBandwidth / 2.0) - (viewBandwidth / 2.0);
                if (!centerFrequencyLocked) {
                    centerFreq += freqOffset;
                    centerFreqMoved = true;
                }
            }
            if (viewOffset - (viewBandwidth / 2.0) < -(wholeBandwidth / 2.0)) {
                double freqOffset = (viewOffset - (viewBandwidth / 2.0)) + (wholeBandwidth / 2.0);
                viewOffset = (viewBandwidth / 2.0) - (wholeBandwidth / 2.0);
                if (!centerFrequencyLocked) {
                    centerFreq += freqOffset;
                    centerFreqMoved = true;
                }
            }

            lowerFreq = (centerFreq + viewOffset) - (viewBandwidth / 2.0);
            upperFreq = (centerFreq + viewOffset) + (viewBandwidth / 2.0);

            if (viewBandwidth != wholeBandwidth) {
                updateAllVFOs();
                if (_fullUpdate) { updateWaterfallFb(); };
            }
            return;
        }

        // If the mouse wheel is moved on the frequency scale
        if (mouseWheel != 0 && mouseInFreq) {
            viewOffset -= (double)mouseWheel * viewBandwidth / 20.0;

            if (viewOffset + (viewBandwidth / 2.0) > wholeBandwidth / 2.0) {
                double freqOffset = (viewOffset + (viewBandwidth / 2.0)) - (wholeBandwidth / 2.0);
                viewOffset = (wholeBandwidth / 2.0) - (viewBandwidth / 2.0);
                centerFreq += freqOffset;
                centerFreqMoved = true;
            }
            if (viewOffset - (viewBandwidth / 2.0) < -(wholeBandwidth / 2.0)) {
                double freqOffset = (viewOffset - (viewBandwidth / 2.0)) + (wholeBandwidth / 2.0);
                viewOffset = (viewBandwidth / 2.0) - (wholeBandwidth / 2.0);
                centerFreq += freqOffset;
                centerFreqMoved = true;
            }

            lowerFreq = (centerFreq + viewOffset) - (viewBandwidth / 2.0);
            upperFreq = (centerFreq + viewOffset) + (viewBandwidth / 2.0);

            if (viewBandwidth != wholeBandwidth) {
                updateAllVFOs();
                if (_fullUpdate) { updateWaterfallFb(); };
            }
            return;
        }

        // If the left and right keys are pressed while hovering the freq scale, move it too
        bool leftKeyPressed = ImGui::IsKeyPressed(ImGuiKey_LeftArrow);
        if ((leftKeyPressed || ImGui::IsKeyPressed(ImGuiKey_RightArrow)) && mouseInFreq && !GetIO().WantTextInput) {
            viewOffset += leftKeyPressed ? (viewBandwidth / 20.0) : (-viewBandwidth / 20.0);

            if (viewOffset + (viewBandwidth / 2.0) > wholeBandwidth / 2.0) {
                double freqOffset = (viewOffset + (viewBandwidth / 2.0)) - (wholeBandwidth / 2.0);
                viewOffset = (wholeBandwidth / 2.0) - (viewBandwidth / 2.0);
                centerFreq += freqOffset;
                centerFreqMoved = true;
            }
            if (viewOffset - (viewBandwidth / 2.0) < -(wholeBandwidth / 2.0)) {
                double freqOffset = (viewOffset - (viewBandwidth / 2.0)) + (wholeBandwidth / 2.0);
                viewOffset = (viewBandwidth / 2.0) - (wholeBandwidth / 2.0);
                centerFreq += freqOffset;
                centerFreqMoved = true;
            }

            lowerFreq = (centerFreq + viewOffset) - (viewBandwidth / 2.0);
            upperFreq = (centerFreq + viewOffset) + (viewBandwidth / 2.0);

            if (viewBandwidth != wholeBandwidth) {
                updateAllVFOs();
                if (_fullUpdate) { updateWaterfallFb(); };
            }
            return;
        }

        // Finally, if nothing else was selected, just move the VFO
        if ((VFOMoveSingleClick ? ImGui::IsMouseClicked(ImGuiMouseButton_Left) : ImGui::IsMouseDown(ImGuiMouseButton_Left)) && (mouseInFFT | mouseInWaterfall) && (mouseMoved || hoveredVFOName == "")) {
            if (selVfo != NULL) {
                int refCenter = mousePos.x - fftAreaMin.x;
                if (refCenter >= 0 && refCenter < dataWidth) {
                    double off = ((((double)refCenter / ((double)dataWidth / 2.0)) - 1.0) * (viewBandwidth / 2.0)) + viewOffset;
                    off += centerFreq;
                    off = (round(off / selVfo->snapInterval) * selVfo->snapInterval) - centerFreq;
                    selVfo->setOffset(off);
                }
            }
        }
        else if (overView && !ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
            // Check if a VFO is hovered. If yes, show tooltip
            for (auto const& [name, _vfo] : vfos) {
                if (ImGui::IsMouseHoveringRect(_vfo->rectMin, _vfo->rectMax) || ImGui::IsMouseHoveringRect(_vfo->wfRectMin, _vfo->wfRectMax)) {
                    char buf[64];
                    ImGui::BeginTooltip();

                    ImGui::TextUnformatted(name.c_str());
                    formatFrequency(buf, _vfo->generalOffset + centerFreq);
                    ImGui::TextUnformatted(buf);

                    if (ImGui::GetIO().KeyCtrl) {
                        ImGui::Separator();
                        formatFrequency(buf, _vfo->bandwidth);
                        ImGui::Text("Bandwidth  %s%s", buf, _vfo->bandwidthLocked ? " (locked)" : "");

                        float strength, snr;
                        if (calculateVFOSignalInfo(waterfallVisible ? &rawFFTs[currentFFTLine * rawFFTSize] : rawFFTs, _vfo, strength, snr)) {
                            ImGui::Text("Strength  %0.1f dBFS", strength);
                            ImGui::Text("SNR  %0.1f dB", snr);
                        }
                    }
#ifndef __ANDROID__
                    else { ImGui::TextDisabled("Hold Ctrl for details"); }
#endif

                    ImGui::EndTooltip();
                    break;
                }
            }
        }

        if (GetIO().WantTextInput) { return; }
        // Handle Page Up to cycle through VFOs
        if (ImGui::IsKeyPressed(ImGuiKey_PageUp) && selVfo != NULL) {
            std::string next = (--vfos.end())->first;
            std::string lowest = "";
            double lowestOffset = INFINITY;
            double firstVfoOffset = selVfo->generalOffset;
            double smallestDistance = INFINITY;
            bool found = false;
            for (auto& [_name, _vfo] : vfos) {
                if (_vfo->generalOffset > firstVfoOffset && (_vfo->generalOffset - firstVfoOffset) < smallestDistance) {
                    next = _name;
                    smallestDistance = (_vfo->generalOffset - firstVfoOffset);
                    found = true;
                }
                if (_vfo->generalOffset < lowestOffset) {
                    lowestOffset = _vfo->generalOffset;
                    lowest = _name;
                }
            }
            selectedVFO = found ? next : lowest;
            selectedVFOChanged = true;
        }

        // Handle Page Down to cycle through VFOs
        if (ImGui::IsKeyPressed(ImGuiKey_PageDown) && selVfo != NULL) {
            std::string next = (--vfos.end())->first;
            std::string highest = "";
            double highestOffset = -INFINITY;
            double firstVfoOffset = selVfo->generalOffset;
            double smallestDistance = INFINITY;
            bool found = false;
            for (auto& [_name, _vfo] : vfos) {
                if (_vfo->generalOffset < firstVfoOffset && (firstVfoOffset - _vfo->generalOffset) < smallestDistance) {
                    next = _name;
                    smallestDistance = (firstVfoOffset - _vfo->generalOffset);
                    found = true;
                }
                if (_vfo->generalOffset > highestOffset) {
                    highestOffset = _vfo->generalOffset;
                    highest = _name;
                }
            }
            selectedVFO = found ? next : highest;
            selectedVFOChanged = true;
        }
    }

    bool WaterFall::calculateVFOSignalInfo(float* fftLine, WaterfallVFO* _vfo, float& strength, float& snr) {
        if (fftLine == NULL || fftLines <= 0) { return false; }

        // Calculate FFT index data
        double vfoMinSizeFreq = _vfo->centerOffset - _vfo->bandwidth;
        double vfoMinFreq = _vfo->centerOffset - (_vfo->bandwidth / 2.0);
        double vfoMaxFreq = _vfo->centerOffset + (_vfo->bandwidth / 2.0);
        double vfoMaxSizeFreq = _vfo->centerOffset + _vfo->bandwidth;
        int vfoMinSideOffset = std::clamp<int>(((vfoMinSizeFreq / (wholeBandwidth / 2.0)) * (double)(rawFFTSize / 2)) + (rawFFTSize / 2), 0, rawFFTSize);
        int vfoMinOffset = std::clamp<int>(((vfoMinFreq / (wholeBandwidth / 2.0)) * (double)(rawFFTSize / 2)) + (rawFFTSize / 2), 0, rawFFTSize);
        int vfoMaxOffset = std::clamp<int>(((vfoMaxFreq / (wholeBandwidth / 2.0)) * (double)(rawFFTSize / 2)) + (rawFFTSize / 2), 0, rawFFTSize);
        int vfoMaxSideOffset = std::clamp<int>(((vfoMaxSizeFreq / (wholeBandwidth / 2.0)) * (double)(rawFFTSize / 2)) + (rawFFTSize / 2), 0, rawFFTSize);

        double avg = 0;
        float max = -INFINITY;
        int avgCount = 0;

        // Calculate Left average
        for (int i = vfoMinSideOffset; i < vfoMinOffset; i++) {
            avg += fftLine[i];
            avgCount++;
        }

        // Calculate Right average
        for (int i = vfoMaxOffset + 1; i < vfoMaxSideOffset; i++) {
            avg += fftLine[i];
            avgCount++;
        }

        if (!avgCount || vfoMinOffset >= rawFFTSize) { return false; }
        avg /= (double)(avgCount);

        // Calculate max
        for (int i = vfoMinOffset; i <= vfoMaxOffset && i < rawFFTSize; i++) {
            if (fftLine[i] > max) { max = fftLine[i]; }
        }

        strength = max;
        snr = max - avg;

        return true;
    }

    void WaterFall::updateWaterfallFb() {
        if (!waterfallVisible || rawFFTs == NULL) {
            return;
        }
        double offsetRatio = viewOffset / (wholeBandwidth / 2.0);
        int drawDataSize;
        int drawDataStart;
        // TODO: Maybe put on the stack for faster alloc?
        float* tempData = new float[dataWidth];
        float pixel;
        float dataRange = waterfallMax - waterfallMin;
        int count = std::min<float>(waterfallHeight, fftLines);
        if (rawFFTs != NULL && fftLines >= 0) {
            for (int i = 0; i < count; i++) {
                drawDataSize = (viewBandwidth / wholeBandwidth) * rawFFTSize;
                drawDataStart = (((double)rawFFTSize / 2.0) * (offsetRatio + 1)) - (drawDataSize / 2);
                doZoom(drawDataStart, drawDataSize, rawFFTSize, dataWidth, &rawFFTs[((i + currentFFTLine) % waterfallHeight) * rawFFTSize], tempData);
                for (int j = 0; j < dataWidth; j++) {
                    pixel = (std::clamp<float>(tempData[j], waterfallMin, waterfallMax) - waterfallMin) / dataRange;
                    waterfallFb[(i * dataWidth) + j] = waterfallPallet[(int)(pixel * (WATERFALL_RESOLUTION - 1))];
                }
            }

            // Empty rows are transparent so switching themes also updates unused history.
            std::fill(waterfallFb + count * dataWidth, waterfallFb + waterfallHeight * dataWidth, 0u);
        }
        delete[] tempData;
        waterfallUpdate = true;
    }

    static std::string bpFreq(double hz) {
        char buf[64];
        if (hz >= 1e9) { snprintf(buf, sizeof(buf), "%.6g GHz", hz / 1e9); }
        else if (hz >= 1e6) { snprintf(buf, sizeof(buf), "%.6g MHz", hz / 1e6); }
        else { snprintf(buf, sizeof(buf), "%.6g kHz", hz / 1e3); }
        return buf;
    }

    void WaterFall::drawBandPlan() {
        bandplanHits.clear();
        double horizScale = (double)dataWidth / viewBandwidth;
        float rowH = ImGui::CalcTextSize("0").y * 1.6f;
        bool bottom = (bandPlanPos == BANDPLAN_POS_BOTTOM);
        auto xOf = [&](double f) { return (float)(fftAreaMin.x + (f - lowerFreq) * horizScale); };
        auto visible = [&](double a, double b) { return b >= lowerFreq && a <= upperFreq; };

        // Which detail rows have room: segments once one in view is wide enough to see, markers once they are
        // spread out enough to tell apart
        bool showSeg = false, showMark = false;
        if (bandplanDetail >= 1) {
            for (auto& b : bandplan->bands) {
                if (b.level >= 1 && visible(b.start, b.end) && (std::min(b.end, upperFreq) - std::max(b.start, lowerFreq)) * horizScale >= 8.0) {
                    showSeg = true;
                    break;
                }
            }
        }
        if (bandplanDetail >= 2) {
            int n = 0;
            for (auto& m : bandplan->markers) { n += (m.frequency >= lowerFreq && m.frequency <= upperFreq); }
            showMark = n > 0 && n <= dataWidth / (10.0f * style::uiScale);
        }
        // Overlapping entries (433 MHz ISM inside 70cm, TETRA inside military air...) go into extra lanes of their
        // row instead of drawing over each other. Only what is in view counts, so lanes appear only when needed
        std::vector<std::pair<const bandplan::Band_t*, int>> placed;
        int lanes[2] = { 0, 0 };
        for (int lvl = 0; lvl < 2; lvl++) {
            if (lvl == 1 && !showSeg) { break; }
            std::vector<double> laneEnd;
            for (auto& b : bandplan->bands) {
                if (std::min(b.level, 1) != lvl || !visible(b.start, b.end)) { continue; }
                int lane = -1;
                for (int l = 0; l < (int)laneEnd.size(); l++) {
                    if (laneEnd[(size_t)l] <= b.start) {
                        lane = l;
                        break;
                    }
                }
                if (lane < 0) {
                    if (laneEnd.size() < 3) {
                        lane = (int)laneEnd.size();
                        laneEnd.push_back(0);
                    }
                    else { lane = 2; }
                }
                laneEnd[(size_t)lane] = std::max(laneEnd[(size_t)lane], b.end);
                placed.push_back({ &b, lane });
            }
            lanes[lvl] = (int)laneEnd.size();
        }

        // Bands sit against the edge chosen in the settings; the detail rows stack inwards from them
        auto rowRect = [&](int row, float& top, float& bot) {
            if (bottom) {
                bot = fftAreaMax.y - row * rowH;
                top = bot - rowH;
            }
            else {
                top = fftAreaMin.y + 1 + row * rowH;
                bot = top + rowH;
            }
        };

        auto drawSpan = [&](const bandplan::Band_t& b, int row) {
            if (!visible(b.start, b.end) || (row + 1) * rowH > fftHeight) { return; }
            bool startVis = b.start > lowerFreq, endVis = b.end < upperFreq;
            float aPos = std::max(xOf(std::max(b.start, lowerFreq)), fftAreaMin.x + 1);
            float bPos = xOf(std::min(b.end, upperFreq));
            float width = bPos - aPos;
            if (width < 1.0f) { return; }
            float top, bot;
            rowRect(row, top, bot);
            auto col = bandplan::colorFor(b.type);
            window->DrawList->AddRectFilled(ImVec2(roundf(aPos), top), ImVec2(roundf(bPos), bot), col.transColorValue);
            if (startVis) { window->DrawList->AddLine(ImVec2(roundf(aPos), top), ImVec2(roundf(aPos), bot - 1), col.colorValue, style::uiScale); }
            if (endVis) { window->DrawList->AddLine(ImVec2(roundf(bPos), top), ImVec2(roundf(bPos), bot - 1), col.colorValue, style::uiScale); }
            ImVec2 txtSz = ImGui::CalcTextSize(b.name.c_str());
            if (txtSz.x + 4 <= width) {
                float cPos = (aPos + bPos) / 2.0f;
                window->DrawList->AddText(ImVec2(cPos - txtSz.x / 2.0f, (top + bot) / 2.0f - txtSz.y / 2.0f), IM_COL32(255, 255, 255, 255), b.name.c_str());
            }
            BandPlanHit h;
            h.min = ImVec2(aPos, top);
            h.max = ImVec2(bPos, bot);
            h.band = &b;
            bandplanHits.push_back(h);
        };

        for (auto& [b, lane] : placed) { drawSpan(*b, b->level == 0 ? lane : lanes[0] + lane); }

        if (showMark && (lanes[0] + lanes[1] + 1) * rowH <= fftHeight) {
            int row = lanes[0] + lanes[1];
            float top, bot;
            rowRect(row, top, bot);
            struct Label {
                float x, w;
                int prio;
                const bandplan::Marker_t* m;
            };
            std::vector<Label> labels;
            for (auto& m : bandplan->markers) {
                if (m.frequency < lowerFreq || m.frequency > upperFreq) { continue; }
                float x = roundf(xOf(m.frequency));
                auto col = bandplan::colorFor(m.type);
                // Tick through the marker row, with a small triangle pointing at the frequency
                float tipY = bottom ? top : bot;
                float baseY = bottom ? top + rowH * 0.35f : bot - rowH * 0.35f;
                float hw = 3.0f * style::uiScale;
                window->DrawList->AddTriangleFilled(ImVec2(x - hw, baseY), ImVec2(x + hw, baseY), ImVec2(x, tipY), col.colorValue);
                window->DrawList->AddLine(ImVec2(x, top), ImVec2(x, bot), col.colorValue, style::uiScale);
                // Emergency and calling frequencies get their labels first, then data/digital, then the rest
                int prio = (m.type == "emergency" || m.type == "calling") ? 0 : (m.type == "data" || m.type == "digital" || m.type == "satellite") ? 1 : 2;
                labels.push_back({ x, ImGui::CalcTextSize(m.name.c_str()).x, prio, &m });
                BandPlanHit h;
                h.min = ImVec2(x - 4 * style::uiScale, top);
                h.max = ImVec2(x + 4 * style::uiScale, bot);
                h.marker = &m;
                bandplanHits.push_back(h);
            }
            // Labels to the right of their tick; one that would overlap a label already placed is left out (its
            // tick and tooltip stay)
            std::stable_sort(labels.begin(), labels.end(), [](const Label& p, const Label& q) { return p.prio < q.prio; });
            std::vector<std::pair<float, float>> used;
            float gap = 6 * style::uiScale;
            for (auto& l : labels) {
                float lx = l.x + 3 * style::uiScale, rx = lx + l.w;
                if (rx >= fftAreaMax.x) { continue; }
                bool clash = false;
                for (auto& u : used) {
                    if (lx < u.second + gap && rx + gap > u.first) {
                        clash = true;
                        break;
                    }
                }
                if (clash) { continue; }
                used.push_back({ l.x - 2, rx });
                float ty = (top + bot) / 2 - ImGui::GetTextLineHeight() / 2;
                window->DrawList->AddRectFilled(ImVec2(lx - 1, ty), ImVec2(rx + 1, ty + ImGui::GetTextLineHeight()), IM_COL32(0, 0, 0, 140));
                window->DrawList->AddText(ImVec2(lx, ty), IM_COL32(255, 255, 255, 255), l.m->name.c_str());
            }
        }

        // Tooltip for whatever is under the mouse: markers first (they are the narrowest), then segments, then bands
        if (!ImGui::IsWindowHovered(ImGuiHoveredFlags_AllowWhenBlockedByActiveItem) || ImGui::IsMouseDown(ImGuiMouseButton_Left)) { return; }
        const BandPlanHit* hit = nullptr;
        for (auto& h : bandplanHits) {
            if (!ImGui::IsMouseHoveringRect(h.min, h.max)) { continue; }
            int rank = h.marker ? 3 : (h.band->level >= 1 ? 2 : 1);
            int best = !hit ? 0 : hit->marker ? 3 : (hit->band->level >= 1 ? 2 : 1);
            if (rank > best) { hit = &h; }
        }
        if (!hit) { return; }
        if (bandplanClickTune && !selectedVFO.empty() && (hit->marker || hit->band->level >= 1)) {
            ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
        }
        const std::string& name = hit->marker ? hit->marker->name : hit->band->name;
        const std::string& mode = hit->marker ? hit->marker->mode : hit->band->mode;
        const std::string& notes = hit->marker ? hit->marker->notes : hit->band->notes;
        double bw = hit->marker ? hit->marker->bandwidth : hit->band->bandwidth;
        ImGui::BeginTooltip();
        ImGui::TextUnformatted(name.c_str());
        ImGui::Separator();
        if (hit->marker) { ImGui::Text("%s", bpFreq(hit->marker->frequency).c_str()); }
        else { ImGui::Text("%s - %s", bpFreq(hit->band->start).c_str(), bpFreq(hit->band->end).c_str()); }
        if (!mode.empty()) {
            if (bw > 0) { ImGui::Text("Mode: %s, %s", mode.c_str(), bpFreq(bw).c_str()); }
            else { ImGui::Text("Mode: %s", mode.c_str()); }
        }
        if (!notes.empty()) {
            ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + 320 * style::uiScale);
            ImGui::TextUnformatted(notes.c_str());
            ImGui::PopTextWrapPos();
        }
        if (bandplanClickTune && (hit->marker || hit->band->level >= 1)) { ImGui::TextDisabled("Click to tune%s", mode.empty() ? "" : " and set the mode"); }
        ImGui::EndTooltip();
    }

    // A click on a marker or segment tunes to it and sets the mode; anything else (including the band row) is left
    // to the normal waterfall handling
    bool WaterFall::bandPlanClick() {
        if (!bandplanClickTune || !bandplanVisible || !bandplan || selectedVFO.empty()) { return false; }
        if (!ImGui::IsMouseClicked(ImGuiMouseButton_Left) || !ImGui::IsWindowHovered()) { return false; }
        const BandPlanHit* hit = nullptr;
        for (auto& h : bandplanHits) {
            if (!ImGui::IsMouseHoveringRect(h.min, h.max)) { continue; }
            if (h.marker) {
                hit = &h;
                break;
            }
            if (h.band->level >= 1 && !hit) { hit = &h; }
        }
        if (!hit) { return false; }
        double freq;
        std::string mode;
        double bw;
        if (hit->marker) {
            freq = hit->marker->frequency;
            mode = hit->marker->mode;
            bw = hit->marker->bandwidth;
        }
        else {
            // Where in the segment was clicked
            freq = lowerFreq + (ImGui::GetMousePos().x - fftAreaMin.x) * (viewBandwidth / (double)dataWidth);
            freq = std::clamp(freq, hit->band->start, hit->band->end);
            mode = hit->band->mode;
            bw = hit->band->bandwidth;
        }
        core::configManager.acquire();
        bool center = core::configManager.conf["centerTuning"];
        core::configManager.release();
        tuner::tune(center ? tuner::TUNER_MODE_CENTER : tuner::TUNER_MODE_NORMAL, selectedVFO, freq);
        // The radio module's interface: 1 = set mode, 3 = set bandwidth (see radio_interface.h)
        int demod = bandplan::demodIndex(mode);
        if (demod >= 0 && core::modComManager.interfaceExists(selectedVFO) && core::modComManager.getModuleName(selectedVFO) == "radio") {
            core::modComManager.callInterface(selectedVFO, 1, &demod, NULL);
            if (bw > 0) {
                float fbw = (float)bw;
                core::modComManager.callInterface(selectedVFO, 3, &fbw, NULL);
            }
        }
        return true;
    }

    void WaterFall::updateWaterfallTexture() {
        std::lock_guard<std::mutex> lck(texMtx);
        glBindTexture(GL_TEXTURE_2D, textureId);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, dataWidth, waterfallHeight, 0, GL_RGBA, GL_UNSIGNED_BYTE, (uint8_t*)waterfallFb);
    }

    void WaterFall::onPositionChange() {
        fftAreaMin = ImVec2(widgetPos.x + 50 * style::uiScale, widgetPos.y + 10 * style::uiScale);
        fftAreaMax = ImVec2(fftAreaMin.x + dataWidth, fftAreaMin.y + fftHeight);
        freqAreaMin = ImVec2(fftAreaMin.x, fftAreaMax.y + 1);
        freqAreaMax = ImVec2(fftAreaMax.x, fftAreaMax.y + 40 * style::uiScale);
        wfMin = ImVec2(fftAreaMin.x, freqAreaMax.y + 1);
        wfMax = ImVec2(fftAreaMax.x, wfMin.y + (waterfallVisible ? waterfallHeight : 0));
        bandplanHits.clear();
        updateAllVFOs();
    }

    // Keep both graphs usable in shorter windows without overwriting the saved split.
    int WaterFall::clampSplitHeight(int height) const {
        const int ruler = 50 * style::uiScale;
        const int available = (int)widgetSize.y - ruler - 1;
        const int minSpectrum = std::min<int>(100 * style::uiScale, available / 3);
        const int minHistory = std::min<int>(48 * style::uiScale, available / 3);
        return std::clamp(height, ruler + minSpectrum, ruler + available - minHistory);
    }

    void WaterFall::onResize() {
        std::lock_guard<std::recursive_mutex> lck(latestFFTMtx);
        std::lock_guard<std::mutex> lck2(smoothingBufMtx);
        // return if widget is too small
        if (widgetSize.x < 100 * style::uiScale || widgetSize.y < 100 * style::uiScale) {
            return;
        }

        const int lastWaterfallHeight = waterfallHeight;
        const int lastWidth = dataWidth;

        if (waterfallVisible) {
            newFFTAreaHeight = clampSplitHeight(FFTAreaHeight);
            fftHeight = newFFTAreaHeight - 50 * style::uiScale;
            waterfallHeight = widgetSize.y - newFFTAreaHeight - 1;
        }
        else {
            fftHeight = widgetSize.y - (50.0f * style::uiScale);
        }
        dataWidth = widgetSize.x - (60.0f * style::uiScale);

        // A sidebar resize only changes the display width. Leave the raw history ring in place.
        if (waterfallVisible && (waterfallHeight != lastWaterfallHeight || !rawFFTs)) {
            // Raw FFT resize
            fftLines = std::min(fftLines, waterfallHeight);
            if (rawFFTs != NULL) {
                if (currentFFTLine != 0) {
                    float* tempWF = new float[currentFFTLine * rawFFTSize];
                    int moveCount = lastWaterfallHeight - currentFFTLine;
                    memcpy(tempWF, rawFFTs, currentFFTLine * rawFFTSize * sizeof(float));
                    memmove(rawFFTs, &rawFFTs[currentFFTLine * rawFFTSize], moveCount * rawFFTSize * sizeof(float));
                    memcpy(&rawFFTs[moveCount * rawFFTSize], tempWF, currentFFTLine * rawFFTSize * sizeof(float));
                    delete[] tempWF;
                }
                currentFFTLine = 0;
                rawFFTs = (float*)realloc(rawFFTs, waterfallHeight * rawFFTSize * sizeof(float));
            }
            else {
                rawFFTs = (float*)malloc(waterfallHeight * rawFFTSize * sizeof(float));
            }
            // ==============
        }

        if (lastWidth != dataWidth) {
            delete[] latestFFT;
            delete[] latestFFTHold;
            latestFFT = new float[dataWidth];
            latestFFTHold = new float[dataWidth];
            std::fill_n(latestFFTHold, dataWidth, -1000.0f);
            // Retain the last spectrum even when the receiver is stopped.
            if (rawFFTs && fftLines > 0) {
                int count = (viewBandwidth / wholeBandwidth) * rawFFTSize;
                int start = (rawFFTSize / 2.0) * (viewOffset / (wholeBandwidth / 2.0) + 1) - count / 2;
                doZoom(start, count, rawFFTSize, dataWidth, rawFFTs + currentFFTLine * rawFFTSize, latestFFT);
            }
            else {
                std::fill_n(latestFFT, dataWidth, -1000.0f);
            }
            if (fftSmoothing) {
                delete[] smoothingBuf;
                smoothingBuf = new float[dataWidth];
                std::copy_n(latestFFT, dataWidth, smoothingBuf);
            }
        }

        if (waterfallVisible) {
            delete[] waterfallFb;
            waterfallFb = new uint32_t[dataWidth * waterfallHeight];
            memset(waterfallFb, 0, dataWidth * waterfallHeight * sizeof(uint32_t));
        }

        maxHSteps = std::max<int>(2, dataWidth / (ImGui::CalcTextSize("000.000 MHz").x + 16 * style::uiScale));
        maxVSteps = std::max<int>(2, fftHeight / (ImGui::GetTextLineHeight() * 1.6f));

        range = findBestRange(viewBandwidth, maxHSteps);
        vRange = findBestRange(fftMax - fftMin, maxVSteps);

        updateWaterfallFb();
        onPositionChange();
    }

    void WaterFall::draw() {
        std::lock_guard<std::recursive_mutex> lck(buf_mtx);
        window = GetCurrentWindow();
        mouseInFFTResize = mouseInFreq = mouseInFFT = mouseInWaterfall = false;

        const ImVec2 origin = ImGui::GetWindowContentRegionMin();
        const ImVec2 end = ImGui::GetWindowContentRegionMax();
        if (end.x - origin.x < 100 * style::uiScale || end.y - origin.y < 100 * style::uiScale) { return; }
        widgetPos = ImVec2(origin.x + window->Pos.x, origin.y + window->Pos.y);
        widgetEndPos = ImVec2(end.x + window->Pos.x, end.y + window->Pos.y);
        widgetSize = ImVec2(end.x - origin.x, end.y - origin.y);

        if (selectedVFO == "" && vfos.size() > 0) {
            selectFirstVFO();
        }

        if (widgetSize.x != lastWidgetSize.x || widgetSize.y != lastWidgetSize.y) {
            lastWidgetSize = widgetSize;
            onResize();
        }
        else if (widgetPos.x != lastWidgetPos.x || widgetPos.y != lastWidgetPos.y) {
            onPositionChange();
        }
        lastWidgetPos = widgetPos;

        ImU32 bg = ImGui::ColorConvertFloat4ToU32(gui::themeManager.waterfallBg);
        window->DrawList->AddRectFilled(widgetPos, widgetEndPos, bg);

        if (!gui::mainWindow.lockWaterfallControls) {
            inputHandled = false;
            InputHandlerArgs args;
            args.fftRectMin = fftAreaMin;
            args.fftRectMax = fftAreaMax;
            args.freqScaleRectMin = freqAreaMin;
            args.freqScaleRectMax = freqAreaMax;
            args.waterfallRectMin = wfMin;
            args.waterfallRectMax = wfMax;
            args.lowFreq = lowerFreq;
            args.highFreq = upperFreq;
            args.freqToPixelRatio = (double)dataWidth / viewBandwidth;
            args.pixelToFreqRatio = viewBandwidth / (double)dataWidth;
            onInputProcess.emit(args);
            // After a band plan click, keep the held button from dragging the VFO off the frequency just set
            if (!inputHandled && bandPlanClick()) { bandplanClickHeld = true; }
            if (bandplanClickHeld) {
                if (ImGui::IsMouseDown(ImGuiMouseButton_Left)) { inputHandled = true; }
                else { bandplanClickHeld = false; }
            }
            if (!inputHandled) { processInputs(); }
        }

        updateAllVFOs(true);

        // A stopped source won't push a new frame to remap the trace after a pan or zoom.
        if (rawFFTs && fftLines && latestFFT && wholeBandwidth > 0 &&
            (traceOffset != viewOffset || traceSpan != viewBandwidth)) {
            std::lock_guard<std::recursive_mutex> lock(latestFFTMtx);
            const int count = (viewBandwidth / wholeBandwidth) * rawFFTSize;
            const int start = (viewOffset / wholeBandwidth + 0.5) * rawFFTSize - count / 2;
            doZoom(start, count, rawFFTSize, dataWidth, rawFFTs + currentFFTLine * rawFFTSize, latestFFT);
            if (fftSmoothing) { std::copy_n(latestFFT, dataWidth, smoothingBuf); }
            if (fftHold) { std::fill_n(latestFFTHold, dataWidth, -1000.0f); }
            traceOffset = viewOffset;
            traceSpan = viewBandwidth;
        }
        drawFFT();
        if (waterfallVisible) {
            drawWaterfall();
        }
        drawVFOs();
        if (bandplan != NULL && bandplanVisible) {
            drawBandPlan();
        }
        drawSignalMarkers();
        if (waterfallVisible) {
            FFTRedrawArgs wargs;
            wargs.min = wfMin;
            wargs.max = wfMax;
            wargs.lowFreq = lowerFreq;
            wargs.highFreq = upperFreq;
            wargs.freqToPixelRatio = (double)dataWidth / viewBandwidth;
            wargs.pixelToFreqRatio = viewBandwidth / (double)dataWidth;
            wargs.window = window;
            onWaterfallRedraw.emit(wargs);
        }
    }

    float* WaterFall::getFFTBuffer() {
        if (rawFFTs == NULL) { return NULL; }
        buf_mtx.lock();
        if (waterfallVisible) {
            currentFFTLine--;
            fftLines++;
            currentFFTLine = ((currentFFTLine + waterfallHeight) % waterfallHeight);
            fftLines = std::min<float>(fftLines, waterfallHeight);
            return &rawFFTs[currentFFTLine * rawFFTSize];
        }
        return rawFFTs;
    }

    void WaterFall::pushFFT() {
        if (rawFFTs == NULL) { return; }
        std::lock_guard<std::recursive_mutex> lck(latestFFTMtx);
        ++fftGeneration;
        traceOffset = viewOffset;
        traceSpan = viewBandwidth;
        double offsetRatio = viewOffset / (wholeBandwidth / 2.0);
        int drawDataSize = (viewBandwidth / wholeBandwidth) * rawFFTSize;
        int drawDataStart = (((double)rawFFTSize / 2.0) * (offsetRatio + 1)) - (drawDataSize / 2);

        if (waterfallVisible) {
            doZoom(drawDataStart, drawDataSize, rawFFTSize, dataWidth, &rawFFTs[currentFFTLine * rawFFTSize], latestFFT);
            memmove(&waterfallFb[dataWidth], waterfallFb, dataWidth * (waterfallHeight - 1) * sizeof(uint32_t));
            float pixel;
            float dataRange = waterfallMax - waterfallMin;
            for (int j = 0; j < dataWidth; j++) {
                pixel = (std::clamp<float>(latestFFT[j], waterfallMin, waterfallMax) - waterfallMin) / dataRange;
                int id = (int)(pixel * (WATERFALL_RESOLUTION - 1));
                waterfallFb[j] = waterfallPallet[id];
            }
            waterfallUpdate = true;
            waterfallLinesPushed++;
        }
        else {
            doZoom(drawDataStart, drawDataSize, rawFFTSize, dataWidth, rawFFTs, latestFFT);
            fftLines = 1;
        }

        // Apply smoothing if enabled
        if (fftSmoothing && latestFFT != NULL && smoothingBuf != NULL && fftLines != 0) {
            std::lock_guard<std::mutex> lck2(smoothingBufMtx);
            volk_32f_s32f_multiply_32f(latestFFT, latestFFT, fftSmoothingAlpha, dataWidth);
            volk_32f_s32f_multiply_32f(smoothingBuf, smoothingBuf, fftSmoothingBeta, dataWidth);
            volk_32f_x2_add_32f(smoothingBuf, latestFFT, smoothingBuf, dataWidth);
            memcpy(latestFFT, smoothingBuf, dataWidth * sizeof(float));
        }

        if (selectedVFO != "" && vfos.size() > 0) {
            float dummy;
            if (snrSmoothing) {
                float newSNR = 0.0f;
                calculateVFOSignalInfo(waterfallVisible ? &rawFFTs[currentFFTLine * rawFFTSize] : rawFFTs, vfos[selectedVFO], dummy, newSNR);
                selectedVFOSNR = (snrSmoothingBeta*selectedVFOSNR) + (snrSmoothingAlpha*newSNR);
            }
            else {
                calculateVFOSignalInfo(waterfallVisible ? &rawFFTs[currentFFTLine * rawFFTSize] : rawFFTs, vfos[selectedVFO], dummy, selectedVFOSNR);
            }
        }

        // If FFT hold is enabled, update it
        if (fftHold && latestFFT != NULL && latestFFTHold != NULL && fftLines != 0) {
            for (int i = 1; i < dataWidth; i++) {
                latestFFTHold[i] = std::max<float>(latestFFT[i], latestFFTHold[i] - fftHoldSpeed);
            }
        }

        buf_mtx.unlock();
    }

    void WaterFall::updatePallette(float colors[][3], int colorCount) {
        std::lock_guard<std::recursive_mutex> lck(buf_mtx);
        for (int i = 0; i < WATERFALL_RESOLUTION; i++) {
            int lowerId = floorf(((float)i / (float)WATERFALL_RESOLUTION) * colorCount);
            int upperId = ceilf(((float)i / (float)WATERFALL_RESOLUTION) * colorCount);
            lowerId = std::clamp<int>(lowerId, 0, colorCount - 1);
            upperId = std::clamp<int>(upperId, 0, colorCount - 1);
            float ratio = (((float)i / (float)WATERFALL_RESOLUTION) * colorCount) - lowerId;
            float r = (colors[lowerId][0] * (1.0 - ratio)) + (colors[upperId][0] * (ratio));
            float g = (colors[lowerId][1] * (1.0 - ratio)) + (colors[upperId][1] * (ratio));
            float b = (colors[lowerId][2] * (1.0 - ratio)) + (colors[upperId][2] * (ratio));
            waterfallPallet[i] = ((uint32_t)255 << 24) | ((uint32_t)b << 16) | ((uint32_t)g << 8) | (uint32_t)r;
        }
        updateWaterfallFb();
    }

    void WaterFall::updatePalletteFromArray(float* colors, int colorCount) {
        std::lock_guard<std::recursive_mutex> lck(buf_mtx);
        for (int i = 0; i < WATERFALL_RESOLUTION; i++) {
            int lowerId = floorf(((float)i / (float)WATERFALL_RESOLUTION) * colorCount);
            int upperId = ceilf(((float)i / (float)WATERFALL_RESOLUTION) * colorCount);
            lowerId = std::clamp<int>(lowerId, 0, colorCount - 1);
            upperId = std::clamp<int>(upperId, 0, colorCount - 1);
            float ratio = (((float)i / (float)WATERFALL_RESOLUTION) * colorCount) - lowerId;
            float r = (colors[(lowerId * 3) + 0] * (1.0 - ratio)) + (colors[(upperId * 3) + 0] * (ratio));
            float g = (colors[(lowerId * 3) + 1] * (1.0 - ratio)) + (colors[(upperId * 3) + 1] * (ratio));
            float b = (colors[(lowerId * 3) + 2] * (1.0 - ratio)) + (colors[(upperId * 3) + 2] * (ratio));
            waterfallPallet[i] = ((uint32_t)255 << 24) | ((uint32_t)b << 16) | ((uint32_t)g << 8) | (uint32_t)r;
        }
        updateWaterfallFb();
    }

    bool WaterFall::hasSpectrum() {
        std::lock_guard<std::recursive_mutex> lock(buf_mtx);
        return fftLines > 0;
    }

    void WaterFall::setSignalRange(float floor, float ceiling, bool refresh) {
        std::lock_guard<std::recursive_mutex> lock(buf_mtx);
        fftMin = waterfallMin = floor;
        fftMax = waterfallMax = ceiling;
        vRange = findBestRange(fftMax - fftMin, maxVSteps);
        if (refresh || _fullUpdate) { updateWaterfallFb(); }
    }

    void WaterFall::autoRange() {
        std::lock_guard<std::recursive_mutex> lock(buf_mtx);
        if (!fftLines) { return; }
        // Ignore isolated dips and leave space below the noise floor for band labels.
        std::vector<float> valid;
        for (int i = 0; i < dataWidth; ++i) {
            if (std::isfinite(latestFFT[i]) && latestFFT[i] >= -160) { valid.push_back(latestFFT[i]); }
        }
        if (valid.empty()) { return; }
        auto low = valid.begin() + valid.size()/10;
        std::nth_element(valid.begin(), low, valid.end());
        float peak = *std::max_element(valid.begin(), valid.end());
        float floor = std::clamp(std::floor(*low - std::max(10.0f, (peak - *low) * 0.4f)), -160.0f, -30.0f);
        float ceiling = std::clamp(std::ceil(peak + 6), floor + 30, 0.0f);
        setSignalRange(floor, ceiling, true);
    }

    void WaterFall::setCenterFrequency(double freq) {
        centerFreq = freq;
        lowerFreq = (centerFreq + viewOffset) - (viewBandwidth / 2.0);
        upperFreq = (centerFreq + viewOffset) + (viewBandwidth / 2.0);
        updateAllVFOs();
    }

    double WaterFall::getCenterFrequency() {
        return centerFreq;
    }

    void WaterFall::setBandwidth(double bandWidth) {
        double currentRatio = viewBandwidth / wholeBandwidth;
        wholeBandwidth = bandWidth;
        setViewBandwidth(bandWidth * currentRatio);
        for (auto const& [name, vfo] : vfos) {
            if (vfo->lowerOffset < -(bandWidth / 2)) {
                vfo->setCenterOffset(-(bandWidth / 2));
            }
            if (vfo->upperOffset > (bandWidth / 2)) {
                vfo->setCenterOffset(bandWidth / 2);
            }
        }
        updateAllVFOs();
    }

    double WaterFall::getBandwidth() {
        return wholeBandwidth;
    }

    void WaterFall::setViewBandwidth(double bandWidth) {
        std::lock_guard<std::recursive_mutex> lck(buf_mtx);
        if (bandWidth == viewBandwidth) {
            return;
        }
        if (abs(viewOffset) + (bandWidth / 2.0) > wholeBandwidth / 2.0) {
            if (viewOffset < 0) {
                viewOffset = (bandWidth / 2.0) - (wholeBandwidth / 2.0);
            }
            else {
                viewOffset = (wholeBandwidth / 2.0) - (bandWidth / 2.0);
            }
        }
        viewBandwidth = bandWidth;
        lowerFreq = (centerFreq + viewOffset) - (viewBandwidth / 2.0);
        upperFreq = (centerFreq + viewOffset) + (viewBandwidth / 2.0);
        range = findBestRange(bandWidth, maxHSteps);
        if (_fullUpdate) { updateWaterfallFb(); };
        updateAllVFOs();
    }

    double WaterFall::getViewBandwidth() {
        return viewBandwidth;
    }

    void WaterFall::setViewOffset(double offset) {
        std::lock_guard<std::recursive_mutex> lck(buf_mtx);
        if (offset == viewOffset) {
            return;
        }
        if (offset - (viewBandwidth / 2.0) < -(wholeBandwidth / 2.0)) {
            offset = (viewBandwidth / 2.0) - (wholeBandwidth / 2.0);
        }
        if (offset + (viewBandwidth / 2.0) > (wholeBandwidth / 2.0)) {
            offset = (wholeBandwidth / 2.0) - (viewBandwidth / 2.0);
        }
        viewOffset = offset;
        lowerFreq = (centerFreq + viewOffset) - (viewBandwidth / 2.0);
        upperFreq = (centerFreq + viewOffset) + (viewBandwidth / 2.0);
        if (_fullUpdate) { updateWaterfallFb(); };
        updateAllVFOs();
    }

    double WaterFall::getViewOffset() {
        return viewOffset;
    }

    void WaterFall::setFFTMin(float min) {
        fftMin = min;
        vRange = findBestRange(fftMax - fftMin, maxVSteps);
    }

    float WaterFall::getFFTMin() {
        return fftMin;
    }

    void WaterFall::setFFTMax(float max) {
        fftMax = max;
        vRange = findBestRange(fftMax - fftMin, maxVSteps);
    }

    float WaterFall::getFFTMax() {
        return fftMax;
    }

    void WaterFall::setFullWaterfallUpdate(bool fullUpdate) {
        std::lock_guard<std::recursive_mutex> lck(buf_mtx);
        _fullUpdate = fullUpdate;
    }

    void WaterFall::setWaterfallMin(float min) {
        std::lock_guard<std::recursive_mutex> lck(buf_mtx);
        if (min == waterfallMin) {
            return;
        }
        waterfallMin = min;
        if (_fullUpdate) { updateWaterfallFb(); };
    }

    float WaterFall::getWaterfallMin() {
        return waterfallMin;
    }

    void WaterFall::setWaterfallMax(float max) {
        std::lock_guard<std::recursive_mutex> lck(buf_mtx);
        if (max == waterfallMax) {
            return;
        }
        waterfallMax = max;
        if (_fullUpdate) { updateWaterfallFb(); };
    }

    float WaterFall::getWaterfallMax() {
        return waterfallMax;
    }

    void WaterFall::updateAllVFOs(bool checkRedrawRequired) {
        for (auto const& [name, vfo] : vfos) {
            if (checkRedrawRequired && !vfo->redrawRequired) { continue; }
            vfo->updateDrawingVars(viewBandwidth, dataWidth, viewOffset, widgetPos, fftHeight);
            vfo->wfRectMin = ImVec2(vfo->rectMin.x, wfMin.y);
            vfo->wfRectMax = ImVec2(vfo->rectMax.x, wfMax.y);
            vfo->wfLineMin = ImVec2(vfo->lineMin.x, wfMin.y - 1);
            vfo->wfLineMax = ImVec2(vfo->lineMax.x, wfMax.y - 1);
            vfo->wfLbwSelMin = ImVec2(vfo->wfRectMin.x - 2, vfo->wfRectMin.y);
            vfo->wfLbwSelMax = ImVec2(vfo->wfRectMin.x + 2, vfo->wfRectMax.y);
            vfo->wfRbwSelMin = ImVec2(vfo->wfRectMax.x - 2, vfo->wfRectMin.y);
            vfo->wfRbwSelMax = ImVec2(vfo->wfRectMax.x + 2, vfo->wfRectMax.y);
            vfo->redrawRequired = false;
        }
    }

    void WaterFall::setRawFFTSize(int size) {
        std::lock_guard<std::recursive_mutex> lck(buf_mtx);
        rawFFTSize = size;
        int wfSize = std::max<int>(1, waterfallHeight);
        if (rawFFTs != NULL) {
            rawFFTs = (float*)realloc(rawFFTs, rawFFTSize * wfSize * sizeof(float));
        }
        else {
            rawFFTs = (float*)malloc(rawFFTSize * wfSize * sizeof(float));
        }
        fftLines = 0;
        markerSpectrum.clear();
        markers.clear();
        memset(rawFFTs, 0, rawFFTSize * waterfallHeight * sizeof(float));
        updateWaterfallFb();
    }

    void WaterFall::setBandPlanPos(int pos) {
        bandPlanPos = pos;
    }

    void WaterFall::setFFTHold(bool hold) {
        fftHold = hold;
        if (fftHold && latestFFTHold) {
            for (int i = 0; i < dataWidth; i++) {
                latestFFTHold[i] = -1000.0;
            }
        }
    }

    void WaterFall::setFFTHoldSpeed(float speed) {
        fftHoldSpeed = speed;
    }

    void WaterFall::setFFTSmoothing(bool enabled) {
        std::lock_guard<std::recursive_mutex> fftLock(latestFFTMtx);
        std::lock_guard<std::mutex> lck(smoothingBufMtx);
        fftSmoothing = enabled;

        // Free buffer if not null
        if (smoothingBuf) {delete[] smoothingBuf; }

        // If disabled, stop here
        if (!enabled) {
            smoothingBuf = NULL;
            return;
        }

        // Allocate and copy existing FFT into it
        smoothingBuf = new float[dataWidth];
        if (latestFFT) {
            memcpy(smoothingBuf, latestFFT, dataWidth * sizeof(float));
        }
        else {
            memset(smoothingBuf, 0, dataWidth * sizeof(float));
        }
    }

    void WaterFall::setFFTSmoothingSpeed(float speed) {
        std::lock_guard<std::mutex> lck(smoothingBufMtx);
        fftSmoothingAlpha = speed;
        fftSmoothingBeta = 1.0f - speed;
    }

    void WaterFall::setSNRSmoothing(bool enabled) {
        snrSmoothing = enabled;
    }

    void WaterFall::setSNRSmoothingSpeed(float speed) {
        snrSmoothingAlpha = speed;
        snrSmoothingBeta = 1.0f - speed;
    }

    float* WaterFall::acquireLatestFFT(int& width) {
        latestFFTMtx.lock();
        if (!latestFFT) {
            latestFFTMtx.unlock();
            return NULL;
        }
        width = dataWidth;
        return latestFFT;
    }

    void WaterFall::releaseLatestFFT() {
        latestFFTMtx.unlock();
    }

    void WaterfallVFO::setOffset(double offset) {
        generalOffset = offset;
        if (reference == REF_CENTER) {
            centerOffset = offset;
            lowerOffset = offset - (bandwidth / 2.0);
            upperOffset = offset + (bandwidth / 2.0);
        }
        else if (reference == REF_LOWER) {
            lowerOffset = offset;
            centerOffset = offset + (bandwidth / 2.0);
            upperOffset = offset + bandwidth;
        }
        else if (reference == REF_UPPER) {
            upperOffset = offset;
            centerOffset = offset - (bandwidth / 2.0);
            lowerOffset = offset - bandwidth;
        }
        centerOffsetChanged = true;
        upperOffsetChanged = true;
        lowerOffsetChanged = true;
        redrawRequired = true;
    }

    void WaterfallVFO::setCenterOffset(double offset) {
        if (reference == REF_CENTER) {
            generalOffset = offset;
        }
        else if (reference == REF_LOWER) {
            generalOffset = offset - (bandwidth / 2.0);
        }
        else if (reference == REF_UPPER) {
            generalOffset = offset + (bandwidth / 2.0);
        }
        centerOffset = offset;
        lowerOffset = offset - (bandwidth / 2.0);
        upperOffset = offset + (bandwidth / 2.0);
        centerOffsetChanged = true;
        upperOffsetChanged = true;
        lowerOffsetChanged = true;
        redrawRequired = true;
    }

    void WaterfallVFO::setBandwidth(double bw) {
        if (bandwidth == bw || bw < 0) {
            return;
        }
        bandwidth = bw;
        if (reference == REF_CENTER) {
            lowerOffset = centerOffset - (bandwidth / 2.0);
            upperOffset = centerOffset + (bandwidth / 2.0);
        }
        else if (reference == REF_LOWER) {
            centerOffset = lowerOffset + (bandwidth / 2.0);
            upperOffset = lowerOffset + bandwidth;
            centerOffsetChanged = true;
        }
        else if (reference == REF_UPPER) {
            centerOffset = upperOffset - (bandwidth / 2.0);
            lowerOffset = upperOffset - bandwidth;
            centerOffsetChanged = true;
        }
        bandwidthChanged = true;
        redrawRequired = true;
    }

    void WaterfallVFO::setReference(int ref) {
        if (reference == ref || ref < 0 || ref >= _REF_COUNT) {
            return;
        }
        reference = ref;
        setOffset(generalOffset);
    }

    void WaterfallVFO::setNotchOffset(double offset) {
        notchOffset = offset;
        redrawRequired = true;
    }

    void WaterfallVFO::setNotchVisible(bool visible) {
        notchVisible = visible;
        redrawRequired = true;
    }

    void WaterfallVFO::updateDrawingVars(double viewBandwidth, float dataWidth, double viewOffset, ImVec2 widgetPos, int fftHeight) {
        int center = roundf((((centerOffset - viewOffset) / (viewBandwidth / 2.0)) + 1.0) * ((double)dataWidth / 2.0));
        int left = roundf((((lowerOffset - viewOffset) / (viewBandwidth / 2.0)) + 1.0) * ((double)dataWidth / 2.0));
        int right = roundf((((upperOffset - viewOffset) / (viewBandwidth / 2.0)) + 1.0) * ((double)dataWidth / 2.0));
        int notch = roundf((((notchOffset + centerOffset - viewOffset) / (viewBandwidth / 2.0)) + 1.0) * ((double)dataWidth / 2.0));

        // Check weather the line is visible
        if (left >= 0 && left < dataWidth && reference == REF_LOWER) {
            lineVisible = true;
        }
        else if (center >= 0 && center < dataWidth && reference == REF_CENTER) {
            lineVisible = true;
        }
        else if (right >= 0 && right < dataWidth && reference == REF_UPPER) {
            lineVisible = true;
        }
        else {
            lineVisible = false;
        }

        // Calculate the position of the line
        if (reference == REF_LOWER) {
            lineMin = ImVec2(gui::waterfall.fftAreaMin.x + left, gui::waterfall.fftAreaMin.y);
            lineMax = ImVec2(gui::waterfall.fftAreaMin.x + left, gui::waterfall.fftAreaMax.y - 1);
        }
        else if (reference == REF_CENTER) {
            lineMin = ImVec2(gui::waterfall.fftAreaMin.x + center, gui::waterfall.fftAreaMin.y);
            lineMax = ImVec2(gui::waterfall.fftAreaMin.x + center, gui::waterfall.fftAreaMax.y - 1);
        }
        else if (reference == REF_UPPER) {
            lineMin = ImVec2(gui::waterfall.fftAreaMin.x + right, gui::waterfall.fftAreaMin.y);
            lineMax = ImVec2(gui::waterfall.fftAreaMin.x + right, gui::waterfall.fftAreaMax.y - 1);
        }

        int _left = left;
        int _right = right;
        left = std::clamp<int>(left, 0, dataWidth - 1);
        right = std::clamp<int>(right, 0, dataWidth - 1);
        leftClamped = (left != _left);
        rightClamped = (right != _right);

        rectMin = ImVec2(gui::waterfall.fftAreaMin.x + left, gui::waterfall.fftAreaMin.y + 1);
        rectMax = ImVec2(gui::waterfall.fftAreaMin.x + right + 1, gui::waterfall.fftAreaMax.y);

        float gripSize = 2.0f * style::uiScale;
        lbwSelMin = ImVec2(rectMin.x - gripSize, rectMin.y);
        lbwSelMax = ImVec2(rectMin.x + gripSize, rectMax.y);
        rbwSelMin = ImVec2(rectMax.x - gripSize, rectMin.y);
        rbwSelMax = ImVec2(rectMax.x + gripSize, rectMax.y);

        notchMin = ImVec2(gui::waterfall.fftAreaMin.x + notch - gripSize, gui::waterfall.fftAreaMin.y);
        notchMax = ImVec2(gui::waterfall.fftAreaMin.x + notch + gripSize, gui::waterfall.fftAreaMax.y - 1);
    }

    void WaterfallVFO::draw(ImGuiWindow* window, bool selected) {
        const float s = style::uiScale;
        const ImU32 marker = GetColorU32(selected ? ImGuiCol_PlotLinesHovered : ImGuiCol_PlotHistogram);
        window->DrawList->AddRectFilled(rectMin, rectMax, color);
        if (rectMax.x - rectMin.x >= 10 * s) {
            const ImU32 edge = GetColorU32(ImGuiCol_Text, selected ? 0.35f : 0.18f);
            if (!leftClamped) { window->DrawList->AddLine(rectMin, ImVec2(rectMin.x, rectMax.y), edge, s); }
            if (!rightClamped) { window->DrawList->AddLine(ImVec2(rectMax.x, rectMin.y), rectMax, edge, s); }
        }
        if (lineVisible) {
            window->DrawList->AddLine(lineMin, lineMax, marker, selected ? 1.5f * s : s);
            if (selected) {
                // Anchor the selection to the ruler rather than a band or decoder label.
                window->DrawList->AddTriangleFilled(ImVec2(lineMax.x, lineMax.y + 1),
                                                    ImVec2(lineMax.x + 5 * s, lineMax.y + 1 + 6 * s),
                                                    ImVec2(lineMax.x - 5 * s, lineMax.y + 1 + 6 * s), marker);
            }
        }

        if (notchVisible) {
            window->DrawList->AddRectFilled(notchMin, notchMax, GetColorU32(ImGuiCol_PlotLinesHovered, 0.5f));
        }

        if (!gui::mainWindow.lockWaterfallControls && !gui::waterfall.inputHandled) {
            ImVec2 mousePos = ImGui::GetMousePos();
            if (rectMax.x - rectMin.x < 10) { return; }
            if (reference != REF_LOWER && !bandwidthLocked && !leftClamped) {
                if (IS_IN_AREA(mousePos, lbwSelMin, lbwSelMax)) { ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW); }
                else if (IS_IN_AREA(mousePos, wfLbwSelMin, wfLbwSelMax)) {
                    ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
                }
            }
            if (reference != REF_UPPER && !bandwidthLocked && !rightClamped) {
                if (IS_IN_AREA(mousePos, rbwSelMin, rbwSelMax)) { ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW); }
                else if (IS_IN_AREA(mousePos, wfRbwSelMin, wfRbwSelMax)) {
                    ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
                }
            }
        }
    };

    void WaterFall::showWaterfall() {
        std::lock_guard<std::recursive_mutex> lck(buf_mtx);
        if (waterfallVisible) { return; }
        waterfallVisible = true;
        onResize();
    }

    void WaterFall::hideWaterfall() {
        std::lock_guard<std::recursive_mutex> lck(buf_mtx);
        if (!waterfallVisible) { return; }
        // Spectrum-only mode writes to the first row instead of the history ring.
        if (rawFFTs && fftLines && currentFFTLine) {
            std::copy_n(rawFFTs + currentFFTLine * rawFFTSize, rawFFTSize, rawFFTs);
        }
        currentFFTLine = 0;
        fftLines = std::min(fftLines, 1);
        waterfallVisible = false;
        onResize();
    }

    void WaterFall::setFFTHeight(int height) {
        FFTAreaHeight = height;
        newFFTAreaHeight = height;
        buf_mtx.lock();
        onResize();
        buf_mtx.unlock();
    }

    int WaterFall::getFFTHeight() {
        return FFTAreaHeight;
    }

    void WaterFall::showBandplan() {
        bandplanVisible = true;
    }

    void WaterFall::hideBandplan() {
        bandplanVisible = false;
    }

    void WaterfallVFO::setSnapInterval(double interval) {
        snapInterval = interval;
    }
};
