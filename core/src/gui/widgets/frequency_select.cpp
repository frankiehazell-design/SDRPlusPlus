#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <gui/widgets/frequency_select.h>
#include <gui/style.h>
#include <gui/gui.h>
#include <backend.h>
#include <utils/hrfreq.h>
#include <algorithm>
#include <cmath>

void FrequencySelect::init() {
    setFrequency(0);
}

void FrequencySelect::draw(float width) {
    ImFont* font = style::bigFont;
    const float scale = style::uiScale;
    const float digit = font->GetCharAdvance('0');
    const float point = font->GetCharAdvance('.');
    const float ratio = std::min(1.0f, width / (12 * digit + 3 * point));
    const float height = font->FontSize * ratio;
    const ImVec2 start = ImGui::GetCursorScreenPos();
    const auto left = [&](int i) { return start.x + (i * digit + (i / 3) * point) * ratio; };
    ImGui::InvisibleButton("##frequency", ImVec2(width, 42 * scale));
    auto& io = ImGui::GetIO();
    const bool hovered = ImGui::IsItemHovered() && !gui::mainWindow.lockWaterfallControls;
    const bool keyboard = hovered && !io.WantTextInput;
    digitHovered = false;
    ImDrawList* draw = ImGui::GetWindowDrawList();
    if (keyboard) {
        const bool shortcut = io.ConfigMacOSXBehaviors ? io.KeySuper : io.KeyCtrl;
        if ((shortcut && ImGui::IsKeyPressed(ImGuiKey_C)) || (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_Insert))) {
            ImGui::SetClipboardText(hrfreq::toString(frequency).c_str());
        }
        if ((shortcut && ImGui::IsKeyPressed(ImGuiKey_V)) || (io.KeyShift && ImGui::IsKeyPressed(ImGuiKey_Insert))) {
            const char* clip = ImGui::GetClipboardText();
            double hz;
            if (clip && hrfreq::fromString(clip, hz) && std::abs(hz) <= 999999999999.0) {
                setFrequency(std::llround(std::abs(hz)));
                frequencyChanged = true;
            }
        }
    }

    bool leading = true;
    uint64_t place = 100000000000ULL;
    const float mid = start.y + 21 * scale;
    for (int i = 0; i < 12; ++i, place /= 10) {
        float x = left(i);
        float right = x + digit * ratio;
        const bool active = hovered && io.MousePos.x >= x && io.MousePos.x < right;
        if (active) {
            digitHovered = true;
            const bool up = io.MousePos.y < mid;
            const float edge = mid + (up ? -20 : 20) * scale;
            ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
            draw->AddRectFilled(ImVec2(x, mid - 20 * scale), ImVec2(right, mid + 20 * scale),
                                ImGui::GetColorU32(ImGuiCol_CheckMark, 0.15f), 3 * scale);
            draw->AddLine(ImVec2(x, edge), ImVec2(right, edge), ImGui::GetColorU32(ImGuiCol_CheckMark), 2 * scale);

            int steps = (int)io.MouseWheel;
            if (ImGui::IsMouseClicked(ImGuiMouseButton_Left)) { steps += up ? 1 : -1; }
            if (keyboard && ImGui::IsKeyPressed(ImGuiKey_UpArrow)) { ++steps; }
            if (keyboard && ImGui::IsKeyPressed(ImGuiKey_DownArrow)) { --steps; }
            if (steps) {
                setFrequency((int64_t)frequency + steps * (int64_t)place);
                frequencyChanged = true;
            }
            if (ImGui::IsMouseClicked(ImGuiMouseButton_Right) ||
                (keyboard && (ImGui::IsKeyPressed(ImGuiKey_Delete) || ImGui::IsKeyPressed(ImGuiKey_Enter) || ImGui::IsKeyPressed(ImGuiKey_KeypadEnter)))) {
                setFrequency(frequency / (place * 10) * (place * 10));
                frequencyChanged = true;
            }

            if (keyboard && !io.KeyCtrl && !io.KeySuper) {
                int next = i;
                for (ImWchar c : io.InputQueueCharacters) {
                    if (next < 12 && c >= '0' && c <= '9') {
                        digits[next++] = c - '0';
                        frequencyChanged = true;
                    }
                }
                if (next != i) {
                    int64_t value = 0;
                    for (int d : digits) { value = value * 10 + d; }
                    setFrequency(value);
                }
                if (ImGui::IsKeyPressed(ImGuiKey_LeftArrow) || ImGui::IsKeyPressed(ImGuiKey_Backspace)) { --next; }
                if (ImGui::IsKeyPressed(ImGuiKey_RightArrow)) { ++next; }
                next = std::clamp(next, 0, 11);
                if (next != i) { backend::setMouseScreenPos(left(next) + digit * ratio * 0.5f, io.MousePos.y); }
            }
        }

        leading = leading && !digits[i] && i != 11;
        const char text[] = { (char)('0' + digits[i]), 0 };
        const ImVec2 pos(x, mid - height / 2);
        draw->AddText(font, height, pos, ImGui::GetColorU32(ImGuiCol_Text, leading && !active ? 0.36f : 1.0f), text);
        if (i % 3 == 2 && i < 11) {
            draw->AddText(font, height, ImVec2(right, pos.y), ImGui::GetColorU32(ImGuiCol_CheckMark, leading ? 0.45f : 1.0f), ".");
        }
    }
}

void FrequencySelect::setFrequency(int64_t freq) {
    frequency = std::clamp<int64_t>(freq, 0, 999999999999LL);
    if (limitFreq) { frequency = std::clamp(frequency, minFreq, maxFreq); }
    uint64_t value = frequency;
    for (int i = 11; i >= 0; --i) {
        digits[i] = value % 10;
        value /= 10;
    }
}
