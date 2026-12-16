#include <gui/widgets/menu.h>
#include <gui/style.h>
#include <core.h>
#include <imgui/imgui.h>
#include <imgui/imgui_internal.h>
#include <algorithm>
#include <string_view>

namespace {
    const char* panelLabel(const std::string& name) {
        return name == "Sinks" ? "Audio output" : name.c_str();
    }

    std::string_view moduleType(const std::string& name) {
        auto it = core::moduleManager.instances.find(name);
        return it == core::moduleManager.instances.end() ? "" : it->second.module.info->name;
    }

    bool matches(const std::string& name, const char* query) {
        return ImStristr(panelLabel(name), nullptr, query, nullptr)
            || ImStristr(name.c_str(), nullptr, query, nullptr)
            || ImStristr(moduleType(name).data(), nullptr, query, nullptr);
    }

    // Keep the switch separate from the expansion and drag target.
    bool moduleSwitch(ModuleManager::Instance& module, const char* label, ImVec2 size) {
        const float s = style::uiScale;
        ImVec2 pos = ImGui::GetCursorScreenPos();
        bool clicked = ImGui::InvisibleButton("##enable", size);
        if (clicked) {
            module.isEnabled() ? module.disable() : module.enable();
        }
        const bool enabled = module.isEnabled();
        bool hovered = ImGui::IsItemHovered();
        if (hovered) {
            ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
            ImGui::SetTooltip("%s %s", enabled ? "Disable" : "Enable", label);
        }

        if (!ImGui::IsItemVisible()) { return clicked; }
        ImDrawList* draw = ImGui::GetWindowDrawList();
        float x = pos.x + size.x * 0.5f;
        float y = pos.y + size.y * 0.5f;
        auto track = enabled ? ImGui::GetColorU32(ImGuiCol_CheckMark) : ImGui::GetColorU32(ImGuiCol_TextDisabled, 0.5f);
        draw->AddRectFilled(ImVec2(x - 15*s, y - 8*s), ImVec2(x + 15*s, y + 8*s), track, 8*s);
        draw->AddCircleFilled(ImVec2(x + (enabled ? 7 : -7)*s, y), (hovered ? 6 : 5)*s, ImGui::GetColorU32(enabled ? ImGuiCol_WindowBg : ImGuiCol_Text));
        return clicked;
    }

    void drawPanelHeader(const char* label, ImVec2 pos, ImVec2 size, bool open, bool hovered, bool focused, float switchWidth) {
        const float s = style::uiScale;
        auto draw = ImGui::GetWindowDrawList();
        ImVec2 end(pos.x + size.x + switchWidth, pos.y + size.y);
        draw->AddRectFilled(pos, end, ImGui::GetColorU32(hovered ? ImGuiCol_HeaderHovered : ImGuiCol_Header), 5*s);
        if (focused) {
            draw->AddRect(pos, end, ImGui::GetColorU32(ImGuiCol_CheckMark), 5*s, 0, s);
        }

        const float x = pos.x + 14*s;
        const float y = pos.y + size.y * 0.5f;
        ImU32 color = ImGui::GetColorU32(open ? ImGuiCol_CheckMark : ImGuiCol_TextDisabled);
        if (open) {
            draw->AddLine(ImVec2(x - 4*s, y - 2*s), ImVec2(x, y + 2*s), color, 2*s);
            draw->AddLine(ImVec2(x, y + 2*s), ImVec2(x + 4*s, y - 2*s), color, 2*s);
        }
        else {
            draw->AddLine(ImVec2(x - 2*s, y - 4*s), ImVec2(x + 2*s, y), color, 2*s);
            draw->AddLine(ImVec2(x + 2*s, y), ImVec2(x - 2*s, y + 4*s), color, 2*s);
        }

        const float right = pos.x + size.x - 6*s;
        ImGui::RenderTextEllipsis(draw, ImVec2(pos.x + 28*s, y - ImGui::GetTextLineHeight() * 0.5f),
                                  ImVec2(right, end.y), right, right, label, nullptr, nullptr);
    }
}

Menu::Menu() = default;

void Menu::registerEntry(std::string name, void (*drawHandler)(void* ctx), void* ctx, ModuleManager::Instance* inst) {
    items[name] = { drawHandler, ctx, inst };
    if (std::none_of(order.begin(), order.end(), [&](const auto& opt) { return opt.name == name; })) {
        order.push_back({ name, name == "Source" || name == "Radio" || name == "Display" });
    }
}

void Menu::removeEntry(std::string name) {
    items.erase(name);
}

Menu::Section Menu::sectionFor(const std::string& name) {
    if (name == "Source" || name == "Sinks" || name == "Signal details") { return Radio; }
    if (name == "Band Plan" || name == "Display" || name == "Theme" || name == "VFO Color" || name == "Module Manager") {
        return Settings;
    }
    // Instance names are editable. A second receiver belongs with the other radios.
    auto type = moduleType(name);
    if (type == "radio" || type == "frequency_manager" || type == "recorder") { return Radio; }
    return Tools;
}

void Menu::focusPanel(const std::string& name) {
    if (!hasEntry(name)) { return; }
    // An asynchronous identification expands after the scroll position was
    // calculated. Keep its actions visible even on a short receiver window.
    if (name == "Signal details") {
        auto item = std::find_if(order.begin(), order.end(), [&](const auto& o) { return o.name == name; });
        if (item != order.end()) { std::rotate(order.begin(), item, item + 1); }
    }
    requestedPanel = name;
    section = sectionFor(name);
    search[0] = '\0';
}

bool Menu::drawNavigation() {
    const float s = style::uiScale;
    const char* tabs[] = { "Radio", "Tools", "Settings" };
    const float tabWidth = ImGui::GetContentRegionAvail().x / IM_ARRAYSIZE(tabs);
    for (int i = 0; i < IM_ARRAYSIZE(tabs); i++) {
        if (i) { ImGui::SameLine(0, 0); }
        bool active = section == i && !search[0];
        ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetColorU32(ImGuiCol_CheckMark, active ? 0.12f : 0.0f));
        ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetColorU32(active ? ImGuiCol_CheckMark : ImGuiCol_Text));
        if (ImGui::Button(tabs[i], ImVec2(tabWidth, 32*s))) {
            section = static_cast<Section>(i);
            search[0] = '\0';
        }
        ImGui::PopStyleColor(2);
        if (active) {
            ImVec2 lo = ImGui::GetItemRectMin(), hi = ImGui::GetItemRectMax();
            ImGui::GetWindowDrawList()->AddRectFilled(ImVec2(lo.x, hi.y - 2*s), hi, ImGui::GetColorU32(ImGuiCol_CheckMark));
        }
    }

    if (ImGui::GetIO().KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_F, false) && !ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopup)) {
        ImGui::SetKeyboardFocusHere();
    }
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(27*s, 7*s));
    const float clearWidth = ImGui::GetFrameHeight();
    const float width = ImGui::GetContentRegionAvail().x;
    const bool hadQuery = search[0] != '\0';
    const bool escape = ImGui::GetActiveID() == ImGui::GetID("##panel_search") && ImGui::IsKeyPressed(ImGuiKey_Escape, false);
    ImGui::SetNextItemWidth(hadQuery ? width - clearWidth - ImGui::GetStyle().ItemSpacing.x : width);
    bool edited = ImGui::InputTextWithHint("##panel_search", "Search all panels", search, sizeof(search), ImGuiInputTextFlags_AutoSelectAll);
    ImGui::PopStyleVar();

    auto draw = ImGui::GetWindowDrawList();
    ImVec2 pos = ImGui::GetItemRectMin();
    ImVec2 lens(pos.x + 13*s, pos.y + clearWidth * 0.5f - s);
    ImU32 muted = ImGui::GetColorU32(ImGuiCol_TextDisabled);
    // ImGui's single-line editor scrolls long queries into the left padding.
    if (!ImGui::IsItemActive() || ImGui::CalcTextSize(search).x < ImGui::GetItemRectSize().x - 54*s) {
        draw->AddCircle(lens, 5*s, muted, 16, 1.5f*s);
        draw->AddLine(ImVec2(lens.x + 3*s, lens.y + 3*s), ImVec2(lens.x + 7*s, lens.y + 7*s), muted, 1.5f*s);
    }
    if (!hadQuery && !search[0] && !ImGui::IsItemActive() && width > 208*s) {
        draw->AddText(ImVec2(pos.x + width - ImGui::CalcTextSize("Ctrl+F").x - 9*s, pos.y + 7*s), muted, "Ctrl+F");
    }
    if (hadQuery) {
        ImGui::SameLine();
        if (ImGui::Button("\xC3\x97##clear_search", ImVec2(clearWidth, clearWidth))) {
            search[0] = '\0';
        }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Clear search"); }
    }
    if (escape) { search[0] = '\0'; }
    return edited;
}

bool Menu::draw(bool /*updateStates*/) {
    // The order vector owns expansion state, including panels hidden by a filter.
    bool changed = false;
    bool edited = drawNavigation();
    const float s = style::uiScale;
    const char* lists[] = { "##radio_panels", "##tool_panels", "##settings_panels" };
    if (!ImGui::BeginChild(search[0] ? "##search_results" : lists[section])) {
        ImGui::EndChild();
        return false;
    }
    std::string focus;
    focus.swap(requestedPanel);
    if (edited && search[0]) { ImGui::SetScrollY(0); }

    // Callbacks can create/delete modules. Snapshot indices, then look up each
    // callback just before use, without retaining references across calls.
    std::vector<size_t> visible;
    for (size_t i = 0; i < order.size(); i++) {
        const auto& name = order[i].name;
        if (!hasEntry(name)) { continue; }
        if (search[0] ? matches(name, search) : sectionFor(name) == section) {
            visible.push_back(i);
        }
    }

    if (visible.empty()) {
        ImGui::Spacing();
        ImGui::TextDisabled("%s", search[0] ? "No matching panels" : "No panels available");
        if (search[0] && ImGui::Button("Clear search")) { search[0] = '\0'; }
    }

    int dragFrom = -1, dragTo = -1;
    for (size_t row = 0; row < visible.size(); row++) {
        auto& opt = order[visible[row]];
        auto it = items.find(opt.name);
        if (it == items.end()) { continue; }
        auto item = it->second;
        ImGui::PushID(opt.name.c_str());
        const char* label = panelLabel(opt.name);
        float switchWidth = item.inst ? 46*s : 0;
        ImVec2 pos = ImGui::GetCursorScreenPos();
        ImVec2 size(std::max<float>(1.0f, ImGui::GetContentRegionAvail().x - switchWidth), 32*s);
        if (ImGui::InvisibleButton("##expand", size)) {
            opt.open = !opt.open;
            changed = true;
        }
        if (opt.name == focus) {
            if (!opt.open) { opt.open = changed = true; }
            ImGui::SetScrollHereY(0.0f);
        }
        bool hovered = ImGui::IsItemHovered();
        if (hovered) {
            ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
            if (GImGui->HoveredIdTimer > 0.6f) {
                ImGui::SetTooltip("%s %s%s", opt.open ? "Collapse" : "Expand", label, locked ? "" : "\nDrag to reorder");
            }
        }
        if (ImGui::IsItemVisible()) {
            drawPanelHeader(label, pos, size, opt.open, hovered, ImGui::IsItemFocused() && !GImGui->NavDisableHighlight, switchWidth);
        }

        if (!locked && ImGui::BeginDragDropSource(ImGuiDragDropFlags_SourceAutoExpirePayload)) {
            ImGui::SetDragDropPayload("SDRPP_PANEL", opt.name.c_str(), opt.name.size() + 1);
            ImGui::TextUnformatted(label);
            ImGui::EndDragDropSource();
        }
        if (!locked && ImGui::BeginDragDropTarget()) {
            if (auto payload = ImGui::AcceptDragDropPayload("SDRPP_PANEL", ImGuiDragDropFlags_AcceptPeekOnly)) {
                bool after = ImGui::GetMousePos().y > pos.y + size.y * 0.5f;
                float y = pos.y + (after ? size.y : 0);
                ImGui::GetWindowDrawList()->AddLine(ImVec2(pos.x, y), ImVec2(pos.x + size.x + switchWidth, y),
                                                    ImGui::GetColorU32(ImGuiCol_CheckMark), 2*s);
                if (payload->IsDelivery()) {
                    auto src = std::find_if(visible.begin(), visible.end(), [&](size_t i) {
                        return order[i].name == static_cast<const char*>(payload->Data);
                    });
                    if (src != visible.end()) {
                        dragFrom = static_cast<int>(src - visible.begin());
                        dragTo = static_cast<int>(row) + (after ? 1 : 0);
                        if (dragFrom < dragTo) { dragTo--; }
                    }
                }
            }
            ImGui::EndDragDropTarget();
        }

        if (item.inst) {
            ImGui::SameLine(0, 0);
            if (moduleSwitch(*item.inst, label, ImVec2(switchWidth, size.y))) {
                if (item.inst->isEnabled()) { opt.open = true; }
                changed = true;
            }
        }
        if (opt.open) {
            item.drawHandler(item.ctx);
            ImGui::Spacing();
        }
        ImGui::PopID();
    }
    ImGui::EndChild();

    // Only permute visible slots, preserving the order of other tabs and
    // hidden search results even when they are interleaved in the config.
    if (dragFrom >= 0 && dragFrom != dragTo) {
        const int step = dragFrom < dragTo ? 1 : -1;
        for (int i = dragFrom; i != dragTo; i += step) {
            std::swap(order[visible[i]], order[visible[i + step]]);
        }
        changed = true;
    }
    return changed;
}
