#include <gui/menus/module_manager.h>
#include <core.h>
#include <gui/gui.h>
#include <gui/style.h>
#include <imgui.h>
#include <imgui_internal.h>

namespace module_manager_menu {
    static char filter[128] = {};
    static char instanceName[1024] = {};
    static std::string moduleType;
    static std::string pendingRemoval;
    static std::string feedback;

    void init() {
        filter[0] = instanceName[0] = '\0';
        moduleType.clear();
        pendingRemoval.clear();
        feedback.clear();
    }

    static void drawInstances(bool running) {
        const bool filtered = filter[0] != '\0';
        const float clearWidth = ImGui::CalcTextSize("Clear").x + 2 * ImGui::GetStyle().FramePadding.x;
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x - (filtered ? clearWidth + ImGui::GetStyle().ItemSpacing.x : 0.0f));
        bool changed = ImGui::InputTextWithHint("##instances", "Find by name or type", filter, sizeof(filter));
        if (filtered) {
            ImGui::SameLine();
            if (ImGui::Button("Clear")) {
                filter[0] = '\0';
                changed = true;
            }
        }

        bool confirm = false;
        const float buttonWidth = ImGui::CalcTextSize("Remove").x + 2 * ImGui::GetStyle().FramePadding.x;
        const auto flags = ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_NoSavedSettings;
        if (ImGui::BeginTable("##instancesTable", 2, flags, ImVec2(0, 200 * style::uiScale))) {
            ImGui::TableSetupColumn("Instance", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableSetupColumn("Action", ImGuiTableColumnFlags_WidthFixed, buttonWidth);
            if (changed) { ImGui::SetScrollY(0); }
            int matches = 0;
            for (const auto& [name, inst] : core::moduleManager.instances) {
                const char* type = inst.module.info->name;
                if (filter[0] && !ImStristr(name.c_str(), nullptr, filter, nullptr) && !ImStristr(type, nullptr, filter, nullptr)) {
                    continue;
                }
                matches++;
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::PushTextWrapPos(0.0f);
                ImGui::TextUnformatted(name.c_str());
                ImGui::TextDisabled("%s", type);
                ImGui::PopTextWrapPos();

                ImGui::TableSetColumnIndex(1);
                ImGui::PushID(name.c_str());
                ImGui::BeginDisabled(running);
                if (ImGui::Button("Remove")) {
                    pendingRemoval = name;
                    confirm = true;
                }
                ImGui::EndDisabled();
                ImGui::PopID();
            }
            if (!matches) {
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::TextWrapped("%s", filter[0] ? "No matches" : "No instances yet");
            }
            ImGui::EndTable();
        }

        // Run lifecycle callbacks outside the table iteration. They can unregister entire panels.
        if (confirm) { ImGui::OpenPopup("Remove instance"); }
        if (ImGui::BeginPopup("Remove instance")) {
            gui::mainWindow.lockWaterfallControls = true;
            ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + 260.0f * style::uiScale);
            ImGui::Text("Remove \"%s\" from this configuration?", pendingRemoval.c_str());
            ImGui::PopTextWrapPos();
            ImGui::BeginDisabled(running);
            if (ImGui::Button("Remove")) {
                if (core::moduleManager.deleteInstance(pendingRemoval) == 0) {
                    // Some modules leave their menu callback registered on destruction.
                    gui::menu.removeEntry(pendingRemoval);
                    core::configManager.acquire();
                    core::configManager.conf["moduleInstances"].erase(pendingRemoval);
                    core::configManager.release(true);
                    feedback = "Removed " + pendingRemoval;
                }
                else {
                    feedback = "Could not remove " + pendingRemoval;
                }
                ImGui::CloseCurrentPopup();
            }
            ImGui::EndDisabled();
            ImGui::SameLine();
            if (ImGui::Button("Cancel")) { ImGui::CloseCurrentPopup(); }
            ImGui::EndPopup();
        }
    }

    static void drawAddInstance(bool running) {
        ImGui::TextUnformatted("New instance");
        ImGui::FillWidth();
        if (ImGui::BeginCombo("##moduleType", moduleType.empty() ? "Choose a module" : moduleType.c_str())) {
            for (const auto& [type, mod] : core::moduleManager.modules) {
                if (ImGui::Selectable(type.c_str(), type == moduleType)) {
                    moduleType = type;
                    feedback.clear();
                }
                if (mod.info->description && ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", mod.info->description); }
                if (type == moduleType) { ImGui::SetItemDefaultFocus(); }
            }
            ImGui::EndCombo();
        }
        ImGui::FillWidth();
        if (ImGui::InputTextWithHint("##instanceName", "Instance name", instanceName, sizeof(instanceName))) {
            feedback.clear();
        }

        auto selected = core::moduleManager.modules.find(moduleType);
        const int limit = selected == core::moduleManager.modules.end() ? 0 : selected->second.info->maxInstances;
        const bool atLimit = limit > 0 && core::moduleManager.countModuleInstances(moduleType) >= limit;
        const bool duplicate = core::moduleManager.instances.count(instanceName) || gui::menu.hasEntry(instanceName);
        const bool blank = std::string(instanceName).find_first_not_of(" \t") == std::string::npos;
        if (atLimit) { ImGui::TextWrapped("This module already has its maximum of %d.", limit); }
        else if (duplicate) { ImGui::TextWrapped("This name is already in use."); }

        ImGui::BeginDisabled(running || blank || duplicate || atLimit || selected == core::moduleManager.modules.end());
        if (ImGui::Button("Add instance", ImVec2(ImGui::GetContentRegionAvail().x, 0))) {
            if (core::moduleManager.createInstance(instanceName, moduleType) == 0) {
                core::moduleManager.postInit(instanceName);
                const bool enabled = core::moduleManager.instanceEnabled(instanceName);
                // Retain saved modules that were unavailable at startup.
                core::configManager.acquire();
                auto& entry = core::configManager.conf["moduleInstances"][instanceName];
                entry["module"] = moduleType;
                entry["enabled"] = enabled;
                core::configManager.release(true);
                feedback = std::string("Added ") + instanceName;
                instanceName[0] = filter[0] = '\0';
            }
            else {
                feedback = "Could not create an instance of " + moduleType;
            }
        }
        ImGui::EndDisabled();
    }

    void draw(void* ctx) {
        if (core::moduleManager.modules.empty()) {
            ImGui::TextWrapped("No modules loaded. Check your modules directory and restart SDR++.");
            return;
        }
        const bool running = gui::mainWindow.sdrIsRunning();
        if (running) { ImGui::TextWrapped("Stop the receiver to add or remove modules."); }
        drawInstances(running);
        drawAddInstance(running);
        if (!feedback.empty()) { ImGui::TextWrapped("%s", feedback.c_str()); }
    }
}
