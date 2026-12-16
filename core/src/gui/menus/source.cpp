#include <gui/menus/source.h>
#include <imgui.h>
#include <gui/gui.h>
#include <core.h>
#include <gui/main_window.h>
#include <gui/style.h>
#include <signal_path/signal_path.h>
#include <utils/optionlist.h>

namespace sourcemenu {
    int sourceId = 0;
    EventHandler<std::string> sourcesChangedHandler;
    EventHandler<std::string> sourceUnregisterHandler;
    OptionList<std::string, std::string> sources;
    std::string selectedSource;

    int decimId = 0;
    OptionList<int, int> decimations;

    bool iqCorrection = false;
    bool invertIQ = false;

    int offsetId = 0;
    double manualOffset = 0.0;
    std::string selectedOffset;
    double effectiveOffset = 0.0;
    OptionList<std::string, double> offsets;
    std::map<std::string, double> namedOffsets;

    char newOffsetName[1024];
    double newOffset = 0.0;

    // Offset IDs
    enum {
        OFFSET_ID_NONE,
        OFFSET_ID_MANUAL,
        OFFSET_ID_CUSTOM_BASE
    };

    void updateOffset() {
        // Compute the effective offset
        switch (offsetId) {
        case OFFSET_ID_NONE:
            effectiveOffset = 0;
            break;
        case OFFSET_ID_MANUAL:
            effectiveOffset = manualOffset;
            break;
        default:
            effectiveOffset = namedOffsets[offsets.name(offsetId)];
            break;
        }

        // Apply it
        sigpath::sourceManager.setTuningOffset(effectiveOffset);
    }

    void selectOffsetById(int id) {
        // Update the offset mode
        offsetId = id;
        selectedOffset = offsets.name(id);

        // Update the offset
        updateOffset();
    }

    void selectOffsetByName(const std::string& name) {
        // If the name doesn't exist, select 'None'
        if (!offsets.nameExists(name)) {
            selectOffsetById(OFFSET_ID_NONE);
            return;
        }

        // Select using the ID associated with the name
        selectOffsetById(offsets.nameId(name));
    }

    void refreshSources() {
        // Get sources
        auto sourceNames = sigpath::sourceManager.getSourceNames();

        // Define source options
        sources.clear();
        for (auto name : sourceNames) {
            sources.define(name, name, name);
        }
    }

    void selectSource(std::string name) {
        // If there is no source, give up
        if (sources.empty()) {
            sourceId = 0;
            selectedSource.clear();
            return;
        }

        // If a source with the given name doesn't exist, select the first source instead
        if (!sources.valueExists(name)) {
            selectSource(sources.value(0));
            return;
        }

        // Update the GUI variables
        sourceId = sources.valueId(name);
        selectedSource = name;

        // Select the source module
        sigpath::sourceManager.selectSource(name);
    }

    void onSourcesChanged(std::string name, void* ctx) {
        // Update the source list
        refreshSources();

        // Reselect the current source
        selectSource(selectedSource);
    }

    void onSourceUnregister(std::string name, void* ctx) {
        if (name != selectedSource) { return; }

        // TODO: Stop everything
    }

    void reloadOffsets() {
        // Clear list
        offsets.clear();
        namedOffsets.clear();

        // Define special offset modes
        offsets.define("None", OFFSET_ID_NONE);
        offsets.define("Manual", OFFSET_ID_MANUAL);

        // Acquire the config file
        core::configManager.acquire();

        // Load custom offsets
        auto ofs = core::configManager.conf["offsets"].items();
        for (auto& o : ofs) {
            namedOffsets[o.key()] = (double)o.value();
        }

        // Define custom offsets
        for (auto& [name, offset] : namedOffsets) {
            offsets.define(name, offsets.size());
        }

        // Release the config file
        core::configManager.release();
    }

    void init() {
        // Load offset modes
        reloadOffsets();

        // Define decimation values
        decimations.define(1, "None", 1);
        decimations.define(2, "2x", 2);
        decimations.define(4, "4x", 4);
        decimations.define(8, "8x", 8);
        decimations.define(16, "16x", 16);
        decimations.define(32, "32x", 32);
        decimations.define(64, "64x", 64);

        // Acquire the config file
        core::configManager.acquire();

        // Load other settings
        std::string selectedSource = core::configManager.conf["source"];
        manualOffset = core::configManager.conf["manualOffset"];
        std::string selectedOffset = core::configManager.conf["selectedOffset"];
        iqCorrection = core::configManager.conf["iqCorrection"];
        invertIQ = core::configManager.conf["invertIQ"];
        int decimation = core::configManager.conf["decimation"];
        if (decimations.keyExists(decimation)) {
            decimId = decimations.keyId(decimation);
        }

        // Release the config file
        core::configManager.release();

        // Select the source module
        refreshSources();
        selectSource(selectedSource);

        // Update frontend settings
        sigpath::iqFrontEnd.setDCBlocking(iqCorrection);
        sigpath::iqFrontEnd.setInvertIQ(invertIQ);
        sigpath::iqFrontEnd.setDecimation(decimations.value(decimId));
        selectOffsetByName(selectedOffset);

        // Register handlers
        sourcesChangedHandler.handler = onSourcesChanged;
        sourceUnregisterHandler.handler = onSourceUnregister;
        sigpath::sourceManager.onSourceRegistered.bindHandler(&sourcesChangedHandler);
        sigpath::sourceManager.onSourceUnregister.bindHandler(&sourceUnregisterHandler);
        sigpath::sourceManager.onSourceUnregistered.bindHandler(&sourcesChangedHandler);
    }

    void addOffset(const std::string& name, double offset) {
        // Acquire the config file
        core::configManager.acquire();

        // Define a new offset
        core::configManager.conf["offsets"][name] = offset;

        // Acquire the config file
        core::configManager.release(true);

        // Reload the offsets
        reloadOffsets();

        // Attempt to re-select the same one
        selectOffsetByName(selectedOffset);
    }

    void delOffset(const std::string& name) {
        // Acquire the config file
        core::configManager.acquire();

        // Clear a deleted selection so it will not reappear if its name is reused.
        core::configManager.conf["offsets"].erase(name);
        if (name == selectedOffset) { core::configManager.conf["selectedOffset"] = "None"; }

        // Acquire the config file
        core::configManager.release(true);

        // Reload the offsets
        reloadOffsets();

        // Attempt to re-select the same one
        selectOffsetByName(selectedOffset);
    }

    static void drawOffsetPresets() {
        const float width = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) * 0.5f;
        if (ImGui::Button("Add preset", ImVec2(width, 0))) {
            newOffsetName[0] = '\0';
            newOffset = effectiveOffset;
            ImGui::OpenPopup("Add offset preset");
        }
        ImGui::SameLine();
        ImGui::BeginDisabled(offsetId < OFFSET_ID_CUSTOM_BASE);
        if (ImGui::Button("Delete preset", ImVec2(ImGui::GetContentRegionAvail().x, 0))) {
            ImGui::OpenPopup("Delete offset preset");
        }
        ImGui::EndDisabled();

        if (ImGui::BeginPopup("Add offset preset")) {
            gui::mainWindow.lockWaterfallControls = true;
            ImGui::TextUnformatted("New offset preset");
            ImGui::TextDisabled("Name");
            if (ImGui::IsWindowAppearing()) { ImGui::SetKeyboardFocusHere(); }
            ImGui::SetNextItemWidth(240.0f * style::uiScale);
            ImGui::InputTextWithHint("##presetName", "Preset name", newOffsetName, sizeof(newOffsetName));
            ImGui::TextDisabled("Frequency offset (Hz)");
            ImGui::SetNextItemWidth(240.0f * style::uiScale);
            ImGui::InputDouble("##presetValue", &newOffset, 0.0, 0.0, "%.6f");

            const bool duplicate = offsets.nameExists(newOffsetName);
            if (duplicate) { ImGui::TextUnformatted("This name is already in use."); }
            ImGui::BeginDisabled(duplicate || !newOffsetName[0]);
            if (ImGui::Button("Save preset")) {
                addOffset(newOffsetName, newOffset);
                ImGui::CloseCurrentPopup();
            }
            ImGui::EndDisabled();
            ImGui::SameLine();
            if (ImGui::Button("Cancel")) { ImGui::CloseCurrentPopup(); }
            ImGui::EndPopup();
        }

        if (ImGui::BeginPopup("Delete offset preset")) {
            gui::mainWindow.lockWaterfallControls = true;
            ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + 260.0f * style::uiScale);
            ImGui::Text("Delete the preset \"%s\" and turn off the offset?", selectedOffset.c_str());
            ImGui::PopTextWrapPos();
            if (ImGui::Button("Delete")) {
                delOffset(selectedOffset);
                ImGui::CloseCurrentPopup();
            }
            ImGui::SameLine();
            if (ImGui::Button("Cancel")) { ImGui::CloseCurrentPopup(); }
            ImGui::EndPopup();
        }
    }

    static void drawInputSettings(bool running) {
        const bool adjusted = iqCorrection || invertIQ || decimations.value(decimId) != 1 || effectiveOffset != 0.0;
        const char* title = adjusted ? "Input adjustments (active)###inputSettings" : "Input adjustments###inputSettings";
        const bool open = ImGui::TreeNodeEx(title, ImGuiTreeNodeFlags_SpanAvailWidth |
                                           ImGuiTreeNodeFlags_FramePadding | ImGuiTreeNodeFlags_NoTreePushOnOpen);
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("IQ correction, inversion, decimation and frequency offsets"); }
        if (!open) { return; }

        const float width = ImGui::GetContentRegionAvail().x;
        if (ImGui::Checkbox("IQ correction##_sdrpp_iq_corr", &iqCorrection)) {
            sigpath::iqFrontEnd.setDCBlocking(iqCorrection);
            core::configManager.acquire();
            core::configManager.conf["iqCorrection"] = iqCorrection;
            core::configManager.release(true);
        }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Reduce the DC spike at the center of the spectrum."); }
        if (width >= ImGui::GetItemRectSize().x + ImGui::GetStyle().ItemSpacing.x + ImGui::GetFrameHeight() +
                     ImGui::GetStyle().ItemInnerSpacing.x + ImGui::CalcTextSize("Invert IQ").x) {
            ImGui::SameLine();
        }
        if (ImGui::Checkbox("Invert IQ##_sdrpp_inv_iq", &invertIQ)) {
            sigpath::iqFrontEnd.setInvertIQ(invertIQ);
            core::configManager.acquire();
            core::configManager.conf["invertIQ"] = invertIQ;
            core::configManager.release(true);
        }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Flip the spectrum if your source reverses the frequency axis."); }

        ImGui::BeginDisabled(running);
        ImGui::LeftLabel("Decimation");
        ImGui::FillWidth();
        if (ImGui::Combo("##source_decim", &decimId, decimations.txt)) {
            sigpath::iqFrontEnd.setDecimation(decimations.value(decimId));
            core::configManager.acquire();
            core::configManager.conf["decimation"] = decimations.key(decimId);
            core::configManager.release(true);
        }
        ImGui::EndDisabled();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
            ImGui::SetTooltip("%s", running ? "Stop the receiver to change decimation." :
                              "Reduce the sample rate and visible bandwidth by this factor.");
        }

        ImGui::LeftLabel("Offset mode");
        ImGui::FillWidth();
        if (ImGui::Combo("##_sdrpp_offset", &offsetId, offsets.txt)) {
            selectOffsetById(offsetId);
            core::configManager.acquire();
            core::configManager.conf["selectedOffset"] = offsets.key(offsetId);
            core::configManager.release(true);
        }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Add an offset to the tuned frequency when using a converter."); }

        if (offsetId == OFFSET_ID_MANUAL) {
            ImGui::LeftLabel("Offset (Hz)");
            ImGui::FillWidth();
            if (ImGui::InputDouble("##freq_offset", &manualOffset, 1.0, 100.0)) {
                updateOffset();
                core::configManager.acquire();
                core::configManager.conf["manualOffset"] = manualOffset;
                core::configManager.release(true);
            }
        }
        else if (offsetId >= OFFSET_ID_CUSTOM_BASE) {
            ImGui::Text("Offset  %+.12g Hz", effectiveOffset);
        }
        drawOffsetPresets();
    }

    void draw(void* ctx) {
        if (sources.empty()) {
            ImGui::TextWrapped("No inputs available. Add a source in Settings > Module Manager.");
            return;
        }

        const bool running = gui::mainWindow.sdrIsRunning();
        ImGui::LeftLabel("Input");
        ImGui::BeginDisabled(running);
        ImGui::FillWidth();
        if (ImGui::Combo("##source", &sourceId, sources.txt)) {
            selectSource(sources.value(sourceId));
            core::configManager.acquire();
            core::configManager.conf["source"] = selectedSource;
            core::configManager.release(true);
        }
        ImGui::EndDisabled();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
            ImGui::SetTooltip("%s", running ? "Stop the receiver to switch inputs." :
                              "Choose a radio, a network connection or an IQ recording.");
        }

        sigpath::sourceManager.showSelectedMenu();
        drawInputSettings(running);
    }
}
