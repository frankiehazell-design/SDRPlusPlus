#include <gui/menus/bandplan.h>
#include <gui/widgets/bandplan.h>
#include <gui/gui.h>
#include <core.h>
#include <gui/style.h>

namespace bandplanmenu {
    bool bandPlanEnabled;
    int bandPlanPos = 0;
    int regionId = 0;
    int detail = 2;
    bool clickTune = true;
    std::string selectedName;
    // Plans in the chosen region (and the worldwide ones), for the plan picker
    std::vector<std::string> shown;
    std::string shownTxt;

    const char* bandPlanPosTxt = "Bottom\0Top\0";
    const char* detailTxt = "Bands only\0Bands and segments\0Bands, segments and frequencies\0";

    void filter() {
        shown.clear();
        shownTxt.clear();
        for (auto& name : bandplan::bandplanNames) {
            const auto& p = bandplan::bandplans[name];
            int r = bandplan::regionIndex(p.region);
            if (regionId != 0 && r != 0 && r != regionId) { continue; }
            shown.push_back(name);
            shownTxt += name;
            shownTxt += '\0';
        }
    }

    void select(const std::string& name) {
        selectedName = name;
        gui::waterfall.bandplan = &bandplan::bandplans[name];
        core::configManager.acquire();
        core::configManager.conf["bandPlan"] = name;
        core::configManager.release(true);
    }

    template <typename T>
    static T confOr(const char* key, T def) {
        auto& c = core::configManager.conf;
        return c.contains(key) ? c[key].get<T>() : def;
    }

    void init() {
        if (bandplan::bandplanNames.size() == 0) {
            gui::waterfall.hideBandplan();
            return;
        }
        regionId = std::clamp(confOr<int>("bandPlanRegion", 0), 0, 3);
        detail = std::clamp(confOr<int>("bandPlanDetail", 2), 0, 2);
        clickTune = confOr<bool>("bandPlanClickTune", true);
        gui::waterfall.bandplanDetail = detail;
        gui::waterfall.bandplanClickTune = clickTune;
        filter();

        std::string name = confOr<std::string>("bandPlan", "");
        if (bandplan::bandplans.find(name) == bandplan::bandplans.end()) { name = shown.empty() ? bandplan::bandplanNames[0] : shown[0]; }
        selectedName = name;
        gui::waterfall.bandplan = &bandplan::bandplans[name];

        bandPlanEnabled = core::configManager.conf["bandPlanEnabled"];
        bandPlanEnabled ? gui::waterfall.showBandplan() : gui::waterfall.hideBandplan();
        bandPlanPos = core::configManager.conf["bandPlanPos"];
        gui::waterfall.setBandPlanPos(bandPlanPos);
    }

    void draw(void* ctx) {
        if (bandplan::bandplanNames.empty()) {
            ImGui::TextUnformatted("No band plans found");
            return;
        }
        float menuColumnWidth = ImGui::GetContentRegionAvail().x;

        ImGui::LeftLabel("Region");
        ImGui::SetNextItemWidth(menuColumnWidth - ImGui::GetCursorPosX());
        if (ImGui::Combo("##_bandplan_region_", &regionId, bandplan::regionNames, 4)) {
            filter();
            // Keep the plan if it belongs to the new region, else take the region's own plan
            if (std::find(shown.begin(), shown.end(), selectedName) == shown.end() || bandplan::regionIndex(bandplan::bandplans[selectedName].region) == 0) {
                std::string pick;
                for (auto& n : shown) {
                    if (n == bandplan::regionNames[regionId]) { pick = n; }
                }
                if (pick.empty() && !shown.empty()) { pick = shown[0]; }
                if (!pick.empty()) { select(pick); }
            }
            core::configManager.acquire();
            core::configManager.conf["bandPlanRegion"] = regionId;
            core::configManager.release(true);
        }

        int id = (int)(std::find(shown.begin(), shown.end(), selectedName) - shown.begin());
        if (id >= (int)shown.size()) { id = -1; }
        ImGui::LeftLabel("Plan");
        ImGui::SetNextItemWidth(menuColumnWidth - ImGui::GetCursorPosX());
        if (ImGui::Combo("##_bandplan_name_", &id, shownTxt.c_str()) && id >= 0) { select(shown[(size_t)id]); }

        ImGui::LeftLabel("Detail");
        ImGui::SetNextItemWidth(menuColumnWidth - ImGui::GetCursorPosX());
        if (ImGui::Combo("##_bandplan_detail_", &detail, detailTxt)) {
            gui::waterfall.bandplanDetail = detail;
            core::configManager.acquire();
            core::configManager.conf["bandPlanDetail"] = detail;
            core::configManager.release(true);
        }

        ImGui::LeftLabel("Position");
        ImGui::SetNextItemWidth(menuColumnWidth - ImGui::GetCursorPosX());
        if (ImGui::Combo("##_bandplan_pos_", &bandPlanPos, bandPlanPosTxt)) {
            gui::waterfall.setBandPlanPos(bandPlanPos);
            core::configManager.acquire();
            core::configManager.conf["bandPlanPos"] = bandPlanPos;
            core::configManager.release(true);
        }

        if (ImGui::Checkbox("Enabled", &bandPlanEnabled)) {
            bandPlanEnabled ? gui::waterfall.showBandplan() : gui::waterfall.hideBandplan();
            core::configManager.acquire();
            core::configManager.conf["bandPlanEnabled"] = bandPlanEnabled;
            core::configManager.release(true);
        }
        if (ImGui::Checkbox("Click to tune and set mode", &clickTune)) {
            gui::waterfall.bandplanClickTune = clickTune;
            core::configManager.acquire();
            core::configManager.conf["bandPlanClickTune"] = clickTune;
            core::configManager.release(true);
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("Clicking a segment or a marked frequency tunes the selected VFO there and sets its mode and bandwidth");
        }

        const auto& plan = bandplan::bandplans[selectedName];
        ImGui::TextWrapped("Country: %s (%s)", plan.countryName.c_str(), plan.countryCode.c_str());
        ImGui::TextWrapped("Author: %s", plan.authorName.c_str());
        ImGui::TextDisabled("%d bands and segments, %d frequencies", (int)plan.bands.size(), (int)plan.markers.size());
        ImGui::TextDisabled("Detail rows appear as you zoom in");
    }
};
