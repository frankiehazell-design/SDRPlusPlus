#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <gui/receiver_actions.h>
#include <gui/gui.h>
#include <gui/style.h>
#include <utils/hrfreq.h>
#include <core.h>
#include <imgui_internal.h>
#include <signal_path/signal_path.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

namespace receiver {
namespace {
    struct Range { std::string name; double lo, hi; };
    bool requested = false;
    std::vector<Range> saved;

    bool valid(double lo, double hi) {
        return lo >= 0 && hi <= 999999999999.0 && hi - lo >= 1000;
    }

    void save() {
        json ranges = json::array();
        for (const auto& r : saved) { ranges.push_back({{"name",r.name},{"start",r.lo},{"end",r.hi}}); }
        core::configManager.acquire();
        core::configManager.conf["savedFrequencyRanges"] = ranges;
        core::configManager.release(true);
    }

    void load() {
        saved.clear();
        core::configManager.acquire();
        const auto& config = core::configManager.conf;
        if (config.contains("savedFrequencyRanges") && config["savedFrequencyRanges"].is_array()) {
            for (const auto& r : config["savedFrequencyRanges"]) {
                if (!r.contains("name") || !r["name"].is_string() || !r.contains("start") || !r["start"].is_number()
                    || !r.contains("end") || !r["end"].is_number()) { continue; }
                if (valid(r["start"], r["end"])) { saved.push_back({r["name"], r["start"], r["end"]}); }
            }
        }
        core::configManager.release();
    }

    bool available(const Range& r) {
        auto& wf = gui::waterfall;
        const double half = wf.getBandwidth()/2;
        if (half <= 0) { return false; }
        if (!wf.centerFrequencyLocked) { return true; }
        const double center = wf.getCenterFrequency();
        return std::min(r.hi, center+half) - std::max(r.lo, center-half) >= 1000;
    }

    void jump(Range r) {
        defer([r] {
            if (!available(r)) { return; }
            leaveEmitter();
            for (const auto& [name, inst] : core::moduleManager.instances) {
                if (std::string(inst.module.info->name) == "signal_identifier" && core::modComManager.interfaceExists(name)) {
                    core::modComManager.callInterface(name, StopScan, nullptr, nullptr);
                }
            }
            auto& wf = gui::waterfall;
            const double bw = wf.getBandwidth(), center = wf.getCenterFrequency();
            double lo = r.lo, hi = r.hi;
            if (wf.centerFrequencyLocked) {
                lo = std::max(lo, center - bw/2);
                hi = std::min(hi, center + bw/2);
            }
            setScanRange(r.name.empty() ? "Custom range" : r.name, lo, hi);
            const double target = std::round((lo + hi)/2);
            const double span = std::min(bw, hi-lo);
            std::string channel = wf.selectedVFO;
            for (const auto& [name, inst] : core::moduleManager.instances) {
                if (std::string(inst.module.info->name) == "radio" && wf.vfos.count(name)) {
                    channel = name;
                    if (name == wf.selectedVFO) { break; }
                }
            }
            wf.selectVFO(channel);
            if (!wf.centerFrequencyLocked) { tuner::centerTuning(channel, target); }
            else if (wf.vfos.count(channel)) {
                auto* v = wf.vfos.at(channel);
                const double margin = std::max(0.0, (bw-v->bandwidth)/2);
                sigpath::vfoManager.setCenterOffset(channel, std::clamp(target-center,-margin,margin));
            }
            wf.setViewBandwidth(span);
            wf.setViewOffset(target - wf.getCenterFrequency());
            gui::mainWindow.setViewBandwidthSlider(bw <= 1000 ? 1 : std::sqrt((span - 1000)/(bw - 1000)));
            core::configManager.acquire();
            core::configManager.conf["frequency"] = wf.getCenterFrequency();
            if (wf.vfos.count(channel)) { core::configManager.conf["vfoOffsets"][channel] = wf.vfos.at(channel)->generalOffset; }
            core::configManager.release(true);
        });
    }

    void fillMHz(char (&buf)[32], double hz) {
        snprintf(buf,sizeof(buf),"%.6f",hz/1e6);
    }
}

void showRanges() { requested = true; }

void drawRanges() {
    const float s = style::uiScale;
    const auto screen = ImGui::GetIO().DisplaySize;
    static int group = 0, remove = -1;
    static char name[64] = {}, low[32] = {}, high[32] = {}, search[64] = {};
    static const char* groups[] = {"Amateur radio", "Broadcast", "Aviation", "Marine", "Weather", "Satellite", "All bands", "Saved ranges"};
    static const char* types[] = {"amateur", "broadcast", "aviation", "marine", "weather", "satellite"};
    if (requested) {
        requested = false;
        load();
        remove = -1;
        ImGui::OpenPopup("Frequency ranges");
    }
    if (!ImGui::IsPopupOpen("Frequency ranges")) { return; }
    ImGui::SetNextWindowPos(ImVec2(screen.x/2, screen.y/2), ImGuiCond_Always, ImVec2(0.5f,0.5f));
    ImGui::SetNextWindowSize(ImVec2(std::min(590*s, screen.x-12*s), std::min(625*s,screen.y-12*s)));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(16*s,14*s));
    bool visible = true;
    if (ImGui::BeginPopupModal("Frequency ranges", &visible, ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove)) {
        const auto* plan = gui::waterfall.bandplan;
        const float width = ImGui::GetContentRegionAvail().x;
        ImGui::SetNextItemWidth(width*0.49f);
        bool reset = ImGui::Combo("##interest", &group, groups, IM_ARRAYSIZE(groups));
        if (reset) { search[0] = 0; remove = -1; }
        ImGui::SameLine();
        ImGui::SetNextItemWidth(-1);
        reset |= ImGui::InputTextWithHint("##bands", "Find a range", search, sizeof(search));
        ImGui::TextDisabled("%s  /  Input span %s", plan ? plan->name.c_str() : "No band plan", hrfreq::toString(gui::waterfall.getBandwidth()).c_str());
        std::vector<Range> rows;
        if (group == 7) { rows = saved; }
        else if (plan) {
            for (const auto& b : plan->bands) {
                if (b.level || !valid(b.start,b.end) || (group < 6 && b.type != types[group])) { continue; }
                rows.push_back({b.name,b.start,b.end});
            }
            // Put VHF and UHF amateur bands within reach on common SDR receivers.
            if (group == 0) {
                std::stable_partition(rows.begin(), rows.end(), [](const Range& r){ return r.lo >= 140e6 && r.lo < 500e6; });
            }
        }
        Range chosen{};
        int erase = -1;
        const float listHeight = std::max(96*s, ImGui::GetContentRegionAvail().y - 216*s);
        ImGui::BeginChild("##rangeList", ImVec2(0,listHeight),true);
        if (reset) { ImGui::SetScrollY(0); }
        int matches = 0;
        for (int i = 0; i < (int)rows.size(); ++i) {
            const auto& row = rows[i];
            const std::string bounds = hrfreq::toString(row.lo) + "  -  " + hrfreq::toString(row.hi);
            if (search[0] && !ImStristr(row.name.c_str(),nullptr,search,nullptr) && !ImStristr(bounds.c_str(),nullptr,search,nullptr)) { continue; }
            matches++;
            ImGui::PushID(i);
            const bool canJump = available(row);
            const auto pos = ImGui::GetCursorScreenPos();
            const float w = ImGui::GetContentRegionAvail().x - (group == 7 ? 86*s : 0);
            ImGui::BeginDisabled(!canJump);
            if (ImGui::Selectable("##jump", false, ImGuiSelectableFlags_DontClosePopups, ImVec2(w,43*s))) { chosen = row; }
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
                ImGui::SetTooltip("%s\n%s",row.name.c_str(),canJump ? "Jump to this range" : "Outside the recording");
            }
            auto* dl = ImGui::GetWindowDrawList();
            dl->PushClipRect(pos, ImVec2(pos.x+w,pos.y+43*s),true);
            dl->AddText(ImVec2(pos.x+4*s,pos.y+2*s),ImGui::GetColorU32(ImGuiCol_Text),row.name.c_str());
            dl->AddText(ImVec2(pos.x+4*s,pos.y+22*s),ImGui::GetColorU32(ImGuiCol_TextDisabled),bounds.c_str());
            dl->PopClipRect();
            ImGui::EndDisabled();
            if (group == 7) {
                ImGui::SameLine();
                if (ImGui::Button(remove == i ? "Confirm" : "Remove")) {
                    if (remove == i) { erase = i; }
                    else { remove = i; }
                }
            }
            ImGui::PopID();
        }
        if (!matches) { ImGui::TextWrapped(group == 7 ? "No saved ranges match. Add a range below." : "No matching bands in this plan."); }
        ImGui::EndChild();
        if (erase >= 0) { saved.erase(saved.begin()+erase); remove = -1; save(); }
        ImGui::TextWrapped(gui::waterfall.centerFrequencyLocked ? "This recording limits jumps to the frequencies it contains." :
            "Wide ranges open at the midpoint with the full input span. Pan to explore the rest.");
        ImGui::Separator();
        ImGui::TextUnformatted("Custom range");
        ImGui::SameLine();
        if (ImGui::SmallButton("Use current view")) {
            const double c = gui::waterfall.getCenterFrequency() + gui::waterfall.getViewOffset();
            fillMHz(low,std::max(0.0,c-gui::waterfall.getViewBandwidth()/2));
            fillMHz(high,c+gui::waterfall.getViewBandwidth()/2);
        }
        ImGui::SetNextItemWidth(-1);
        ImGui::InputTextWithHint("##rangeName","Name for saved range",name,sizeof(name));
        ImGui::SetNextItemWidth(width*0.49f);
        ImGui::InputTextWithHint("##low","From (MHz)",low,sizeof(low));
        ImGui::SameLine();
        ImGui::SetNextItemWidth(-1);
        ImGui::InputTextWithHint("##high","To (MHz)",high,sizeof(high));
        Range custom{name,0,0};
        const bool ok = hrfreq::parseTuningInput(low,custom.lo) && hrfreq::parseTuningInput(high,custom.hi) && valid(custom.lo,custom.hi);
        ImGui::BeginDisabled(!ok || !available(custom));
        if (ImGui::Button("Jump")) { chosen = custom; }
        ImGui::EndDisabled();
        ImGui::SameLine();
        auto existing = std::find_if(saved.begin(),saved.end(),[&](const Range& r){return r.name == name;});
        ImGui::BeginDisabled(!ok || custom.name.find_first_not_of(" \t") == std::string::npos);
        if (ImGui::Button(existing == saved.end() ? "Save range" : "Update range")) {
            if (existing == saved.end()) { saved.push_back(custom); }
            else { *existing = custom; }
            save();
            group = 7;
            remove = -1;
            search[0] = name[0] = 0;
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        if (ImGui::Button("Close") || ImGui::IsKeyPressed(ImGuiKey_Escape,false)) { ImGui::CloseCurrentPopup(); }
        if (ok && !available(custom)) { ImGui::TextWrapped("Outside this recording. You can still save it."); }
        else if ((low[0] || high[0]) && !ok) { ImGui::TextWrapped("Enter a start and end at least 1 kHz apart."); }
        if (chosen.hi > 0) { jump(chosen); ImGui::CloseCurrentPopup(); }
        ImGui::EndPopup();
    }
    ImGui::PopStyleVar();
}
}
