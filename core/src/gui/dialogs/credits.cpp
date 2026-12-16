#include <gui/dialogs/credits.h>
#include <gui/icons.h>
#include <gui/style.h>
#include <credits.h>
#include <version.h>

namespace credits {
    void show() {
        if (!ImGui::BeginPopupModal("About SDR++", nullptr, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoMove)) { return; }

        const float s = style::uiScale;
        ImGui::Image(icons::LOGO, ImVec2(48*s, 48*s));
        ImGui::SameLine();
        ImGui::BeginGroup();
        ImGui::PushFont(style::titleFont);
        ImGui::TextUnformatted("SDR++  " VERSION_STR);
        ImGui::PopFont();
        ImGui::TextDisabled("Built " __DATE__ " at " __TIME__);
        ImGui::EndGroup();
        ImGui::Spacing();
        ImGui::TextWrapped("Created by Alexandre Rouma (ON5RYZ) with the support of the SDR++ community.");
        ImGui::Spacing();
        using namespace sdrpp_credits;
        auto group = [](const char* title, const char* names[], int count) {
            if (ImGui::CollapsingHeader(title)) {
                for (int i = 0; i < count; ++i) { ImGui::BulletText("%s", names[i]); }
            }
        };
        group("Contributors", contributors, contributorCount);
        group("Libraries", libraries, libraryCount);
        group("Hardware donors", hardwareDonators, hardwareDonatorCount);
        group("Patrons", patrons, patronCount);
        ImGui::Spacing();
        ImGui::TextDisabled("%.1f FPS   /   ImGui %s", ImGui::GetIO().Framerate, ImGui::GetVersion());
        if (ImGui::Button("Close", ImVec2(90*s, 0)) || ImGui::IsKeyPressed(ImGuiKey_Escape, false)) {
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }
}
