#include <imgui.h>
#include <config.h>
#include <core.h>
#include <gui/gui.h>
#include <gui/style.h>
#include <gui/tuner.h>
#include <signal_path/signal_path.h>
#include <module.h>
#include <dsp/sink/handler_sink.h>
#include <utils/flog.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include "adsb/demod.h"
#include "adsb/modes.h"
#include "adsb/tracker.h"

// windows.h (pulled in by SDR++ headers) defines min/max macros that break std::min/std::max
#ifdef min
#undef min
#endif
#ifdef max
#undef max
#endif

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "adsb_decoder",
    /* Description:     */ "ADS-B / Mode S aircraft decoder (1090 MHz)",
    /* Author:          */ "frankiehazell-design",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ 1
};

ConfigManager config;

#define ADSB_FREQ    1090e6
#define ADSB_BW      2.5e6
#define ADSB_MIN_BW  2.0e6
#define ADSB_MAX_BW  4.0e6

static const double PI = 3.14159265358979323846;

class ADSBDecoderModule : public ModuleManager::Instance {
public:
    ADSBDecoderModule(std::string name) {
        this->name = name;

        config.acquire();
        if (!config.conf.contains(name)) { config.conf[name] = json({}); }
        json& c = config.conf[name];
        if (c.contains("showTable")) { showTable = c["showTable"]; }
        if (c.contains("showRadar")) { showRadar = c["showRadar"]; }
        if (c.contains("rxValid")) { rxValid = c["rxValid"]; }
        if (c.contains("rxLat")) { rxLat = c["rxLat"]; }
        if (c.contains("rxLon")) { rxLon = c["rxLon"]; }
        config.release();
        tracker.setReceiver(rxValid, rxLat, rxLon);

        demod.isKnown = [this](uint32_t a) { return tracker.isKnown(a, nowSec()); };
        demod.onFrame = [this](const adsb::Frame& f, uint32_t addr) {
            tracker.handle(adsb::decode(f.data, addr), f.levelDb, nowSec());
        };

        fftRedrawHandler.ctx = this;
        fftRedrawHandler.handler = fftRedraw;
        gui::waterfall.onFFTRedraw.bindHandler(&fftRedrawHandler);
        gui::menu.registerEntry(name, menuHandler, this, this);

        enable();
    }

    ~ADSBDecoderModule() {
        gui::menu.removeEntry(name);
        gui::waterfall.onFFTRedraw.unbindHandler(&fftRedrawHandler);
        if (enabled) { stopDSP(); }
    }

    void postInit() {}

    void enable() {
        if (enabled) { return; }
        double bw = gui::waterfall.getBandwidth();
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, std::clamp<double>(0, -bw / 2.0, bw / 2.0),
                                            ADSB_BW, adsb::SAMPLE_RATE, ADSB_MIN_BW, ADSB_MAX_BW, false);
        vfo->setSnapInterval(100000);
        demod.reset();
        sink.init(vfo->output, dataHandler, this);
        sink.start();
        enabled = true;
    }

    void disable() {
        if (!enabled) { return; }
        stopDSP();
        enabled = false;
    }

    bool isEnabled() { return enabled; }

private:
    static double nowSec() {
        return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    void stopDSP() {
        sink.stop();
        sigpath::vfoManager.deleteVFO(vfo);
        vfo = NULL;
    }

    static void dataHandler(dsp::complex_t* data, int count, void* ctx) {
        ADSBDecoderModule* _this = (ADSBDecoderModule*)ctx;
        _this->demod.process((const std::complex<float>*)data, count);
    }

    void saveReceiver() {
        tracker.setReceiver(rxValid, rxLat, rxLon);
        config.acquire();
        config.conf[name]["rxValid"] = rxValid;
        config.conf[name]["rxLat"] = rxLat;
        config.conf[name]["rxLon"] = rxLon;
        config.release(true);
    }

    void saveBool(const char* key, bool v) {
        config.acquire();
        config.conf[name][key] = v;
        config.release(true);
    }

    // Aircraft worth showing: at least two messages, seen in the last minute
    std::vector<adsb::Aircraft> visibleAircraft() {
        double now = nowSec();
        tracker.expire(now, 60.0);
        auto all = tracker.snapshot();
        std::vector<adsb::Aircraft> v;
        for (auto& a : all) {
            if (a.messages >= 2) { v.push_back(a); }
        }
        return v;
    }

    static void menuHandler(void* ctx) {
        ADSBDecoderModule* _this = (ADSBDecoderModule*)ctx;
        float menuWidth = ImGui::GetContentRegionAvail().x;
        if (!_this->enabled) { style::beginDisabled(); }

        if (ImGui::Button(CONCAT("Tune to 1090 MHz##adsb_tune_", _this->name), ImVec2(menuWidth, 0))) {
            tuner::tune(tuner::TUNER_MODE_NORMAL, _this->name, ADSB_FREQ);
        }

        // Message rate over the last second
        double now = nowSec();
        uint64_t ok = _this->demod.framesOk;
        if (now - _this->rateTime >= 1.0) {
            _this->rate = (float)((ok - _this->rateCount) / (now - _this->rateTime));
            _this->rateCount = ok;
            _this->rateTime = now;
        }
        auto list = _this->visibleAircraft();
        int withPos = 0;
        for (const auto& a : list) { withPos += a.hasPosition; }
        ImGui::Text("Aircraft: %d (%d with position)", (int)list.size(), withPos);
        ImGui::Text("Messages: %.0f/s, %llu total", _this->rate, (unsigned long long)ok);
        ImGui::Text("Noise floor: %.1f dBFS", (float)_this->demod.noiseDb);

        if (ImGui::Checkbox(CONCAT("Aircraft table##adsb_table_", _this->name), &_this->showTable)) { _this->saveBool("showTable", _this->showTable); }
        if (ImGui::Checkbox(CONCAT("Radar view##adsb_radar_", _this->name), &_this->showRadar)) { _this->saveBool("showRadar", _this->showRadar); }

        ImGui::TextUnformatted("Receiver location (for distance and radar)");
        if (ImGui::Checkbox(CONCAT("Use location##adsb_rxvalid_", _this->name), &_this->rxValid)) { _this->saveReceiver(); }
        ImGui::LeftLabel("Lat");
        ImGui::FillWidth();
        if (ImGui::InputDouble(CONCAT("##adsb_rxlat_", _this->name), &_this->rxLat, 0, 0, "%.4f")) {
            _this->rxLat = std::clamp(_this->rxLat, -90.0, 90.0);
            _this->saveReceiver();
        }
        ImGui::LeftLabel("Lon");
        ImGui::FillWidth();
        if (ImGui::InputDouble(CONCAT("##adsb_rxlon_", _this->name), &_this->rxLon, 0, 0, "%.4f")) {
            _this->rxLon = std::clamp(_this->rxLon, -180.0, 180.0);
            _this->saveReceiver();
        }

        if (ImGui::Button(CONCAT("Clear aircraft##adsb_clear_", _this->name), ImVec2(menuWidth, 0))) { _this->tracker.clear(); }
        ImGui::TextDisabled("HackRF: 4 MHz or more sample rate,");
        ImGui::TextDisabled("LNA/VGA gain around 32/30 dB to start.");

        if (!_this->enabled) { style::endDisabled(); }
    }

    static void fftRedraw(ImGui::WaterFall::FFTRedrawArgs args, void* ctx) {
        ADSBDecoderModule* _this = (ADSBDecoderModule*)ctx;
        if (!_this->enabled) { return; }
        if (_this->showTable) { _this->drawTable(); }
        if (_this->showRadar) { _this->drawRadar(); }
    }

    static bool isEmergencySquawk(int sq) { return sq == 7500 || sq == 7600 || sq == 7700; }

    void drawTable() {
        ImGui::SetNextWindowSize(ImVec2(1000, 320), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowBgAlpha(1.0f);
        bool open = true;
        if (!ImGui::Begin(CONCAT("Aircraft##", name), &open)) {
            ImGui::End();
            if (!open) { showTable = false; saveBool("showTable", false); }
            return;
        }

        auto list = visibleAircraft();
        double now = nowSec();
        ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_Resizable | ImGuiTableFlags_ScrollY |
                                ImGuiTableFlags_Sortable | ImGuiTableFlags_SizingFixedFit;
        if (ImGui::BeginTable(CONCAT("##adsb_tbl_", name), 13, flags)) {
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableSetupColumn("ICAO");
            ImGui::TableSetupColumn("Country");
            ImGui::TableSetupColumn("Callsign", ImGuiTableColumnFlags_DefaultSort);
            ImGui::TableSetupColumn("Squawk");
            ImGui::TableSetupColumn("Altitude ft");
            ImGui::TableSetupColumn("Speed kt");
            ImGui::TableSetupColumn("Track");
            ImGui::TableSetupColumn("V/S fpm");
            ImGui::TableSetupColumn("Position");
            ImGui::TableSetupColumn("Distance");
            ImGui::TableSetupColumn("Msgs");
            ImGui::TableSetupColumn("Signal");
            ImGui::TableSetupColumn("Seen", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableHeadersRow();

            // Sorting by the clicked column
            if (ImGuiTableSortSpecs* specs = ImGui::TableGetSortSpecs()) {
                if (specs->SpecsCount > 0) {
                    sortCol = specs->Specs[0].ColumnIndex;
                    sortAsc = specs->Specs[0].SortDirection == ImGuiSortDirection_Ascending;
                }
            }
            auto dist = [&](const adsb::Aircraft& a) {
                return (rxValid && a.hasPosition) ? adsb::Tracker::distanceKm(rxLat, rxLon, a.lat, a.lon) : 1e9;
            };
            std::sort(list.begin(), list.end(), [&](const adsb::Aircraft& x, const adsb::Aircraft& y) {
                auto key = [&](const adsb::Aircraft& a) -> double {
                    switch (sortCol) {
                    case 0: return a.icao;
                    case 3: return a.squawk;
                    case 4: return a.hasAltitude ? a.altitudeFt : -1e9;
                    case 5: return a.groundSpeedKt;
                    case 6: return a.trackDeg;
                    case 7: return a.hasVerticalRate ? a.verticalRateFpm : -1e9;
                    case 9: return dist(a);
                    case 10: return (double)a.messages;
                    case 11: return a.levelDb;
                    case 12: return -a.lastSeen;
                    default: return 0.0;
                    }
                };
                if (sortCol == 1 || sortCol == 2 || sortCol == 8) {
                    std::string sx = sortCol == 1 ? adsb::countryForIcao(x.icao) : x.callsign;
                    std::string sy = sortCol == 1 ? adsb::countryForIcao(y.icao) : y.callsign;
                    if (sx.empty() != sy.empty()) { return !sx.empty(); }   // blanks last
                    return sortAsc ? sx < sy : sx > sy;
                }
                return sortAsc ? key(x) < key(y) : key(x) > key(y);
            });

            for (const auto& a : list) {
                ImGui::TableNextRow();
                bool emerg = isEmergencySquawk(a.squawk) || a.emergency;
                bool stale = now - a.lastSeen > 30.0;
                if (emerg) { ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg0, IM_COL32(120, 20, 20, 255)); }
                if (stale) { ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled)); }

                ImGui::TableSetColumnIndex(0);
                ImGui::Text("%06X", a.icao);
                ImGui::TableSetColumnIndex(1);
                ImGui::TextUnformatted(adsb::countryForIcao(a.icao));
                ImGui::TableSetColumnIndex(2);
                ImGui::TextUnformatted(a.callsign.c_str());
                ImGui::TableSetColumnIndex(3);
                if (a.squawk >= 0) { ImGui::Text("%04d", a.squawk); }
                if (emerg && ImGui::IsItemHovered()) {
                    ImGui::SetTooltip("%s", a.squawk == 7500 ? "7500: unlawful interference" : a.squawk == 7600 ? "7600: radio failure" :
                                            a.squawk == 7700 ? "7700: emergency" : adsb::emergencyName(a.emergency));
                }
                ImGui::TableSetColumnIndex(4);
                if (a.onGround) { ImGui::TextUnformatted("ground"); }
                else if (a.hasAltitude) { ImGui::Text("%d", a.altitudeFt); }
                ImGui::TableSetColumnIndex(5);
                if (a.groundSpeedKt >= 0) { ImGui::Text("%.0f", a.groundSpeedKt); }
                ImGui::TableSetColumnIndex(6);
                if (a.trackDeg >= 0) { ImGui::Text("%.0f", a.trackDeg); }
                ImGui::TableSetColumnIndex(7);
                if (a.hasVerticalRate) { ImGui::Text("%+d", a.verticalRateFpm); }
                ImGui::TableSetColumnIndex(8);
                if (a.hasPosition) { ImGui::Text("%.4f, %.4f", a.lat, a.lon); }
                ImGui::TableSetColumnIndex(9);
                if (rxValid && a.hasPosition) {
                    double d = adsb::Tracker::distanceKm(rxLat, rxLon, a.lat, a.lon);
                    ImGui::Text("%.0f km %03.0f", d, adsb::Tracker::bearingDeg(rxLat, rxLon, a.lat, a.lon));
                }
                ImGui::TableSetColumnIndex(10);
                ImGui::Text("%llu", (unsigned long long)a.messages);
                ImGui::TableSetColumnIndex(11);
                ImGui::Text("%.0f dB", a.levelDb);
                ImGui::TableSetColumnIndex(12);
                ImGui::Text("%.0f s", now - a.lastSeen);

                if (stale) { ImGui::PopStyleColor(); }
            }
            ImGui::EndTable();
        }
        ImGui::End();
        if (!open) { showTable = false; saveBool("showTable", false); }
    }

    void drawRadar() {
        const ImGuiViewport* vp = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(ImVec2(vp->WorkPos.x + vp->WorkSize.x - 640, vp->WorkPos.y + 100), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSize(ImVec2(600, 600), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowBgAlpha(1.0f);
        bool open = true;
        if (!ImGui::Begin(CONCAT("Radar##", name), &open)) {
            ImGui::End();
            if (!open) { showRadar = false; saveBool("showRadar", false); }
            return;
        }

        auto list = visibleAircraft();
        std::vector<adsb::Aircraft> pos;
        for (auto& a : list) {
            if (a.hasPosition) { pos.push_back(a); }
        }

        // Centre: the receiver if set, otherwise the middle of the aircraft
        double cLat = rxLat, cLon = rxLon;
        if (!rxValid) {
            if (pos.empty()) {
                ImGui::TextUnformatted("No aircraft positions yet.");
                ImGui::TextDisabled("Set your receiver location in the menu to centre the radar on it.");
                ImGui::End();
                if (!open) { showRadar = false; saveBool("showRadar", false); }
                return;
            }
            cLat = cLon = 0;
            for (auto& a : pos) {
                cLat += a.lat;
                cLon += a.lon;
            }
            cLat /= pos.size();
            cLon /= pos.size();
        }
        double kx = 111.32 * std::cos(cLat * PI / 180.0), ky = 110.57;
        auto toKm = [&](double lat, double lon) { return ImVec2((float)((lon - cLon) * kx), (float)((lat - cLat) * ky)); };

        double maxKm = 50.0;
        for (auto& a : pos) {
            ImVec2 p = toKm(a.lat, a.lon);
            maxKm = std::max(maxKm, (double)std::sqrt(p.x * p.x + p.y * p.y) * 1.15);
        }
        ImGui::SliderFloat(CONCAT("Zoom##adsb_zoom_", name), &zoom, 0.25f, 4.0f, "%.2fx");
        maxKm /= zoom;

        ImVec2 origin = ImGui::GetCursorScreenPos();
        ImVec2 avail = ImGui::GetContentRegionAvail();
        float radiusPx = std::max(50.0f, std::min(avail.x, avail.y) * 0.5f - 10.0f);
        ImVec2 center(origin.x + avail.x * 0.5f, origin.y + avail.y * 0.5f);
        float scale = (float)(radiusPx / maxKm);
        ImDrawList* dl = ImGui::GetWindowDrawList();
        dl->PushClipRect(origin, ImVec2(origin.x + avail.x, origin.y + avail.y), true);
        dl->AddRectFilled(origin, ImVec2(origin.x + avail.x, origin.y + avail.y), IM_COL32(8, 16, 12, 255));

        // Range rings at a round step
        double steps[] = { 10, 25, 50, 100, 150, 200, 300, 500 };
        double step = 500;
        for (double s : steps) {
            if (maxKm / s <= 4.5) {
                step = s;
                break;
            }
        }
        for (double r = step; r <= maxKm * 1.5; r += step) {
            dl->AddCircle(center, (float)(r * scale), IM_COL32(40, 110, 70, 255), 96);
            char t[16];
            snprintf(t, sizeof(t), "%.0f km", r);
            dl->AddText(ImVec2(center.x + 3, center.y - (float)(r * scale) + 2), IM_COL32(60, 150, 100, 255), t);
        }
        dl->AddLine(ImVec2(center.x - radiusPx, center.y), ImVec2(center.x + radiusPx, center.y), IM_COL32(30, 70, 50, 255));
        dl->AddLine(ImVec2(center.x, center.y - radiusPx), ImVec2(center.x, center.y + radiusPx), IM_COL32(30, 70, 50, 255));
        dl->AddText(ImVec2(center.x + 4, center.y - radiusPx), IM_COL32(60, 150, 100, 255), "N");
        if (rxValid) { dl->AddCircleFilled(center, 4.0f, IM_COL32(255, 255, 255, 255)); }

        auto toPx = [&](double lat, double lon) {
            ImVec2 k = toKm(lat, lon);
            return ImVec2(center.x + k.x * scale, center.y - k.y * scale);
        };

        double now = nowSec();
        ImVec2 mouse = ImGui::GetMousePos();
        const adsb::Aircraft* hovered = nullptr;
        for (const auto& a : pos) {
            bool emerg = isEmergencySquawk(a.squawk) || a.emergency;
            ImU32 col = emerg ? IM_COL32(255, 70, 70, 255) : (now - a.posTime > 20 ? IM_COL32(140, 140, 140, 255) : IM_COL32(255, 210, 60, 255));
            for (size_t i = 1; i < a.trail.size(); i++) {
                dl->AddLine(toPx(a.trail[i - 1].first, a.trail[i - 1].second), toPx(a.trail[i].first, a.trail[i].second), IM_COL32(200, 160, 40, 110), 1.5f);
            }
            ImVec2 p = toPx(a.lat, a.lon);
            double trk = (a.trackDeg >= 0 ? a.trackDeg : (a.headingDeg >= 0 ? a.headingDeg : 0.0)) * PI / 180.0;
            float s = 8.0f;
            auto rot = [&](float x, float y) {
                return ImVec2(p.x + (float)(x * std::cos(trk) + y * std::sin(trk)), p.y + (float)(x * std::sin(trk) - y * std::cos(trk)));
            };
            dl->AddTriangleFilled(rot(0, s), rot(-s * 0.6f, -s * 0.7f), rot(s * 0.6f, -s * 0.7f), col);
            char label[48];
            if (a.hasAltitude && !a.onGround) { snprintf(label, sizeof(label), "%s %d", a.callsign.empty() ? "?" : a.callsign.c_str(), a.altitudeFt / 100); }
            else { snprintf(label, sizeof(label), "%s", a.callsign.empty() ? "?" : a.callsign.c_str()); }
            dl->AddText(ImVec2(p.x + 9, p.y - 7), col, label);
            if (std::abs(mouse.x - p.x) < 9 && std::abs(mouse.y - p.y) < 9) { hovered = &a; }
        }
        dl->PopClipRect();
        ImGui::Dummy(avail);

        if (hovered && ImGui::IsWindowHovered()) {
            const auto& a = *hovered;
            ImGui::BeginTooltip();
            ImGui::Text("%s  %06X  %s", a.callsign.c_str(), a.icao, adsb::countryForIcao(a.icao));
            if (a.hasAltitude) { ImGui::Text("Altitude %d ft", a.altitudeFt); }
            if (a.groundSpeedKt >= 0) { ImGui::Text("%.0f kt, track %.0f", a.groundSpeedKt, a.trackDeg); }
            if (a.hasVerticalRate) { ImGui::Text("%+d ft/min", a.verticalRateFpm); }
            if (a.squawk >= 0) { ImGui::Text("Squawk %04d", a.squawk); }
            // Enhanced Surveillance (Comm-B), when a radar has asked for it
            if (a.selectedAltFt >= 0) { ImGui::Text("Selected altitude %d ft", a.selectedAltFt); }
            if (a.iasKt >= 0) { ImGui::Text("IAS %.0f kt, Mach %.3f", a.iasKt, a.mach); }
            if (a.tasKt >= 0) { ImGui::Text("TAS %.0f kt", a.tasKt); }
            if (a.magHeadingDeg >= 0) { ImGui::Text("Magnetic heading %.0f", a.magHeadingDeg); }
            if (a.rollDeg < 999) { ImGui::Text("Roll %+.1f", a.rollDeg); }
            ImGui::EndTooltip();
        }

        ImGui::End();
        if (!open) { showRadar = false; saveBool("showRadar", false); }
    }

    std::string name;
    bool enabled = false;

    VFOManager::VFO* vfo = NULL;
    dsp::sink::Handler<dsp::complex_t> sink;
    adsb::Demodulator demod;
    adsb::Tracker tracker;

    EventHandler<ImGui::WaterFall::FFTRedrawArgs> fftRedrawHandler;
    bool showTable = true;
    bool showRadar = true;
    bool rxValid = false;
    double rxLat = 51.5, rxLon = -0.12;
    float zoom = 1.0f;
    int sortCol = 2;
    bool sortAsc = true;

    float rate = 0;
    uint64_t rateCount = 0;
    double rateTime = 0;
};

MOD_EXPORT void _INIT_() {
    std::string root = (std::string)core::args["root"];
    json def = json({});
    config.setPath(root + "/adsb_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new ADSBDecoderModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (ADSBDecoderModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
