#include <utils/net.h>   // first: winsock2.h must come before windows.h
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
#include <deque>
#include <mutex>
#include "ais/ais.h"
#include "ais/demod.h"
#include "ais/vessels.h"

// windows.h (pulled in by SDR++ headers) defines min/max macros that break std::min/std::max
#ifdef min
#undef min
#endif
#ifdef max
#undef max
#endif

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "ais_decoder",
    /* Description:     */ "AIS ship decoder (161.975 / 162.025 MHz)",
    /* Author:          */ "frankiehazell-design",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ 1
};

ConfigManager config;

#define AIS_CENTER 162.0e6
#define AIS_BW     60000.0

static const double PI = 3.14159265358979323846;

class AISDecoderModule : public ModuleManager::Instance {
public:
    AISDecoderModule(std::string name) {
        this->name = name;

        config.acquire();
        if (!config.conf.contains(name)) { config.conf[name] = json({}); }
        json& c = config.conf[name];
        if (c.contains("showTable")) { showTable = c["showTable"]; }
        if (c.contains("showMap")) { showMap = c["showMap"]; }
        if (c.contains("showLog")) { showLog = c["showLog"]; }
        if (c.contains("rxValid")) { rxValid = c["rxValid"]; }
        if (c.contains("rxLat")) { rxLat = c["rxLat"]; }
        if (c.contains("rxLon")) { rxLon = c["rxLon"]; }
        if (c.contains("udpEnabled")) { udpEnabled = c["udpEnabled"]; }
        if (c.contains("udpHost")) { std::string h = c["udpHost"]; snprintf(udpHost, sizeof(udpHost), "%s", h.c_str()); }
        if (c.contains("udpPort")) { udpPort = c["udpPort"]; }
        config.release();

        demod.onFrame = [this](ais::Frame& f) { handleFrame(f); };

        fftRedrawHandler.ctx = this;
        fftRedrawHandler.handler = fftRedraw;
        gui::waterfall.onFFTRedraw.bindHandler(&fftRedrawHandler);
        gui::menu.registerEntry(name, menuHandler, this, this);

        if (udpEnabled) { openUdp(); }
        enable();
    }

    ~AISDecoderModule() {
        gui::menu.removeEntry(name);
        gui::waterfall.onFFTRedraw.unbindHandler(&fftRedrawHandler);
        if (enabled) { stopDSP(); }
        closeUdp();
    }

    void postInit() {}

    void enable() {
        if (enabled) { return; }
        double bw = gui::waterfall.getBandwidth();
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, std::clamp<double>(0, -bw / 2.0, bw / 2.0),
                                            AIS_BW, ais::SAMPLE_RATE, AIS_BW, AIS_BW, true);
        vfo->setSnapInterval(1000);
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
    struct LogEntry {
        double time;
        char channel;
        int type;
        uint32_t mmsi;
        std::string nmea;
    };

    static double nowSec() {
        return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    void stopDSP() {
        sink.stop();
        sigpath::vfoManager.deleteVFO(vfo);
        vfo = NULL;
    }

    static void dataHandler(dsp::complex_t* data, int count, void* ctx) {
        AISDecoderModule* _this = (AISDecoderModule*)ctx;
        _this->demod.process((const std::complex<float>*)data, count);
    }

    void handleFrame(ais::Frame& f) {
        double now = nowSec();
        ais::Message m = ais::decode(f.payload, f.bits);
        tracker.handle(m, &f, now);
        auto lines = ais::toNmea(f.payload, f.bits, f.channel, seqId++);
        {
            std::lock_guard<std::mutex> lck(udpMtx);
            if (udp && udp->isOpen()) {
                for (const auto& l : lines) { udp->sendstr(l + "\r\n"); }
            }
        }
        std::lock_guard<std::mutex> lck(logMtx);
        std::string joined;
        for (const auto& l : lines) { joined += (joined.empty() ? "" : " ") + l; }
        log.push_back({ now, f.channel, m.type, m.mmsi, joined });
        if (log.size() > 500) { log.pop_front(); }
        typeCounts[m.type & 63]++;
    }

    void openUdp() {
        std::lock_guard<std::mutex> lck(udpMtx);
        try {
            udp = net::openudp(udpHost, udpPort);
            udpError.clear();
        }
        catch (const std::exception& e) {
            udp.reset();
            udpError = e.what();
            flog::error("AIS: could not open UDP output to {}:{}: {}", udpHost, udpPort, e.what());
        }
    }

    void closeUdp() {
        std::lock_guard<std::mutex> lck(udpMtx);
        if (udp) { udp->close(); }
        udp.reset();
    }

    void save() {
        config.acquire();
        json& c = config.conf[name];
        c["showTable"] = showTable;
        c["showMap"] = showMap;
        c["showLog"] = showLog;
        c["rxValid"] = rxValid;
        c["rxLat"] = rxLat;
        c["rxLon"] = rxLon;
        c["udpEnabled"] = udpEnabled;
        c["udpHost"] = std::string(udpHost);
        c["udpPort"] = udpPort;
        config.release(true);
    }

    std::vector<ais::Vessel> visibleVessels() {
        tracker.expire(nowSec(), 20 * 60.0);   // class B and anchored ships report slowly
        return tracker.snapshot();
    }

    static double distanceKm(double lat1, double lon1, double lat2, double lon2) {
        double p1 = lat1 * PI / 180, p2 = lat2 * PI / 180, dp = p2 - p1, dl = (lon2 - lon1) * PI / 180;
        double a = std::sin(dp / 2) * std::sin(dp / 2) + std::cos(p1) * std::cos(p2) * std::sin(dl / 2) * std::sin(dl / 2);
        return 6371.0 * 2 * std::atan2(std::sqrt(a), std::sqrt(1 - a));
    }

    static void menuHandler(void* ctx) {
        AISDecoderModule* _this = (AISDecoderModule*)ctx;
        float menuWidth = ImGui::GetContentRegionAvail().x;
        if (!_this->enabled) { style::beginDisabled(); }

        if (ImGui::Button(CONCAT("Tune to AIS (162.000 MHz)##ais_tune_", _this->name), ImVec2(menuWidth, 0))) {
            tuner::tune(tuner::TUNER_MODE_NORMAL, _this->name, AIS_CENTER);
        }
        ImGui::TextDisabled("Channels A 161.975 and B 162.025 MHz");

        auto list = _this->visibleVessels();
        int withPos = 0;
        for (const auto& v : list) { withPos += v.hasPosition; }
        ImGui::Text("Stations: %d (%d with position)", (int)list.size(), withPos);
        ImGui::Text("Messages: %llu", (unsigned long long)_this->demod.frames);
        ImGui::Text("Ch A: %.0f dB, %+.0f Hz", (float)_this->demod.chA.levelDb, (float)_this->demod.chA.freqOffsetHz);
        ImGui::Text("Ch B: %.0f dB, %+.0f Hz", (float)_this->demod.chB.levelDb, (float)_this->demod.chB.freqOffsetHz);

        bool changed = false;
        changed |= ImGui::Checkbox(CONCAT("Vessel table##ais_table_", _this->name), &_this->showTable);
        changed |= ImGui::Checkbox(CONCAT("Map##ais_map_", _this->name), &_this->showMap);
        changed |= ImGui::Checkbox(CONCAT("Message log##ais_log_", _this->name), &_this->showLog);

        ImGui::TextUnformatted("Receiver location");
        changed |= ImGui::Checkbox(CONCAT("Use location##ais_rxvalid_", _this->name), &_this->rxValid);
        ImGui::LeftLabel("Lat");
        ImGui::FillWidth();
        if (ImGui::InputDouble(CONCAT("##ais_rxlat_", _this->name), &_this->rxLat, 0, 0, "%.4f")) {
            _this->rxLat = std::clamp(_this->rxLat, -90.0, 90.0);
            changed = true;
        }
        ImGui::LeftLabel("Lon");
        ImGui::FillWidth();
        if (ImGui::InputDouble(CONCAT("##ais_rxlon_", _this->name), &_this->rxLon, 0, 0, "%.4f")) {
            _this->rxLon = std::clamp(_this->rxLon, -180.0, 180.0);
            changed = true;
        }

        ImGui::TextUnformatted("NMEA output (UDP, e.g. OpenCPN)");
        if (ImGui::Checkbox(CONCAT("Send NMEA##ais_udp_", _this->name), &_this->udpEnabled)) {
            if (_this->udpEnabled) { _this->openUdp(); }
            else { _this->closeUdp(); }
            changed = true;
        }
        if (_this->udpEnabled) { style::beginDisabled(); }
        ImGui::LeftLabel("Host");
        ImGui::FillWidth();
        changed |= ImGui::InputText(CONCAT("##ais_udphost_", _this->name), _this->udpHost, sizeof(_this->udpHost));
        ImGui::LeftLabel("Port");
        ImGui::FillWidth();
        if (ImGui::InputInt(CONCAT("##ais_udpport_", _this->name), &_this->udpPort, 0, 0)) {
            _this->udpPort = std::clamp(_this->udpPort, 1, 65535);
            changed = true;
        }
        if (_this->udpEnabled) { style::endDisabled(); }
        if (!_this->udpError.empty()) { ImGui::TextColored(ImVec4(1, 0.4f, 0.4f, 1), "UDP: %s", _this->udpError.c_str()); }

        if (ImGui::Button(CONCAT("Clear##ais_clear_", _this->name), ImVec2(menuWidth, 0))) {
            _this->tracker.clear();
            std::lock_guard<std::mutex> lck(_this->logMtx);
            _this->log.clear();
        }
        if (changed) { _this->save(); }
        if (!_this->enabled) { style::endDisabled(); }
    }

    static void fftRedraw(ImGui::WaterFall::FFTRedrawArgs args, void* ctx) {
        AISDecoderModule* _this = (AISDecoderModule*)ctx;
        if (!_this->enabled) { return; }
        if (_this->showTable) { _this->drawTable(); }
        if (_this->showMap) { _this->drawMap(); }
        if (_this->showLog) { _this->drawLog(); }
    }

    void drawTable() {
        ImGui::SetNextWindowSize(ImVec2(1100, 300), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowBgAlpha(1.0f);
        bool open = true;
        if (ImGui::Begin(CONCAT("Vessels##", name), &open)) {
            auto list = visibleVessels();
            double now = nowSec();
            ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_Resizable | ImGuiTableFlags_ScrollY |
                                    ImGuiTableFlags_Sortable | ImGuiTableFlags_SizingFixedFit;
            if (ImGui::BeginTable(CONCAT("##ais_tbl_", name), 13, flags)) {
                ImGui::TableSetupScrollFreeze(0, 1);
                const char* cols[] = { "MMSI", "Name", "Callsign", "Flag", "Kind", "Type", "Status", "Speed kt", "Course", "Position", "Distance", "Destination", "Seen" };
                for (int i = 0; i < 13; i++) {
                    ImGui::TableSetupColumn(cols[i], (i == 12 ? ImGuiTableColumnFlags_WidthStretch : 0) | (i == 1 ? ImGuiTableColumnFlags_DefaultSort : 0));
                }
                ImGui::TableHeadersRow();
                if (ImGuiTableSortSpecs* specs = ImGui::TableGetSortSpecs()) {
                    if (specs->SpecsCount > 0) {
                        sortCol = specs->Specs[0].ColumnIndex;
                        sortAsc = specs->Specs[0].SortDirection == ImGuiSortDirection_Ascending;
                    }
                }
                auto dist = [&](const ais::Vessel& v) { return (rxValid && v.hasPosition) ? distanceKm(rxLat, rxLon, v.lat, v.lon) : 1e9; };
                std::sort(list.begin(), list.end(), [&](const ais::Vessel& a, const ais::Vessel& b) {
                    auto str = [&](const ais::Vessel& v) -> std::string {
                        switch (sortCol) {
                        case 1: return v.name;
                        case 2: return v.callsign;
                        case 3: return ais::countryForMmsi(v.mmsi);
                        case 4: return ais::stationKind(v.mmsi, v.lastType);
                        case 5: return ais::shipTypeName(v.shipType);
                        case 6: return ais::navStatusName(v.navStatus);
                        case 11: return v.destination;
                        default: return "";
                        }
                    };
                    auto num = [&](const ais::Vessel& v) -> double {
                        switch (sortCol) {
                        case 0: return v.mmsi;
                        case 7: return v.sogKt;
                        case 8: return v.cogDeg;
                        case 9: return v.lat;
                        case 10: return dist(v);
                        case 12: return -v.lastSeen;
                        default: return 0;
                        }
                    };
                    std::string sa = str(a), sb = str(b);
                    if (!sa.empty() || !sb.empty()) {
                        if (sa.empty() != sb.empty()) { return !sa.empty(); }
                        return sortAsc ? sa < sb : sa > sb;
                    }
                    return sortAsc ? num(a) < num(b) : num(a) > num(b);
                });
                for (const auto& v : list) {
                    ImGui::TableNextRow();
                    bool sart = v.mmsi / 1000000 == 970 || v.mmsi / 1000000 == 972 || v.mmsi / 1000000 == 974 || v.navStatus == 14;
                    if (sart) { ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg0, IM_COL32(120, 20, 20, 255)); }
                    ImGui::TableSetColumnIndex(0); ImGui::Text("%09u", v.mmsi);
                    ImGui::TableSetColumnIndex(1); ImGui::TextUnformatted(v.name.c_str());
                    ImGui::TableSetColumnIndex(2); ImGui::TextUnformatted(v.callsign.c_str());
                    ImGui::TableSetColumnIndex(3); ImGui::TextUnformatted(ais::countryForMmsi(v.mmsi));
                    ImGui::TableSetColumnIndex(4); ImGui::TextUnformatted(ais::stationKind(v.mmsi, v.lastType));
                    ImGui::TableSetColumnIndex(5);
                    if (v.aidType >= 0) { ImGui::TextUnformatted(ais::aidTypeName(v.aidType)); }
                    else { ImGui::TextUnformatted(ais::shipTypeName(v.shipType).c_str()); }
                    if (v.lengthM > 0 && ImGui::IsItemHovered()) {
                        ImGui::SetTooltip("%d x %d m%s", v.lengthM, v.beamM, v.draughtM > 0 ? (", draught " + std::to_string(v.draughtM).substr(0, 4) + " m").c_str() : "");
                    }
                    ImGui::TableSetColumnIndex(6); ImGui::TextUnformatted(ais::navStatusName(v.navStatus));
                    ImGui::TableSetColumnIndex(7); if (v.sogKt >= 0) { ImGui::Text("%.1f", v.sogKt); }
                    ImGui::TableSetColumnIndex(8); if (v.cogDeg >= 0) { ImGui::Text("%.0f", v.cogDeg); }
                    ImGui::TableSetColumnIndex(9); if (v.hasPosition) { ImGui::Text("%.4f, %.4f", v.lat, v.lon); }
                    ImGui::TableSetColumnIndex(10);
                    if (rxValid && v.hasPosition) { ImGui::Text("%.1f km", distanceKm(rxLat, rxLon, v.lat, v.lon)); }
                    ImGui::TableSetColumnIndex(11); ImGui::TextUnformatted(v.destination.c_str());
                    ImGui::TableSetColumnIndex(12); ImGui::Text("%.0f s", now - v.lastSeen);
                }
                ImGui::EndTable();
            }
        }
        ImGui::End();
        if (!open) {
            showTable = false;
            save();
        }
    }

    void drawMap() {
        const ImGuiViewport* vp = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(ImVec2(vp->WorkPos.x + vp->WorkSize.x - 640, vp->WorkPos.y + 100), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSize(ImVec2(600, 600), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowBgAlpha(1.0f);
        bool open = true;
        if (ImGui::Begin(CONCAT("AIS Map##", name), &open)) {
            std::vector<ais::Vessel> pos;
            for (auto& v : visibleVessels()) {
                if (v.hasPosition) { pos.push_back(v); }
            }
            if (pos.empty() && !rxValid) {
                ImGui::TextUnformatted("No positions yet.");
                ImGui::TextDisabled("Set your receiver location in the menu to centre the map on it.");
            }
            else {
                double cLat = rxLat, cLon = rxLon;
                if (!rxValid) {
                    cLat = cLon = 0;
                    for (auto& v : pos) {
                        cLat += v.lat;
                        cLon += v.lon;
                    }
                    cLat /= pos.size();
                    cLon /= pos.size();
                }
                double kx = 111.32 * std::cos(cLat * PI / 180), ky = 110.57;
                auto toKm = [&](double lat, double lon) { return ImVec2((float)((lon - cLon) * kx), (float)((lat - cLat) * ky)); };
                double maxKm = 5.0;
                for (auto& v : pos) {
                    ImVec2 k = toKm(v.lat, v.lon);
                    maxKm = std::max(maxKm, (double)std::sqrt(k.x * k.x + k.y * k.y) * 1.15);
                }
                ImGui::SliderFloat(CONCAT("Zoom##ais_zoom_", name), &zoom, 0.25f, 8.0f, "%.2fx");
                maxKm /= zoom;

                ImVec2 origin = ImGui::GetCursorScreenPos(), avail = ImGui::GetContentRegionAvail();
                float radiusPx = std::max(50.0f, std::min(avail.x, avail.y) * 0.5f - 10.0f);
                ImVec2 center(origin.x + avail.x * 0.5f, origin.y + avail.y * 0.5f);
                float scale = (float)(radiusPx / maxKm);
                ImDrawList* dl = ImGui::GetWindowDrawList();
                dl->PushClipRect(origin, ImVec2(origin.x + avail.x, origin.y + avail.y), true);
                dl->AddRectFilled(origin, ImVec2(origin.x + avail.x, origin.y + avail.y), IM_COL32(10, 22, 40, 255));
                double steps[] = { 1, 2, 5, 10, 20, 50, 100 }, step = 100;
                for (double s : steps) {
                    if (maxKm / s <= 4.5) {
                        step = s;
                        break;
                    }
                }
                for (double r = step; r <= maxKm * 1.5; r += step) {
                    dl->AddCircle(center, (float)(r * scale), IM_COL32(40, 80, 130, 255), 96);
                    char t[16];
                    snprintf(t, sizeof(t), "%.0f km", r);
                    dl->AddText(ImVec2(center.x + 3, center.y - (float)(r * scale) + 2), IM_COL32(80, 130, 190, 255), t);
                }
                dl->AddText(ImVec2(center.x + 4, center.y - radiusPx), IM_COL32(80, 130, 190, 255), "N");
                if (rxValid) { dl->AddCircleFilled(center, 4.0f, IM_COL32(255, 255, 255, 255)); }
                auto toPx = [&](double lat, double lon) {
                    ImVec2 k = toKm(lat, lon);
                    return ImVec2(center.x + k.x * scale, center.y - k.y * scale);
                };
                ImVec2 mouse = ImGui::GetMousePos();
                const ais::Vessel* hovered = nullptr;
                for (const auto& v : pos) {
                    std::string kind = ais::stationKind(v.mmsi, v.lastType);
                    ImU32 col = kind == "Class A" ? IM_COL32(80, 220, 120, 255) : kind == "Class B" ? IM_COL32(90, 190, 255, 255) :
                                kind == "Base station" ? IM_COL32(230, 230, 230, 255) : kind == "Aid to navigation" ? IM_COL32(255, 160, 220, 255) :
                                IM_COL32(255, 80, 80, 255);
                    for (size_t i = 1; i < v.trail.size(); i++) {
                        dl->AddLine(toPx(v.trail[i - 1].first, v.trail[i - 1].second), toPx(v.trail[i].first, v.trail[i].second), (col & 0x00FFFFFF) | 0x70000000, 1.5f);
                    }
                    ImVec2 p = toPx(v.lat, v.lon);
                    bool moving = v.sogKt > 0.5 && (v.cogDeg >= 0 || v.headingDeg >= 0);
                    if (kind == "Base station" || kind == "Aid to navigation") {
                        dl->AddRectFilled(ImVec2(p.x - 4, p.y - 4), ImVec2(p.x + 4, p.y + 4), col);
                    }
                    else if (moving) {
                        double a = (v.headingDeg >= 0 ? v.headingDeg : v.cogDeg) * PI / 180;
                        auto rot = [&](float x, float y) {
                            return ImVec2(p.x + (float)(x * std::cos(a) + y * std::sin(a)), p.y + (float)(x * std::sin(a) - y * std::cos(a)));
                        };
                        dl->AddTriangleFilled(rot(0, 9), rot(-4.5f, -6), rot(4.5f, -6), col);
                    }
                    else { dl->AddCircleFilled(p, 4.5f, col); }
                    std::string label = v.name.empty() ? std::to_string(v.mmsi) : v.name;
                    dl->AddText(ImVec2(p.x + 8, p.y - 7), col, label.c_str());
                    if (std::abs(mouse.x - p.x) < 8 && std::abs(mouse.y - p.y) < 8) { hovered = &v; }
                }
                dl->PopClipRect();
                ImGui::Dummy(avail);
                if (hovered && ImGui::IsWindowHovered()) {
                    const auto& v = *hovered;
                    ImGui::BeginTooltip();
                    ImGui::Text("%s  %09u  %s", v.name.c_str(), v.mmsi, ais::countryForMmsi(v.mmsi));
                    ImGui::Text("%s %s", ais::stationKind(v.mmsi, v.lastType), ais::shipTypeName(v.shipType).c_str());
                    if (v.sogKt >= 0) { ImGui::Text("%.1f kt, course %.0f", v.sogKt, v.cogDeg); }
                    if (!v.destination.empty()) { ImGui::Text("To %s", v.destination.c_str()); }
                    ImGui::EndTooltip();
                }
            }
        }
        ImGui::End();
        if (!open) {
            showMap = false;
            save();
        }
    }

    void drawLog() {
        const ImGuiViewport* vp = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(ImVec2(vp->WorkPos.x + 300, vp->WorkPos.y + vp->WorkSize.y - 300), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSize(ImVec2(900, 250), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowBgAlpha(1.0f);
        bool open = true;
        if (ImGui::Begin(CONCAT("AIS Messages##", name), &open)) {
            std::lock_guard<std::mutex> lck(logMtx);
            ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingFixedFit;
            if (ImGui::BeginTable(CONCAT("##ais_log_", name), 4, flags)) {
                ImGui::TableSetupScrollFreeze(0, 1);
                ImGui::TableSetupColumn("Ch");
                ImGui::TableSetupColumn("MMSI");
                ImGui::TableSetupColumn("Message");
                ImGui::TableSetupColumn("NMEA", ImGuiTableColumnFlags_WidthStretch);
                ImGui::TableHeadersRow();
                for (auto it = log.rbegin(); it != log.rend(); ++it) {
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0); ImGui::Text("%c", it->channel);
                    ImGui::TableSetColumnIndex(1); ImGui::Text("%09u", it->mmsi);
                    ImGui::TableSetColumnIndex(2); ImGui::Text("%d %s", it->type, ais::messageTypeName(it->type));
                    ImGui::TableSetColumnIndex(3); ImGui::TextUnformatted(it->nmea.c_str());
                }
                ImGui::EndTable();
            }
        }
        ImGui::End();
        if (!open) {
            showLog = false;
            save();
        }
    }

    std::string name;
    bool enabled = false;
    VFOManager::VFO* vfo = NULL;
    dsp::sink::Handler<dsp::complex_t> sink;
    ais::Demodulator demod;
    ais::VesselTracker tracker;
    EventHandler<ImGui::WaterFall::FFTRedrawArgs> fftRedrawHandler;

    std::mutex logMtx;
    std::deque<LogEntry> log;
    uint64_t typeCounts[64] = {};
    int seqId = 0;

    std::mutex udpMtx;
    std::shared_ptr<net::Socket> udp;
    std::string udpError;
    bool udpEnabled = false;
    char udpHost[128] = "127.0.0.1";
    int udpPort = 10110;

    bool showTable = true, showMap = true, showLog = false;
    bool rxValid = false;
    double rxLat = 50.8, rxLon = -1.2;
    float zoom = 1.0f;
    int sortCol = 1;
    bool sortAsc = true;
};

MOD_EXPORT void _INIT_() {
    std::string root = (std::string)core::args["root"];
    json def = json({});
    config.setPath(root + "/ais_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new AISDecoderModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (AISDecoderModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
