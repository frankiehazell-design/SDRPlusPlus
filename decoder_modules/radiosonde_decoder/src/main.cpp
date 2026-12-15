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
#include <map>
#include <mutex>
#include "sonde/demod.h"
#include "sonde/rs41.h"

// windows.h (pulled in by SDR++ headers) defines min/max macros that break std::min/std::max
#ifdef min
#undef min
#endif
#ifdef max
#undef max
#endif

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "radiosonde_decoder",
    /* Description:     */ "Vaisala RS41 radiosonde decoder (400-406 MHz)",
    /* Author:          */ "frankiehazell-design",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ 1
};

ConfigManager config;

static const double PI = 3.14159265358979323846;

class RadiosondeDecoderModule : public ModuleManager::Instance {
public:
    RadiosondeDecoderModule(std::string name) {
        this->name = name;
        config.acquire();
        if (!config.conf.contains(name)) { config.conf[name] = json({}); }
        json& c = config.conf[name];
        if (c.contains("showWindow")) { showWindow = c["showWindow"]; }
        if (c.contains("rxValid")) { rxValid = c["rxValid"]; }
        if (c.contains("rxLat")) { rxLat = c["rxLat"]; }
        if (c.contains("rxLon")) { rxLon = c["rxLon"]; }
        if (c.contains("rxAlt")) { rxAlt = c["rxAlt"]; }
        config.release();

        demod.onFrame = [this](std::vector<uint8_t>& f) { handleFrame(f); };
        fftRedrawHandler.ctx = this;
        fftRedrawHandler.handler = fftRedraw;
        gui::waterfall.onFFTRedraw.bindHandler(&fftRedrawHandler);
        gui::menu.registerEntry(name, menuHandler, this, this);
        enable();
    }

    ~RadiosondeDecoderModule() {
        gui::menu.removeEntry(name);
        gui::waterfall.onFFTRedraw.unbindHandler(&fftRedrawHandler);
        if (enabled) { stopDSP(); }
    }

    void postInit() {}

    void enable() {
        if (enabled) { return; }
        double bw = gui::waterfall.getBandwidth();
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, std::clamp<double>(0, -bw / 2.0, bw / 2.0),
                                            12000, sonde::SAMPLE_RATE, 12000, 12000, true);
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
    struct Point {
        double lat, lon, alt;
    };

    struct Sonde {
        std::string serial;
        sonde::Rs41Data last;
        std::vector<Point> track;
        std::vector<float> altHistory;
        double maxAlt = -1e9;
        bool burst = false;
        double lastSeen = 0;
        uint64_t frames = 0, corrected = 0;
        sonde::Rs41Calibration cal;
        sonde::Ptu ptu;
        std::string type;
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
        RadiosondeDecoderModule* _this = (RadiosondeDecoderModule*)ctx;
        _this->demod.process((const std::complex<float>*)data, count);
    }

    void handleFrame(std::vector<uint8_t>& frame) {
        sonde::Rs41Data d = sonde::parseRs41(frame);
        if (!d.valid) {
            badFrames++;
            return;
        }
        std::lock_guard<std::mutex> lck(mtx);
        Sonde& s = sondes[d.serial];
        s.serial = d.serial;
        s.frames++;
        if (d.rsCorrected > 0) { s.corrected++; }
        s.lastSeen = nowSec();
        // Calibration arrives one fragment per frame; with it, the PTU counts become weather readings
        if (d.raw.hasCal) { s.cal.add(d.raw.calIndex, d.raw.calFrag); }
        if (s.type.empty()) { s.type = s.cal.sondeType(); }
        if (d.raw.hasPtu && s.cal.complete()) {
            double alt = d.hasGps ? d.altM : (s.last.hasGps ? s.last.altM : NAN);
            sonde::Ptu p = sonde::computePtu(s.cal, d.raw, alt);
            if (p.valid) { s.ptu = p; }
        }
        if (d.hasGps) {
            s.track.push_back({ d.lat, d.lon, d.altM });
            if (s.track.size() > 20000) { s.track.erase(s.track.begin()); }
            s.altHistory.push_back((float)d.altM);
            if (s.altHistory.size() > 20000) { s.altHistory.erase(s.altHistory.begin()); }
            if (d.altM > s.maxAlt) { s.maxAlt = d.altM; }
            // Burst: well below the highest point and falling
            if (!s.burst && s.maxAlt > 5000 && d.altM < s.maxAlt - 300 && d.velUp < -5) { s.burst = true; }
        }
        else if (s.last.hasGps) {
            // Keep the last fix but update the rest
            sonde::Rs41Data keep = s.last;
            keep.frameNumber = d.frameNumber;
            keep.batteryV = d.batteryV;
            keep.sats = d.sats;
            d = keep;
            d.hasGps = true;
        }
        s.last = d;
    }

    void save() {
        config.acquire();
        json& c = config.conf[name];
        c["showWindow"] = showWindow;
        c["rxValid"] = rxValid;
        c["rxLat"] = rxLat;
        c["rxLon"] = rxLon;
        c["rxAlt"] = rxAlt;
        config.release(true);
    }

    // Distance (km), azimuth and elevation (degrees) from the receiver
    void lookAngles(double lat, double lon, double alt, double& distKm, double& az, double& el) {
        double x0, y0, z0, x1, y1, z1;
        sonde::geodeticToEcef(rxLat, rxLon, rxAlt, x0, y0, z0);
        sonde::geodeticToEcef(lat, lon, alt, x1, y1, z1);
        double dx = x1 - x0, dy = y1 - y0, dz = z1 - z0;
        double la = rxLat * PI / 180, lo = rxLon * PI / 180;
        double e = -std::sin(lo) * dx + std::cos(lo) * dy;
        double n = -std::sin(la) * std::cos(lo) * dx - std::sin(la) * std::sin(lo) * dy + std::cos(la) * dz;
        double u = std::cos(la) * std::cos(lo) * dx + std::cos(la) * std::sin(lo) * dy + std::sin(la) * dz;
        distKm = std::sqrt(e * e + n * n) / 1000.0;
        az = std::atan2(e, n) * 180 / PI;
        if (az < 0) { az += 360; }
        el = std::atan2(u, std::sqrt(e * e + n * n)) * 180 / PI;
    }

    static void menuHandler(void* ctx) {
        RadiosondeDecoderModule* _this = (RadiosondeDecoderModule*)ctx;
        float w = ImGui::GetContentRegionAvail().x;
        if (!_this->enabled) { style::beginDisabled(); }
        ImGui::TextWrapped("Tune the VFO onto a sonde in 400-406 MHz (UK launch sites usually use 401-405 MHz).");
        ImGui::Text("Frames: %llu (%llu bad)", (unsigned long long)_this->demod.frames, (unsigned long long)_this->badFrames);
        ImGui::Text("Offset: %+.0f Hz", (float)_this->demod.freqOffsetHz);
        if (ImGui::Checkbox(CONCAT("Show sonde window##sonde_show_", _this->name), &_this->showWindow)) { _this->save(); }
        ImGui::TextUnformatted("Receiver location");
        bool changed = ImGui::Checkbox(CONCAT("Use location##sonde_rx_", _this->name), &_this->rxValid);
        ImGui::LeftLabel("Lat");
        ImGui::FillWidth();
        changed |= ImGui::InputDouble(CONCAT("##sonde_lat_", _this->name), &_this->rxLat, 0, 0, "%.4f");
        ImGui::LeftLabel("Lon");
        ImGui::FillWidth();
        changed |= ImGui::InputDouble(CONCAT("##sonde_lon_", _this->name), &_this->rxLon, 0, 0, "%.4f");
        ImGui::LeftLabel("Alt (m)");
        ImGui::FillWidth();
        changed |= ImGui::InputDouble(CONCAT("##sonde_alt_", _this->name), &_this->rxAlt, 0, 0, "%.0f");
        if (changed) { _this->save(); }
        if (ImGui::Button(CONCAT("Clear##sonde_clear_", _this->name), ImVec2(w, 0))) {
            std::lock_guard<std::mutex> lck(_this->mtx);
            _this->sondes.clear();
        }
        ImGui::TextDisabled("Temperature/humidity need calibration");
        ImGui::TextDisabled("data and are not decoded yet.");
        if (!_this->enabled) { style::endDisabled(); }
    }

    static void fftRedraw(ImGui::WaterFall::FFTRedrawArgs args, void* ctx) {
        RadiosondeDecoderModule* _this = (RadiosondeDecoderModule*)ctx;
        if (!_this->enabled || !_this->showWindow) { return; }
        std::lock_guard<std::mutex> lck(_this->mtx);
        _this->drawWindow();
    }

    void drawWindow() {
        const ImGuiViewport* vp = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(ImVec2(vp->WorkPos.x + vp->WorkSize.x - 760, vp->WorkPos.y + 90), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSize(ImVec2(720, 720), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowBgAlpha(1.0f);
        bool open = true;
        if (ImGui::Begin(CONCAT("Radiosondes##", name), &open)) {
            double now = nowSec();
            if (sondes.empty()) { ImGui::TextUnformatted("No sonde decoded yet."); }
            ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit;
            const Sonde* sel = nullptr;
            if (!sondes.empty() && ImGui::BeginTable(CONCAT("##sonde_tbl_", name), 2, flags)) {
                ImGui::TableSetupColumn("Field", ImGuiTableColumnFlags_WidthFixed, 150);
                ImGui::TableSetupColumn("Value", ImGuiTableColumnFlags_WidthStretch);
                // The most recently heard sonde
                for (const auto& [k, s] : sondes) {
                    if (!sel || s.lastSeen > sel->lastSeen) { sel = &s; }
                }
                const auto& d = sel->last;
                auto row = [&](const char* f, const std::string& v) {
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    ImGui::TextUnformatted(f);
                    ImGui::TableSetColumnIndex(1);
                    ImGui::TextUnformatted(v.c_str());
                };
                char b[160];
                snprintf(b, sizeof(b), "%s  (%s, frame %d)", sel->serial.c_str(), sel->type.empty() ? "RS41" : sel->type.c_str(), d.frameNumber);
                row("Sonde", b);
                if (d.hasGps) {
                    snprintf(b, sizeof(b), "%.5f, %.5f", d.lat, d.lon);
                    row("Position", b);
                    snprintf(b, sizeof(b), "%.0f m  (max %.0f m)%s", d.altM, sel->maxAlt, sel->burst ? "  BURST, descending" : "");
                    row("Altitude", b);
                    double hs = std::hypot(d.velEast, d.velNorth), hd = std::atan2(d.velEast, d.velNorth) * 180 / PI;
                    if (hd < 0) { hd += 360; }
                    snprintf(b, sizeof(b), "%+.1f m/s vertical, %.1f m/s (%.0f km/h) towards %03.0f", d.velUp, hs, hs * 3.6, hd);
                    row("Motion", b);
                    if (rxValid) {
                        double dist, az, el;
                        lookAngles(d.lat, d.lon, d.altM, dist, az, el);
                        snprintf(b, sizeof(b), "%.1f km, azimuth %03.0f, elevation %.1f", dist, az, el);
                        row("From you", b);
                    }
                }
                if (sel->ptu.valid) {
                    const auto& p = sel->ptu;
                    snprintf(b, sizeof(b), "%.1f C", p.tempC);
                    row("Temperature", b);
                    if (p.humidity >= 0) {
                        snprintf(b, sizeof(b), "%.0f %%  (sensor at %.1f C)", p.humidity, p.sensorTempC);
                        row("Humidity", b);
                    }
                    if (p.pressureHpa > 0) {
                        snprintf(b, sizeof(b), "%.1f hPa%s", p.pressureHpa, p.pressureMeasured ? "" : "  (from GPS altitude)");
                        row("Pressure", b);
                    }
                }
                else {
                    snprintf(b, sizeof(b), "receiving calibration, %d of %d fragments", sel->cal.count, sonde::CAL_FRAGMENTS);
                    row("Weather", b);
                }                if (d.gpsWeek > 0) { row("GPS time (UTC)", sonde::gpsToUtc(d.gpsWeek, d.gpsTow)); }
                snprintf(b, sizeof(b), "%d satellites, battery %.1f V", d.sats, d.batteryV);
                row("Status", b);
                snprintf(b, sizeof(b), "%llu frames, %llu repaired by Reed-Solomon, last %.0f s ago", (unsigned long long)sel->frames,
                         (unsigned long long)sel->corrected, now - sel->lastSeen);
                row("Reception", b);
                ImGui::EndTable();
            }
            if (sel && !sel->altHistory.empty()) {
                auto mm = std::minmax_element(sel->altHistory.begin(), sel->altHistory.end());
                float lo = *mm.first, hi = *mm.second, pad = std::max(50.0f, (hi - lo) * 0.1f);
                char lbl[64];
                snprintf(lbl, sizeof(lbl), "Altitude %.0f - %.0f m", lo, hi);
                ImGui::PlotLines(CONCAT("##sonde_alt_plot_", name), sel->altHistory.data(), (int)sel->altHistory.size(), 0, lbl, lo - pad, hi + pad,
                                 ImVec2(ImGui::GetContentRegionAvail().x, 90));
            }
            if (sel && !sel->track.empty()) { drawMap(*sel); }
            if (sondes.size() > 1) {
                ImGui::TextUnformatted("Other sondes:");
                for (const auto& [k, s] : sondes) {
                    if (&s == sel) { continue; }
                    ImGui::Text("  %s  %.0f m, %.0f s ago", s.serial.c_str(), s.last.altM, now - s.lastSeen);
                }
            }
        }
        ImGui::End();
        if (!open) {
            showWindow = false;
            save();
        }
    }

    void drawMap(const Sonde& s) {
        ImVec2 origin = ImGui::GetCursorScreenPos(), avail = ImGui::GetContentRegionAvail();
        if (avail.y < 120) { return; }
        avail.y -= (sondes.size() > 1 ? 20.0f * sondes.size() : 0);
        double cLat = s.track.back().lat, cLon = s.track.back().lon;
        if (rxValid) {
            cLat = (cLat + rxLat) / 2;
            cLon = (cLon + rxLon) / 2;
        }
        double kx = 111.32 * std::cos(cLat * PI / 180), ky = 110.57;
        auto toKm = [&](double lat, double lon) { return ImVec2((float)((lon - cLon) * kx), (float)((lat - cLat) * ky)); };
        double maxKm = 2;
        for (const auto& p : s.track) {
            ImVec2 k = toKm(p.lat, p.lon);
            maxKm = std::max(maxKm, (double)std::max(std::abs(k.x), std::abs(k.y)) * 1.2);
        }
        if (rxValid) {
            ImVec2 k = toKm(rxLat, rxLon);
            maxKm = std::max(maxKm, (double)std::max(std::abs(k.x), std::abs(k.y)) * 1.2);
        }
        float half = std::min(avail.x, avail.y) * 0.5f - 6;
        ImVec2 c(origin.x + avail.x * 0.5f, origin.y + avail.y * 0.5f);
        float scale = (float)(half / maxKm);
        auto toPx = [&](double lat, double lon) {
            ImVec2 k = toKm(lat, lon);
            return ImVec2(c.x + k.x * scale, c.y - k.y * scale);
        };
        ImDrawList* dl = ImGui::GetWindowDrawList();
        dl->PushClipRect(origin, ImVec2(origin.x + avail.x, origin.y + avail.y), true);
        dl->AddRectFilled(origin, ImVec2(origin.x + avail.x, origin.y + avail.y), IM_COL32(16, 20, 30, 255));
        // Track coloured by altitude: blue low, white high
        for (size_t i = 1; i < s.track.size(); i++) {
            float t = (float)std::clamp(s.track[i].alt / std::max(1000.0, s.maxAlt), 0.0, 1.0);
            ImU32 col = IM_COL32((int)(60 + 195 * t), (int)(140 + 115 * t), 255, 255);
            dl->AddLine(toPx(s.track[i - 1].lat, s.track[i - 1].lon), toPx(s.track[i].lat, s.track[i].lon), col, 2.0f);
        }
        ImVec2 p = toPx(s.track.back().lat, s.track.back().lon);
        dl->AddCircleFilled(p, 5, s.burst ? IM_COL32(255, 90, 90, 255) : IM_COL32(255, 220, 80, 255));
        dl->AddText(ImVec2(p.x + 8, p.y - 7), IM_COL32(255, 220, 80, 255), s.serial.c_str());
        ImVec2 start = toPx(s.track.front().lat, s.track.front().lon);
        dl->AddCircle(start, 4, IM_COL32(180, 180, 180, 255));
        if (rxValid) {
            ImVec2 r = toPx(rxLat, rxLon);
            dl->AddCircleFilled(r, 4, IM_COL32(255, 255, 255, 255));
            dl->AddText(ImVec2(r.x + 6, r.y - 7), IM_COL32(255, 255, 255, 255), "You");
        }
        char sc[32];
        snprintf(sc, sizeof(sc), "%.1f km across", maxKm * 2);
        dl->AddText(ImVec2(origin.x + 6, origin.y + avail.y - 18), IM_COL32(150, 150, 170, 255), sc);
        dl->PopClipRect();
        ImGui::Dummy(avail);
    }

    std::string name;
    bool enabled = false;
    VFOManager::VFO* vfo = NULL;
    dsp::sink::Handler<dsp::complex_t> sink;
    sonde::Rs41Demod demod;
    EventHandler<ImGui::WaterFall::FFTRedrawArgs> fftRedrawHandler;

    std::mutex mtx;
    std::map<std::string, Sonde> sondes;
    std::atomic<uint64_t> badFrames { 0 };

    bool showWindow = true;
    bool rxValid = false;
    double rxLat = 51.5, rxLon = -0.12, rxAlt = 50;
};

MOD_EXPORT void _INIT_() {
    std::string root = (std::string)core::args["root"];
    json def = json({});
    config.setPath(root + "/radiosonde_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new RadiosondeDecoderModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (RadiosondeDecoderModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
