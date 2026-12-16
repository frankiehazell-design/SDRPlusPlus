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
#include <ctime>
#include <deque>
#include <map>
#include <mutex>
#include "ism/devices.h"
#include "ism/fsk.h"
#include <cmath>
#include "ism/pulse.h"

// windows.h (pulled in by SDR++ headers) defines min/max macros that break std::min/std::max
#ifdef min
#undef min
#endif
#ifdef max
#undef max
#endif

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "ism_decoder",
    /* Description:     */ "433/868 MHz OOK and FSK sensor and remote decoder with a pulse analyser",
    /* Author:          */ "frankiehazell-design",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ 1
};

ConfigManager config;

class IsmDecoderModule : public ModuleManager::Instance {
public:
    IsmDecoderModule(std::string name) {
        this->name = name;
        config.acquire();
        if (!config.conf.contains(name)) { config.conf[name] = json({}); }
        json& c = config.conf[name];
        if (c.contains("showWindow")) { showWindow = c["showWindow"]; }
        if (c.contains("showUnknown")) { showUnknown = c["showUnknown"]; }
        if (c.contains("thresholdDb")) { thresholdDb = c["thresholdDb"]; }
        config.release();

        det.thresholdDb = thresholdDb;
        det.onPacket = [this](const ism::Packet& p) { handlePacket(p); };
        fsk.thresholdDb = thresholdDb;
        fsk.onBurst = [this](const ism::FskBurst& b) { handleFsk(b); };
        fftRedrawHandler.ctx = this;
        fftRedrawHandler.handler = fftRedraw;
        gui::waterfall.onFFTRedraw.bindHandler(&fftRedrawHandler);
        gui::menu.registerEntry(name, menuHandler, this, this);
        enable();
    }

    ~IsmDecoderModule() {
        gui::menu.removeEntry(name);
        gui::waterfall.onFFTRedraw.unbindHandler(&fftRedrawHandler);
        if (enabled) { stopDSP(); }
    }

    void postInit() {}

    void enable() {
        if (enabled) { return; }
        double bw = gui::waterfall.getBandwidth();
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, std::clamp<double>(0, -bw / 2.0, bw / 2.0),
                                            200000, ism::SAMPLE_RATE, 200000, 200000, true);
        vfo->setSnapInterval(10000);
        det.reset();
        fsk.reset();
        remotes.reset();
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
    struct PacketLog {
        std::string clock;
        double freqMHz, snrDb;
        ism::Analysis a;
        std::string decoded;
        ism::RemoteBurst burst;
        double seen = 0;
    };
    struct Sensor {
        ism::Reading last;
        double freqMHz = 0, snrDb = 0, lastSeen = 0;
        int count = 0;
    };

    static double nowSec() {
        return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    static std::string clockNow() {
        time_t t = time(nullptr);
        tm lt;
#ifdef _WIN32
        localtime_s(&lt, &t);
#else
        localtime_r(&t, &lt);
#endif
        char b[16];
        strftime(b, sizeof(b), "%H:%M:%S", &lt);
        return b;
    }

    void stopDSP() {
        sink.stop();
        sigpath::vfoManager.deleteVFO(vfo);
        vfo = NULL;
    }

    static void dataHandler(dsp::complex_t* data, int count, void* ctx) {
        IsmDecoderModule* _this = (IsmDecoderModule*)ctx;
        _this->det.process((const std::complex<float>*)data, count);
        _this->fsk.process((const std::complex<float>*)data, count);
    }

    void handleFsk(const ism::FskBurst& b) {
        ism::Analysis a;
        a.coding = ism::Coding::FSK;
        a.shortUs = b.bitUs;
        a.gapShortUs = (int)std::lround(b.deviationHz / 1000.0);   // shown as the deviation in kHz
        ism::Bits row;
        row.b = b.bits;
        a.rows.push_back(row);
        auto readings = ism::decodeFskDevices(b);
        // Decoded sensors also repeat frames. Track them so their repeats stay grouped, but report only unknowns.
        auto remote = remotes.add(b);
        ism::RemoteBurst burst;
        if (readings.empty() && remote.repeats >= 2) {
            burst = { remote.bits, remote.repeats, remote.bitUs, true, remote.deviationHz, remote.newPress };
        }
        record(a, readings, b.freqOffsetHz, b.snrDb, burst);
    }

    void handlePacket(const ism::Packet& p) {
        auto a = ism::analyse(p);
        auto readings = ism::decodeDevices(a);
        auto burst = ism::remoteBurst(p);
        if (!readings.empty() && readings.front().model != "EV1527 / PT2262") { burst = {}; }
        record(a, readings, p.freqOffsetHz, p.snrDb, burst);
    }

    void record(const ism::Analysis& a, const std::vector<ism::Reading>& readings, double offsetHz, double snrDb,
                ism::RemoteBurst burst = {}) {
        packets++;
        ism::Packet p;
        p.snrDb = snrDb;
        double f = (gui::waterfall.getCenterFrequency() + sigpath::vfoManager.getOffset(name) + offsetHz) / 1e6;
        std::lock_guard<std::mutex> lck(mtx);
        std::string dec;
        for (const auto& r : readings) {
            decoded++;
            std::string key = r.model + "|" + r.id + "|" + std::to_string(r.channel);
            Sensor& s = sensors[key];
            s.last = r;
            s.freqMHz = f;
            s.snrDb = p.snrDb;
            s.lastSeen = nowSec();
            s.count++;
            if (!dec.empty()) { dec += ", "; }
            dec += r.model + " " + r.id;
        }
        if (burst.repeats) {
            const char* family = !readings.empty() ? "EV1527 / PT2262" : burst.fsk ? "Possible FSK remote" : "Possible remote";
            if (readings.empty()) { dec = family; }
            char summary[200];
            if (burst.fsk) {
                snprintf(summary, sizeof(summary), "%s   %.5f MHz   %.1f dB SNR   %d bits x %d   %d us/bit   +-%.0f kHz",
                         family, f, snrDb, burst.symbols, burst.repeats, burst.periodUs, burst.deviationHz / 1000.0);
            }
            else {
                snprintf(summary, sizeof(summary), "%s   %.5f MHz   %.1f dB SNR   %d symbols x %d   %d us/symbol",
                         family, f, snrDb, burst.symbols, burst.repeats, burst.periodUs);
            }
            lastRemote = clockNow() + "   " + summary;
            if (burst.newPress) { remoteCount++; }
            if (burst.fsk && burst.newPress) {
                // The first frame of a press was logged before it could be matched. Hide its bits too.
                for (auto& l : log) {
                    if (nowSec() - l.seen > 1.0) { break; }
                    if (l.a.coding == ism::Coding::FSK && l.decoded.empty() && std::fabs(l.freqMHz - f) < 0.02) {
                        l.decoded = dec;
                        l.burst = burst;
                        l.burst.repeats = 1;
                        l.a.rows.clear();
                    }
                }
            }
        }
        if (readings.empty() && !burst.repeats && !showUnknown) { return; }
        log.push_front({ clockNow(), f, p.snrDb, a, dec, burst, nowSec() });
        if (log.size() > 500) { log.pop_back(); }
    }

    void save() {
        config.acquire();
        json& c = config.conf[name];
        c["showWindow"] = showWindow;
        c["showUnknown"] = showUnknown;
        c["thresholdDb"] = thresholdDb;
        config.release(true);
    }

    static void menuHandler(void* ctx) {
        IsmDecoderModule* _this = (IsmDecoderModule*)ctx;
        float w = ImGui::GetContentRegionAvail().x;
        if (!_this->enabled) { style::beginDisabled(); }
        if (ImGui::Button(CONCAT("433.92 MHz##ism_433_", _this->name), ImVec2(w / 3 - 4, 0))) { tuner::tune(tuner::TUNER_MODE_NORMAL, _this->name, 433.92e6); }
        ImGui::SameLine();
        if (ImGui::Button(CONCAT("868.3 MHz##ism_868_", _this->name), ImVec2(w / 3 - 4, 0))) { tuner::tune(tuner::TUNER_MODE_NORMAL, _this->name, 868.3e6); }
        ImGui::SameLine();
        if (ImGui::Button(CONCAT("315 MHz##ism_315_", _this->name), ImVec2(w / 3 - 4, 0))) { tuner::tune(tuner::TUNER_MODE_NORMAL, _this->name, 315.0e6); }
        ImGui::TextWrapped("Key fobs and garage remotes send short bursts. Stay on the device frequency while testing your remote.");
        ImGui::LeftLabel("Threshold (dB)");
        ImGui::FillWidth();
        if (ImGui::SliderFloat(CONCAT("##ism_thr_", _this->name), &_this->thresholdDb, 3.0f, 20.0f, "%.0f")) {
            _this->det.thresholdDb = _this->thresholdDb;
            _this->fsk.thresholdDb = _this->thresholdDb;
            _this->save();
        }
        ImGui::Text("Noise floor: %.1f dB", _this->det.noiseDb());
        ImGui::Text("Packets: %llu, decoded: %llu", (unsigned long long)_this->packets, (unsigned long long)_this->decoded);
        if (ImGui::Checkbox(CONCAT("Show sensors and remotes##ism_show_", _this->name), &_this->showWindow)) { _this->save(); }
        if (ImGui::Checkbox(CONCAT("Log unknown packets##ism_unk_", _this->name), &_this->showUnknown)) { _this->save(); }
        if (ImGui::Button(CONCAT("Clear##ism_clear_", _this->name), ImVec2(w, 0))) {
            std::lock_guard<std::mutex> lck(_this->mtx);
            _this->log.clear();
            _this->sensors.clear();
            _this->lastRemote.clear();
            _this->remoteCount = 0;
        }
        ImGui::TextDisabled("OOK: Nexus, Prologue, EV1527. FSK (868 MHz): Fine Offset WH31E, LaCrosse TX29/TX35, Bresser 5-in-1/6-in-1.");
        if (!_this->enabled) { style::endDisabled(); }
    }

    static void fftRedraw(ImGui::WaterFall::FFTRedrawArgs args, void* ctx) {
        IsmDecoderModule* _this = (IsmDecoderModule*)ctx;
        if (!_this->enabled || !_this->showWindow) { return; }
        std::lock_guard<std::mutex> lck(_this->mtx);
        _this->drawWindow();
    }

    static void heading(const char* t) {
        ImGui::Spacing();
        ImGui::TextUnformatted(t);
        ImGui::Separator();
    }

    void drawWindow() {
        const ImGuiViewport* vp = ImGui::GetMainViewport();
        const float w = (std::min)(960.0f, vp->WorkSize.x - 32);
        ImGui::SetNextWindowPos(ImVec2(vp->WorkPos.x + vp->WorkSize.x - w - 16, vp->WorkPos.y + 90), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSize(ImVec2(w, (std::min)(600.0f, vp->WorkSize.y - 106)), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowBgAlpha(1.0f);
        bool open = true;
        if (ImGui::Begin(CONCAT("ISM sensors and remotes##", name), &open)) {
            ImGui::Text("Remote activity  |  %llu bursts", (unsigned long long)remoteCount);
            if (lastRemote.empty()) { ImGui::TextDisabled("Waiting for repeated remote frames (pulse-width or FSK)"); }
            else { ImGui::TextWrapped("%s", lastRemote.c_str()); }
            ImGui::TextDisabled("Key fobs, garage remotes, doorbells and sensors can share a format.");
            heading("Devices");
            drawSensors();
            heading("Packets");
            drawLog();
        }
        ImGui::End();
        if (!open) {
            showWindow = false;
            save();
        }
    }

    void drawSensors() {
        if (sensors.empty()) {
            ImGui::TextDisabled("No known device decoded yet.");
            return;
        }
        std::vector<const Sensor*> list;
        for (const auto& [k, s] : sensors) { list.push_back(&s); }
        std::sort(list.begin(), list.end(), [](const Sensor* a, const Sensor* b) { return a->lastSeen > b->lastSeen; });
        double now = nowSec();
        ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_ScrollY;
        float h = std::min(30.0f + 24.0f * list.size(), 220.0f);
        if (ImGui::BeginTable(CONCAT("##ism_sensors_", name), 9, flags, ImVec2(0, h))) {
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableSetupColumn("Model", ImGuiTableColumnFlags_WidthFixed, 120);
            ImGui::TableSetupColumn("ID", ImGuiTableColumnFlags_WidthFixed, 60);
            ImGui::TableSetupColumn("Ch", ImGuiTableColumnFlags_WidthFixed, 24);
            ImGui::TableSetupColumn("Temp", ImGuiTableColumnFlags_WidthFixed, 64);
            ImGui::TableSetupColumn("Humidity", ImGuiTableColumnFlags_WidthFixed, 64);
            ImGui::TableSetupColumn("Battery", ImGuiTableColumnFlags_WidthFixed, 56);
            ImGui::TableSetupColumn("Freq (MHz)", ImGuiTableColumnFlags_WidthFixed, 80);
            ImGui::TableSetupColumn("Seen", ImGuiTableColumnFlags_WidthFixed, 110);
            ImGui::TableSetupColumn("Details", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableHeadersRow();
            for (const Sensor* s : list) {
                const auto& r = s->last;
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::TextUnformatted(r.model.c_str());
                ImGui::TableSetColumnIndex(1);
                ImGui::TextUnformatted(r.id.c_str());
                ImGui::TableSetColumnIndex(2);
                if (r.channel >= 0) { ImGui::Text("%d", r.channel); }
                ImGui::TableSetColumnIndex(3);
                if (r.hasTemp) { ImGui::Text("%.1f C", r.tempC); }
                ImGui::TableSetColumnIndex(4);
                if (r.hasHumidity) { ImGui::Text("%d %%", r.humidity); }
                ImGui::TableSetColumnIndex(5);
                if (r.hasBattery) {
                    if (r.batteryOk) { ImGui::TextUnformatted("OK"); }
                    else { ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f), "LOW"); }
                }
                ImGui::TableSetColumnIndex(6);
                ImGui::Text("%.3f", s->freqMHz);
                ImGui::TableSetColumnIndex(7);
                ImGui::Text("%dx, %.0f s ago", s->count, now - s->lastSeen);
                ImGui::TableSetColumnIndex(8);
                ImGui::TextUnformatted(r.extra.c_str());
            }
            ImGui::EndTable();
        }
    }

    void drawLog() {
        ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_ScrollY;
        if (ImGui::BeginTable(CONCAT("##ism_log_", name), 6, flags, ImVec2(0, std::max(120.0f, ImGui::GetContentRegionAvail().y)))) {
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableSetupColumn("Time", ImGuiTableColumnFlags_WidthFixed, 64);
            ImGui::TableSetupColumn("Freq (MHz)", ImGuiTableColumnFlags_WidthFixed, 80);
            ImGui::TableSetupColumn("SNR", ImGuiTableColumnFlags_WidthFixed, 40);
            ImGui::TableSetupColumn("Coding", ImGuiTableColumnFlags_WidthFixed, 190);
            ImGui::TableSetupColumn("Device", ImGuiTableColumnFlags_WidthFixed, 150);
            ImGui::TableSetupColumn("Frame details", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableHeadersRow();
            for (const auto& l : log) {
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::TextUnformatted(l.clock.c_str());
                ImGui::TableSetColumnIndex(1);
                ImGui::Text("%.3f", l.freqMHz);
                ImGui::TableSetColumnIndex(2);
                ImGui::Text("%.0f", l.snrDb);
                ImGui::TableSetColumnIndex(3);
                const auto& a = l.a;
                if (a.coding == ism::Coding::PWM) { ImGui::Text("PWM %d/%d us", a.shortUs, a.longUs); }
                else if (a.coding == ism::Coding::PPM) { ImGui::Text("PPM %d us, gaps %d/%d", a.shortUs, a.gapShortUs, a.gapLongUs); }
                else if (a.coding == ism::Coding::Manchester) { ImGui::Text("Manchester ~%d us", (a.shortUs + a.gapShortUs) / 2); }
                else if (a.coding == ism::Coding::FSK) { ImGui::Text("FSK %d us, +-%d kHz", a.shortUs, a.gapShortUs); }
                else { ImGui::TextDisabled("unknown"); }
                ImGui::TableSetColumnIndex(4);
                if (l.decoded.empty()) { ImGui::TextDisabled("unknown"); }
                else { ImGui::TextUnformatted(l.decoded.c_str()); }
                ImGui::TableSetColumnIndex(5);
                if (l.burst.repeats && l.burst.fsk) {
                    ImGui::Text("%d bits x %d, %d us/bit, +-%.0f kHz", l.burst.symbols, l.burst.repeats, l.burst.periodUs,
                                l.burst.deviationHz / 1000.0);
                    continue;
                }
                if (l.burst.repeats) {
                    ImGui::Text("%d symbols x %d, %d us/symbol", l.burst.symbols, l.burst.repeats, l.burst.periodUs);
                    continue;
                }
                std::string rows;
                for (size_t i = 0; i < a.rows.size() && i < 3; i++) {
                    if (i) { rows += "  "; }
                    rows += "{" + std::to_string(a.rows[i].b.size()) + "} " + a.rows[i].hex();
                }
                if (a.rows.size() > 3) { rows += "  (+" + std::to_string(a.rows.size() - 3) + " rows)"; }
                ImGui::TextUnformatted(rows.c_str());
            }
            ImGui::EndTable();
        }
    }

    std::string name;
    bool enabled = false;
    VFOManager::VFO* vfo = NULL;
    dsp::sink::Handler<dsp::complex_t> sink;
    ism::OokDetector det;
    ism::FskDetector fsk;
    ism::FskRemoteTracker remotes;   // used on the DSP thread only
    EventHandler<ImGui::WaterFall::FFTRedrawArgs> fftRedrawHandler;

    std::mutex mtx;
    std::deque<PacketLog> log;
    std::string lastRemote;
    uint64_t remoteCount = 0;
    std::map<std::string, Sensor> sensors;
    std::atomic<uint64_t> packets { 0 }, decoded { 0 };

    bool showWindow = true, showUnknown = true;
    float thresholdDb = 6.0f;
};

MOD_EXPORT void _INIT_() {
    std::string root = (std::string)core::args["root"];
    json def = json({});
    config.setPath(root + "/ism_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new IsmDecoderModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (IsmDecoderModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
