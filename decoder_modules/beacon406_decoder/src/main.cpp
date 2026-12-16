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
#include <atomic>
#include <cmath>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <vector>
#include "beacon/beacon.h"

#ifdef min
#undef min
#endif
#ifdef max
#undef max
#endif

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "beacon406_decoder",
    /* Description:     */ "COSPAS-SARSAT 406 MHz distress beacon decoder",
    /* Author:          */ "frankiehazell-design",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ -1
};

ConfigManager config;

class Beacon406Module : public ModuleManager::Instance {
public:
    Beacon406Module(std::string name) {
        this->name = name;
        config.acquire();
        if (!config.conf.contains(name)) { config.conf[name] = json({}); }
        json& c = config.conf[name];
        if (c.contains("showWindow")) { showWindow = c["showWindow"]; }
        if (c.contains("log")) { logToFile = c["log"].get<bool>(); }
        config.release();

        rx.onMessage = [this](const beacon::Message& m) { addMessage(m); };
        fftRedrawHandler.ctx = this;
        fftRedrawHandler.handler = fftRedraw;
        gui::waterfall.onFFTRedraw.bindHandler(&fftRedrawHandler);
        gui::menu.registerEntry(name, menuHandler, this, this);
        enable();
    }

    ~Beacon406Module() {
        gui::menu.removeEntry(name);
        gui::waterfall.onFFTRedraw.unbindHandler(&fftRedrawHandler);
        disable();
    }

    void postInit() {}

    void enable() {
        if (enabled) { return; }
        double bw = gui::waterfall.getBandwidth();
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, std::clamp<double>(0, -bw / 2.0, bw / 2.0), 100000,
                                            beacon::IQ_RATE, 100000, 100000, true);
        {
            std::lock_guard<std::mutex> lck(rxMtx);
            rx.reset();
        }
        sink.init(vfo->output, dataHandler, this);
        sink.start();
        enabled = true;
    }

    void disable() {
        if (!enabled) { return; }
        sink.stop();
        sigpath::vfoManager.deleteVFO(vfo);
        vfo = NULL;
        enabled = false;
    }

    bool isEnabled() { return enabled; }

private:
    struct Entry {
        std::string date, time;
        double freqMHz;   // absolute, if the VFO position was known
        beacon::Message msg;
    };

    static void dataHandler(dsp::complex_t* data, int count, void* ctx) {
        Beacon406Module* _this = (Beacon406Module*)ctx;
        std::lock_guard<std::mutex> lck(_this->rxMtx);
        _this->rx.process((const beacon::cf*)data, count);
    }

    static std::string nowText(const char* fmt) {
        time_t t = time(nullptr);
        tm g;
#ifdef _WIN32
        gmtime_s(&g, &t);
#else
        gmtime_r(&t, &g);
#endif
        char b[64];
        strftime(b, sizeof(b), fmt, &g);
        return b;
    }

    static std::string position(const beacon::Message& m) {
        if (!m.hasPosition) { return ""; }
        char b[96];
        snprintf(b, sizeof(b), "%.4f%c %.4f%c", std::abs(m.lat), m.lat < 0 ? 'S' : 'N', std::abs(m.lon), m.lon < 0 ? 'W' : 'E');
        return b;
    }

    static std::string kind(const beacon::Message& m) {
        if (m.selfTest) { return "Self-test"; }
        if (m.testProtocol) { return "Test coded"; }
        return "ALERT";
    }

    // DSP thread (rxMtx held)
    void addMessage(const beacon::Message& m) {
        double f = vfoCentre.load() + m.freqHz;
        Entry e{ nowText("%Y-%m-%d"), nowText("%H:%M:%S"), f / 1e6, m };
        {
            std::lock_guard<std::mutex> lck(msgMtx);
            if (logToFile && logQueue.size() < 500) { logQueue.push_back(e); }
            msgs.push_front(e);
            if (msgs.size() > 500) { msgs.pop_back(); }
            total++;
            if (!m.selfTest && !m.testProtocol) { alerts++; }
        }
        flog::info("406 MHz beacon: {} {} {} country {} {}", kind(m), m.hexId, m.protocol, m.country, position(m));
    }

    void flushLog() {
        std::vector<Entry> todo;
        {
            std::lock_guard<std::mutex> lck(msgMtx);
            if (logQueue.empty()) { return; }
            todo.swap(logQueue);
        }
        std::string dir = (std::string)core::args["root"] + "/beacon406";
        std::error_code ec;
        std::filesystem::create_directories(dir, ec);
        std::string path = dir + "/beacon_log.csv";
        bool fresh = !std::filesystem::exists(path, ec);
        std::ofstream f(path, std::ios::app | std::ios::binary);
        if (!f) { return; }
        if (fresh) { f << "utc_date,utc_time,kind,hex_id,protocol,country,beacon_type,identity,lat,lon,position_note,freq_mhz,bch1_fixed,bch2_fixed\n"; }
        auto q = [](std::string s) {
            std::replace(s.begin(), s.end(), '"', '\'');
            return "\"" + s + "\"";
        };
        for (const auto& e : todo) {
            const auto& m = e.msg;
            char pos[64] = ",";
            if (m.hasPosition) { snprintf(pos, sizeof(pos), "%.5f,%.5f", m.lat, m.lon); }
            char fr[32];
            snprintf(fr, sizeof(fr), "%.4f", e.freqMHz);
            f << e.date << "," << e.time << "," << kind(m) << "," << m.hexId << "," << q(m.protocol) << "," << m.country << ","
              << q(m.beaconType) << "," << q(m.identity) << "," << pos << "," << q(m.positionNote) << "," << fr << "," << m.bch1Errors << ","
              << m.bch2Errors << "\n";
        }
    }

    void save() {
        config.acquire();
        json& c = config.conf[name];
        c["showWindow"] = showWindow;
        c["log"] = logToFile.load();
        config.release(true);
    }

    static void menuHandler(void* ctx) {
        Beacon406Module* _this = (Beacon406Module*)ctx;
        float w = ImGui::GetContentRegionAvail().x;
        if (!_this->enabled) { style::beginDisabled(); }
        if (ImGui::Button(CONCAT("Tune 406.0-406.1 MHz##b406_tune_", _this->name), ImVec2(w, 0))) {
            tuner::tune(tuner::TUNER_MODE_NORMAL, _this->name, 406050000.0);
        }
        {
            std::lock_guard<std::mutex> lck(_this->rxMtx);
            if (_this->rx.receiving()) { ImGui::TextColored(ImVec4(0.3f, 1.0f, 0.4f, 1.0f), "Receiving a burst..."); }
            else { ImGui::TextDisabled("Listening (bursts every ~50 s)"); }
            ImGui::Text("Carriers %d, decoded %d", _this->rx.bursts, _this->rx.decoded);
        }
        {
            std::lock_guard<std::mutex> lck(_this->msgMtx);
            ImGui::Text("Messages %d", _this->total);
            if (_this->alerts) {
                ImGui::SameLine();
                ImGui::TextColored(ImVec4(1.0f, 0.3f, 0.3f, 1.0f), "Not test-coded %d", _this->alerts);
            }
        }
        if (ImGui::Checkbox(CONCAT("Show messages##b406_show_", _this->name), &_this->showWindow)) { _this->save(); }
        bool log = _this->logToFile;
        if (ImGui::Checkbox(CONCAT("Log to beacon406/beacon_log.csv##b406_log_", _this->name), &log)) {
            _this->logToFile = log;
            _this->save();
        }
        ImGui::TextDisabled("Receive only. A real alert is already\nbeing handled by the rescue services:\ndon't act on it yourself.");
        if (!_this->enabled) { style::endDisabled(); }
    }

    static void fftRedraw(ImGui::WaterFall::FFTRedrawArgs args, void* ctx) {
        Beacon406Module* _this = (Beacon406Module*)ctx;
        if (!_this->enabled) { return; }
        // Every frame, so the frequency stays right whether or not the menu entry is open
        if (_this->vfo) { _this->vfoCentre = gui::waterfall.getCenterFrequency() + _this->vfo->getOffset(); }
        _this->flushLog();
        if (_this->showWindow) { _this->drawWindow(); }
    }

    void drawWindow() {
        const auto* vp = ImGui::GetMainViewport();
        const float w = (std::min)(1000.0f, vp->WorkSize.x - 24);
        const float h = (std::min)(300.0f, vp->WorkSize.y * 0.36f);
        ImGui::SetNextWindowPos(ImVec2(vp->WorkPos.x + vp->WorkSize.x - w - 12, vp->WorkPos.y + vp->WorkSize.y - h - 72), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSize(ImVec2(w,h), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowBgAlpha(1.0f);
        bool open = true;
        if (ImGui::Begin(CONCAT("406 MHz beacons##", name), &open)) {
            if (ImGui::Button(CONCAT("Clear##b406_clear_", name))) {
                std::lock_guard<std::mutex> lck(msgMtx);
                msgs.clear();
                total = alerts = 0;
            }
            ImGui::SameLine();
            ImGui::TextDisabled("Newest first, times UTC. Red = not test-coded. Self-tests are single bursts from a beacon's test button.");
            ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_Resizable;
            if (ImGui::BeginTable(CONCAT("##b406_table_", name), 8, flags)) {
                ImGui::TableSetupScrollFreeze(0, 1);
                ImGui::TableSetupColumn("Time", ImGuiTableColumnFlags_WidthFixed, 60);
                ImGui::TableSetupColumn("Kind", ImGuiTableColumnFlags_WidthFixed, 75);
                ImGui::TableSetupColumn("15 hex ID", ImGuiTableColumnFlags_WidthFixed, 130);
                ImGui::TableSetupColumn("Country", ImGuiTableColumnFlags_WidthFixed, 120);
                ImGui::TableSetupColumn("Protocol", ImGuiTableColumnFlags_WidthStretch);
                ImGui::TableSetupColumn("Position", ImGuiTableColumnFlags_WidthFixed, 170);
                ImGui::TableSetupColumn("MHz", ImGuiTableColumnFlags_WidthFixed, 75);
                ImGui::TableSetupColumn("Check", ImGuiTableColumnFlags_WidthFixed, 45);
                ImGui::TableHeadersRow();
                std::lock_guard<std::mutex> lck(msgMtx);
                for (const auto& e : msgs) {
                    const auto& m = e.msg;
                    bool alert = !m.selfTest && !m.testProtocol;
                    ImGui::TableNextRow();
                    ImGui::PushStyleColor(ImGuiCol_Text, alert ? ImVec4(1.0f, 0.35f, 0.35f, 1.0f) : ImGui::GetStyleColorVec4(ImGuiCol_Text));
                    ImGui::TableSetColumnIndex(0);
                    ImGui::TextUnformatted(e.time.c_str());
                    ImGui::TableSetColumnIndex(1);
                    ImGui::TextUnformatted(kind(m).c_str());
                    ImGui::TableSetColumnIndex(2);
                    ImGui::TextUnformatted(m.hexId.c_str());
                    ImGui::TableSetColumnIndex(3);
                    std::string c = std::to_string(m.country);
                    std::string cn = beacon::countryName(m.country);
                    if (!cn.empty()) { c += " " + cn; }
                    ImGui::TextUnformatted(c.c_str());
                    ImGui::TableSetColumnIndex(4);
                    std::string p = m.protocol;
                    if (!m.beaconType.empty()) { p += " - " + m.beaconType; }
                    if (!m.identity.empty()) { p += ", " + m.identity; }
                    if (m.homing121) { p += ", 121.5 MHz homing"; }
                    ImGui::TextWrapped("%s", p.c_str());
                    ImGui::TableSetColumnIndex(5);
                    ImGui::TextUnformatted(position(m).c_str());
                    if (m.hasPosition && ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", m.positionNote.c_str()); }
                    ImGui::TableSetColumnIndex(6);
                    ImGui::Text("%.4f", e.freqMHz);
                    ImGui::TableSetColumnIndex(7);
                    ImGui::Text("%d/%d", m.bch1Errors, m.bch2Errors);
                    if (ImGui::IsItemHovered()) {
                        ImGui::SetTooltip("Bits corrected by BCH-1 / BCH-2 (-1: short message, or the second field failed its check)");
                    }
                    ImGui::PopStyleColor();
                }
                ImGui::EndTable();
            }
        }
        ImGui::End();
        if (!open) {
            showWindow = false;
            save();
        }
    }

    std::string name;
    bool enabled = false;
    VFOManager::VFO* vfo = NULL;
    dsp::sink::Handler<dsp::complex_t> sink;
    EventHandler<ImGui::WaterFall::FFTRedrawArgs> fftRedrawHandler;
    std::atomic<double> vfoCentre{ 0.0 };

    std::mutex rxMtx;
    beacon::Receiver rx;
    std::mutex msgMtx;
    std::deque<Entry> msgs;
    std::vector<Entry> logQueue;
    int total = 0, alerts = 0;
    bool showWindow = true;
    std::atomic<bool> logToFile{ true };
};

MOD_EXPORT void _INIT_() {
    json def = json({});
    config.setPath((std::string)core::args["root"] + "/beacon406_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new Beacon406Module(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (Beacon406Module*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
