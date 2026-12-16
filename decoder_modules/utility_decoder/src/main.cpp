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
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <mutex>
#include "util/modes.h"
#include "utility_decoder_interface.h"

#ifdef min
#undef min
#endif
#ifdef max
#undef max
#endif

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "utility_decoder",
    /* Description:     */ "Signalling, navigation, sensor and data modes in one decoder",
    /* Author:          */ "frankiehazell-design",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ -1
};

ConfigManager config;

class UtilityDecoderModule : public ModuleManager::Instance {
public:
    UtilityDecoderModule(std::string name) {
        this->name = name;
        config.acquire();
        if (!config.conf.contains(name)) { config.conf[name] = json({}); }
        json& c = config.conf[name];
        std::string m = c.contains("mode") ? c["mode"].get<std::string>() : "dtmf";
        if (c.contains("showWindow")) { showWindow = c["showWindow"]; }
        if (c.contains("log")) { logToFile = c["log"].get<bool>(); }
        config.release();
        modeIdx = std::max(0, util::modeIndex(m));
        for (const auto& mi : util::modes()) {
            modeNames += std::string(mi.group) + ": " + mi.name;
            modeNames += '\0';
        }

        fftRedrawHandler.ctx = this;
        fftRedrawHandler.handler = fftRedraw;
        gui::waterfall.onFFTRedraw.bindHandler(&fftRedrawHandler);
        gui::menu.registerEntry(name, menuHandler, this, this);
        core::modComManager.registerInterface("utility_decoder", name, moduleInterfaceHandler, this);
        enable();
    }

    ~UtilityDecoderModule() {
        core::modComManager.unregisterInterface(name);
        gui::menu.removeEntry(name);
        gui::waterfall.onFFTRedraw.unbindHandler(&fftRedrawHandler);
        disable();
    }

    void postInit() {}

    void enable() {
        if (enabled) { return; }
        startMode();
        enabled = true;
    }

    void disable() {
        if (!enabled) { return; }
        stopMode();
        enabled = false;
    }

    bool isEnabled() { return enabled; }

private:
    struct Entry {
        std::string date, time;
        util::Event ev;
    };

    void startMode() {
        const auto& mi = util::modes()[modeIdx];
        double bw = gui::waterfall.getBandwidth();
        double off = vfoOffset;
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, std::clamp<double>(off, -bw / 2.0, bw / 2.0),
                                            mi.bandwidth, mi.iqRate, mi.bandwidth, mi.bandwidth, true);
        {
            std::lock_guard<std::mutex> lck(modeMtx);
            mode = mi.make();
            mode->onEvent = [this](const util::Event& e) { addEvent(e); };
            mode->outDir = (std::string)core::args["root"] + "/utility";
        }
        sink.init(vfo->output, dataHandler, this);
        sink.start();
    }

    void stopMode() {
        sink.stop();
        if (vfo) {
            vfoOffset = vfo->getOffset();
            sigpath::vfoManager.deleteVFO(vfo);
        }
        vfo = NULL;
        std::lock_guard<std::mutex> lck(modeMtx);
        mode.reset();
    }

    void setMode(int idx) {
        if (idx < 0 || idx >= (int)util::modes().size() || idx == modeIdx) { return; }
        bool was = enabled;
        if (was) { disable(); }
        modeIdx = idx;
        save();
        if (was) { enable(); }
    }

    static void dataHandler(dsp::complex_t* data, int count, void* ctx) {
        UtilityDecoderModule* _this = (UtilityDecoderModule*)ctx;
        std::lock_guard<std::mutex> lck(_this->modeMtx);
        if (_this->mode) { _this->mode->process((const util::cf*)data, count); }
    }

    static void moduleInterfaceHandler(int code, void* in, void* out, void* ctx) {
        UtilityDecoderModule* _this = (UtilityDecoderModule*)ctx;
        if (code == UTILITY_DECODER_IFACE_CMD_SET_MODE && in) {
            // Called from the GUI thread (the identifier's Decode button)
            _this->setMode(util::modeIndex(*(const std::string*)in));
        }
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

    // DSP thread (modeMtx held): only queue
    void addEvent(const util::Event& e) {
        Entry en{ nowText("%Y-%m-%d"), nowText("%H:%M:%S"), e };
        std::lock_guard<std::mutex> lck(evMtx);
        if (logToFile && logQueue.size() < 1000) { logQueue.push_back(en); }
        events.push_front(en);
        if (events.size() > 1000) { events.pop_back(); }
        total++;
    }

    void flushLog() {
        std::vector<Entry> todo;
        {
            std::lock_guard<std::mutex> lck(evMtx);
            if (logQueue.empty()) { return; }
            todo.swap(logQueue);
        }
        std::string dir = (std::string)core::args["root"] + "/utility";
        std::error_code ec;
        std::filesystem::create_directories(dir, ec);
        std::string path = dir + "/utility_log.csv";
        bool fresh = !std::filesystem::exists(path, ec);
        std::ofstream f(path, std::ios::app | std::ios::binary);
        if (!f) { return; }
        if (fresh) { f << "utc_date,utc_time,frequency_hz,kind,result,details\n"; }
        auto q = [](std::string s) {
            std::replace(s.begin(), s.end(), '"', '\'');
            return "\"" + s + "\"";
        };
        double fhz = vfo ? gui::waterfall.getCenterFrequency() + vfo->getOffset() : 0;
        for (const auto& e : todo) {
            f << e.date << "," << e.time << "," << (long long)fhz << "," << q(e.ev.kind) << "," << q(e.ev.summary) << "," << q(e.ev.detail) << "\n";
        }
    }

    void save() {
        config.acquire();
        json& c = config.conf[name];
        c["mode"] = util::modes()[modeIdx].id;
        c["showWindow"] = showWindow;
        c["log"] = logToFile.load();
        config.release(true);
    }

    static void menuHandler(void* ctx) {
        UtilityDecoderModule* _this = (UtilityDecoderModule*)ctx;
        float w = ImGui::GetContentRegionAvail().x;
        const auto& mi = util::modes()[_this->modeIdx];
        ImGui::SetNextItemWidth(w);
        int idx = _this->modeIdx;
        if (ImGui::Combo(CONCAT("##util_mode_", _this->name), &idx, _this->modeNames.c_str())) { _this->setMode(idx); }
        ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + w);
        ImGui::TextDisabled("%s", mi.note);
        ImGui::PopTextWrapPos();
        if (!_this->enabled) { style::beginDisabled(); }
        for (const auto& p : mi.presets) {
            if (ImGui::Button(CONCAT(std::string("Tune ") + p.label + "##util_p_", _this->name + p.label), ImVec2(w, 0))) {
                tuner::tune(tuner::TUNER_MODE_NORMAL, _this->name, p.hz);
            }
        }
        {
            std::lock_guard<std::mutex> lck(_this->modeMtx);
            if (_this->mode) {
                ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + w);
                ImGui::TextUnformatted(_this->mode->status().c_str());
                ImGui::PopTextWrapPos();
            }
        }
        {
            std::lock_guard<std::mutex> lck(_this->evMtx);
            ImGui::Text("Results %d", _this->total);
        }
        if (ImGui::Checkbox(CONCAT("Show results##util_show_", _this->name), &_this->showWindow)) { _this->save(); }
        bool log = _this->logToFile;
        if (ImGui::Checkbox(CONCAT("Log to utility/utility_log.csv##util_log_", _this->name), &log)) {
            _this->logToFile = log;
            _this->save();
        }
        if (!_this->enabled) { style::endDisabled(); }
    }

    static void fftRedraw(ImGui::WaterFall::FFTRedrawArgs args, void* ctx) {
        UtilityDecoderModule* _this = (UtilityDecoderModule*)ctx;
        if (!_this->enabled) { return; }
        _this->flushLog();
        if (_this->showWindow) { _this->drawWindow(); }
    }

    void drawWindow() {
        ImGui::SetNextWindowSize(ImVec2(900, 300), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowBgAlpha(1.0f);
        bool open = true;
        if (ImGui::Begin(CONCAT("Utility decoder##", name), &open)) {
            if (ImGui::Button(CONCAT("Clear##util_clear_", name))) {
                std::lock_guard<std::mutex> lck(evMtx);
                events.clear();
            }
            ImGui::SameLine();
            ImGui::TextDisabled("Newest first. Times are UTC. Red = emergency or distress.");
            ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_Resizable;
            if (ImGui::BeginTable(CONCAT("##util_table_", name), 4, flags)) {
                ImGui::TableSetupScrollFreeze(0, 1);
                ImGui::TableSetupColumn("Time", ImGuiTableColumnFlags_WidthFixed, 60);
                ImGui::TableSetupColumn("Kind", ImGuiTableColumnFlags_WidthFixed, 160);
                ImGui::TableSetupColumn("Result", ImGuiTableColumnFlags_WidthFixed, 220);
                ImGui::TableSetupColumn("Details", ImGuiTableColumnFlags_WidthStretch);
                ImGui::TableHeadersRow();
                std::lock_guard<std::mutex> lck(evMtx);
                for (const auto& e : events) {
                    ImGui::TableNextRow();
                    if (e.ev.alert) { ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.35f, 0.35f, 1.0f)); }
                    ImGui::TableSetColumnIndex(0);
                    ImGui::TextUnformatted(e.time.c_str());
                    ImGui::TableSetColumnIndex(1);
                    ImGui::TextUnformatted(e.ev.kind.c_str());
                    ImGui::TableSetColumnIndex(2);
                    ImGui::TextWrapped("%s", e.ev.summary.c_str());
                    ImGui::TableSetColumnIndex(3);
                    ImGui::TextWrapped("%s", e.ev.detail.c_str());
                    if (e.ev.alert) { ImGui::PopStyleColor(); }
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
    int modeIdx = 0;
    std::string modeNames;
    double vfoOffset = 0;
    VFOManager::VFO* vfo = NULL;
    dsp::sink::Handler<dsp::complex_t> sink;
    EventHandler<ImGui::WaterFall::FFTRedrawArgs> fftRedrawHandler;

    std::mutex modeMtx;
    std::unique_ptr<util::Mode> mode;
    std::mutex evMtx;
    std::deque<Entry> events;
    std::vector<Entry> logQueue;
    int total = 0;
    bool showWindow = true;
    std::atomic<bool> logToFile{ true };
};

MOD_EXPORT void _INIT_() {
    json def = json({});
    config.setPath((std::string)core::args["root"] + "/utility_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new UtilityDecoderModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (UtilityDecoderModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
