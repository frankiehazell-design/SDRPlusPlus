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
#include <vector>
#include <deque>
#include <filesystem>
#include <fstream>
#include <mutex>
#include "dsc/dsc.h"

// windows.h (pulled in by SDR++ headers) defines min/max macros that break std::min/std::max
#ifdef min
#undef min
#endif
#ifdef max
#undef max
#endif

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "dsc_decoder",
    /* Description:     */ "Marine VHF DSC (channel 70) decoder",
    /* Author:          */ "frankiehazell-design",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ -1
};

ConfigManager config;

class DscDecoderModule : public ModuleManager::Instance {
public:
    DscDecoderModule(std::string name) {
        this->name = name;
        config.acquire();
        if (!config.conf.contains(name)) { config.conf[name] = json({}); }
        json& c = config.conf[name];
        if (c.contains("showWindow")) { showWindow = c["showWindow"]; }
        if (c.contains("log")) { logToFile = c["log"].get<bool>(); }
        config.release();

        rx.onCall = [this](const dsc::Call& c) { addCall(c); };
        fftRedrawHandler.ctx = this;
        fftRedrawHandler.handler = fftRedraw;
        gui::waterfall.onFFTRedraw.bindHandler(&fftRedrawHandler);
        gui::menu.registerEntry(name, menuHandler, this, this);
        enable();
    }

    ~DscDecoderModule() {
        gui::menu.removeEntry(name);
        gui::waterfall.onFFTRedraw.unbindHandler(&fftRedrawHandler);
        disable();
    }

    void postInit() {}

    void enable() {
        if (enabled) { return; }
        double bw = gui::waterfall.getBandwidth();
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, std::clamp<double>(0, -bw / 2.0, bw / 2.0),
                                            16000, dsc::IQ_RATE, 16000, 16000, true);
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
        dsc::Call call;
    };

    static void dataHandler(dsp::complex_t* data, int count, void* ctx) {
        DscDecoderModule* _this = (DscDecoderModule*)ctx;
        std::lock_guard<std::mutex> lck(_this->rxMtx);
        _this->rx.process((const dsc::cf*)data, count);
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

    static std::string who(const std::string& mmsi) {
        std::string c = dsc::mmsiCountry(mmsi);
        return c.empty() ? mmsi : mmsi + " (" + c + ")";
    }

    static std::string details(const dsc::Call& c) {
        std::string s;
        auto add = [&](const std::string& t) {
            if (t.empty()) { return; }
            if (!s.empty()) { s += ", "; }
            s += t;
        };
        if (!c.distressId.empty()) { add("in distress: " + c.distressId); }
        add(dsc::natureName(c.nature));
        if (!c.position.empty()) { add("pos " + c.position); }
        if (!c.utc.empty()) { add("at " + c.utc + " UTC"); }
        if (c.tc1 >= 0 && c.tc1 != 126) { add(dsc::telecommandName(c.tc1)); }
        if (c.tc2 >= 0 && c.tc2 != 126 && c.format != 112) { add(dsc::telecommandName(c.tc2)); }
        add(c.channel);
        add(dsc::eosName(c.eos));
        return s;
    }

    // DSP thread (rxMtx held): only queue things, never touch files here
    void addCall(const dsc::Call& c) {
        Entry e{ nowText("%Y-%m-%d"), nowText("%H:%M:%S"), c };
        {
            std::lock_guard<std::mutex> lck(callMtx);
            if (logToFile && logQueue.size() < 500) { logQueue.push_back(e); }
            calls.push_front(e);
            if (calls.size() > 500) { calls.pop_back(); }
            total++;
            if (c.category == 112 || c.format == 112) { distress++; }
        }
        flog::info("DSC: {} {} from {} to {}: {}", dsc::formatName(c.format), dsc::categoryName(c.category), c.from, c.to, details(c));
    }

    // GUI thread: write out the calls queued by addCall
    void flushLog() {
        std::vector<Entry> todo;
        {
            std::lock_guard<std::mutex> lck(callMtx);
            if (logQueue.empty()) { return; }
            todo.swap(logQueue);
        }
        std::string dir = (std::string)core::args["root"] + "/dsc";
        std::error_code ec;
        std::filesystem::create_directories(dir, ec);
        std::string path = dir + "/dsc_log.csv";
        bool fresh = !std::filesystem::exists(path, ec);
        std::ofstream f(path, std::ios::app | std::ios::binary);
        if (!f) { return; }
        if (fresh) { f << "utc_date,utc_time,format,category,from,to,details,ecc_ok\n"; }
        for (const auto& e : todo) { writeLog(f, e); }
    }

    static void writeLog(std::ofstream& f, const Entry& e) {
        auto q = [](std::string s) {
            std::replace(s.begin(), s.end(), '"', '\'');
            return "\"" + s + "\"";
        };
        const auto& c = e.call;
        f << e.date << "," << e.time << "," << q(dsc::formatName(c.format)) << "," << q(dsc::categoryName(c.category)) << ","
          << q(c.from) << "," << q(c.to) << "," << q(details(c)) << "," << (c.eccOk ? "yes" : "no") << "\n";
    }

    void save() {
        config.acquire();
        json& c = config.conf[name];
        c["showWindow"] = showWindow;
        c["log"] = logToFile.load();
        config.release(true);
    }

    static void menuHandler(void* ctx) {
        DscDecoderModule* _this = (DscDecoderModule*)ctx;
        float w = ImGui::GetContentRegionAvail().x;
        if (!_this->enabled) { style::beginDisabled(); }

        if (ImGui::Button(CONCAT("Tune channel 70 (156.525 MHz)##dsc_tune_", _this->name), ImVec2(w, 0))) {
            tuner::tune(tuner::TUNER_MODE_NORMAL, _this->name, 156525000.0);
        }
        {
            std::lock_guard<std::mutex> lck(_this->rxMtx);
            if (_this->rx.inMessage()) { ImGui::TextColored(ImVec4(0.3f, 1.0f, 0.4f, 1.0f), "Receiving a call..."); }
            else { ImGui::TextDisabled("Listening"); }
        }
        {
            std::lock_guard<std::mutex> lck(_this->callMtx);
            ImGui::Text("Calls %d", _this->total);
            if (_this->distress) {
                ImGui::SameLine();
                ImGui::TextColored(ImVec4(1.0f, 0.3f, 0.3f, 1.0f), "Distress %d", _this->distress);
            }
        }
        if (ImGui::Checkbox(CONCAT("Show calls##dsc_show_", _this->name), &_this->showWindow)) { _this->save(); }
        bool log = _this->logToFile;
        if (ImGui::Checkbox(CONCAT("Log to dsc/dsc_log.csv##dsc_log_", _this->name), &log)) {
            _this->logToFile = log;
            _this->save();
        }
        ImGui::TextDisabled("Receive only. Distress traffic is for\nthe coastguard: don't act on it yourself.");
        if (!_this->enabled) { style::endDisabled(); }
    }

    static void fftRedraw(ImGui::WaterFall::FFTRedrawArgs args, void* ctx) {
        DscDecoderModule* _this = (DscDecoderModule*)ctx;
        if (!_this->enabled) { return; }
        _this->flushLog();
        if (_this->showWindow) { _this->drawWindow(); }
    }

    void drawWindow() {
        ImGui::SetNextWindowSize(ImVec2(900, 300), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowBgAlpha(1.0f);
        bool open = true;
        if (ImGui::Begin(CONCAT("DSC calls##", name), &open)) {
            if (ImGui::Button(CONCAT("Clear##dsc_clear_", name))) {
                std::lock_guard<std::mutex> lck(callMtx);
                calls.clear();
            }
            ImGui::SameLine();
            ImGui::TextDisabled("Newest first. Red = distress, orange = urgency, yellow = safety. Times are UTC.");
            ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_Resizable;
            if (ImGui::BeginTable(CONCAT("##dsc_table_", name), 6, flags)) {
                ImGui::TableSetupScrollFreeze(0, 1);
                ImGui::TableSetupColumn("Time", ImGuiTableColumnFlags_WidthFixed, 60);
                ImGui::TableSetupColumn("Type", ImGuiTableColumnFlags_WidthFixed, 150);
                ImGui::TableSetupColumn("From", ImGuiTableColumnFlags_WidthFixed, 190);
                ImGui::TableSetupColumn("To", ImGuiTableColumnFlags_WidthFixed, 190);
                ImGui::TableSetupColumn("Details", ImGuiTableColumnFlags_WidthStretch);
                ImGui::TableSetupColumn("Check", ImGuiTableColumnFlags_WidthFixed, 45);
                ImGui::TableHeadersRow();
                std::lock_guard<std::mutex> lck(callMtx);
                for (const auto& e : calls) {
                    const auto& c = e.call;
                    ImVec4 col = ImGui::GetStyleColorVec4(ImGuiCol_Text);
                    if (c.format == 112 || c.category == 112) { col = ImVec4(1.0f, 0.35f, 0.35f, 1.0f); }
                    else if (c.category == 110) { col = ImVec4(1.0f, 0.6f, 0.2f, 1.0f); }
                    else if (c.category == 108) { col = ImVec4(1.0f, 0.9f, 0.3f, 1.0f); }
                    ImGui::TableNextRow();
                    ImGui::PushStyleColor(ImGuiCol_Text, col);
                    ImGui::TableSetColumnIndex(0);
                    ImGui::TextUnformatted(e.time.c_str());
                    ImGui::TableSetColumnIndex(1);
                    std::string type = dsc::formatName(c.format);
                    if (c.format != 112 && c.category >= 0) { type += " / " + dsc::categoryName(c.category); }
                    ImGui::TextUnformatted(type.c_str());
                    ImGui::TableSetColumnIndex(2);
                    ImGui::TextUnformatted(who(c.from).c_str());
                    ImGui::TableSetColumnIndex(3);
                    std::string to = (c.format == 120 || c.format == 123 || c.format == 114) ? who(c.to) : c.to;
                    ImGui::TextUnformatted(to.c_str());
                    ImGui::TableSetColumnIndex(4);
                    ImGui::TextWrapped("%s", details(c).c_str());
                    ImGui::TableSetColumnIndex(5);
                    ImGui::TextUnformatted(c.eccOk ? (c.correctedByRepeat ? "ok*" : "ok") : "BAD");
                    if (ImGui::IsItemHovered()) {
                        ImGui::SetTooltip("%s", c.eccOk ? (c.correctedByRepeat ? "Error check passed; some characters came from the repeated copy" : "Error check passed")
                                                        : "Error check failed: treat this call with caution");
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

    std::mutex rxMtx;
    dsc::Receiver rx;
    std::mutex callMtx;
    std::deque<Entry> calls;
    std::vector<Entry> logQueue;   // calls waiting to be written to the CSV by the GUI thread
    int total = 0, distress = 0;
    bool showWindow = true;
    std::atomic<bool> logToFile{ true };   // read on the DSP thread
};

MOD_EXPORT void _INIT_() {
    json def = json({});
    config.setPath((std::string)core::args["root"] + "/dsc_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new DscDecoderModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (DscDecoderModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
