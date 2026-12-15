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
#include <set>
#include "vdl2/vdl2.h"

// windows.h (pulled in by SDR++ headers) defines min/max macros that break std::min/std::max
#ifdef min
#undef min
#endif
#ifdef max
#undef max
#endif

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "vdl2_decoder",
    /* Description:     */ "VDL Mode 2 aircraft datalink decoder",
    /* Author:          */ "frankiehazell-design",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ -1
};

ConfigManager config;

// 136.975 MHz is the common signalling channel worldwide; the others are used in busy areas (Europe especially)
static const double FREQS[] = { 136975000.0, 136875000.0, 136775000.0, 136725000.0, 136825000.0 };
static const char* FREQ_TXT = "136.975 (common)\000136.875\000136.775\000136.725\000136.825\0";

class Vdl2DecoderModule : public ModuleManager::Instance {
public:
    Vdl2DecoderModule(std::string name) {
        this->name = name;
        config.acquire();
        if (!config.conf.contains(name)) { config.conf[name] = json({}); }
        json& c = config.conf[name];
        if (c.contains("showWindow")) { showWindow = c["showWindow"]; }
        if (c.contains("log")) { logToFile = c["log"].get<bool>(); }
        if (c.contains("acarsOnly")) { acarsOnly = c["acarsOnly"]; }
        if (c.contains("freq")) { freqIdx = std::clamp<int>(c["freq"], 0, 4); }
        config.release();

        rx.onFrame = [this](const vdl2::Frame& f) { addFrame(f); };
        fftRedrawHandler.ctx = this;
        fftRedrawHandler.handler = fftRedraw;
        gui::waterfall.onFFTRedraw.bindHandler(&fftRedrawHandler);
        gui::menu.registerEntry(name, menuHandler, this, this);
        enable();
    }

    ~Vdl2DecoderModule() {
        gui::menu.removeEntry(name);
        gui::waterfall.onFFTRedraw.unbindHandler(&fftRedrawHandler);
        disable();
    }

    void postInit() {}

    void enable() {
        if (enabled) { return; }
        double bw = gui::waterfall.getBandwidth();
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, std::clamp<double>(0, -bw / 2.0, bw / 2.0),
                                            25000, vdl2::FS, 25000, 25000, true);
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
        double freqHz;
        vdl2::Frame f;
    };

    static void dataHandler(dsp::complex_t* data, int count, void* ctx) {
        Vdl2DecoderModule* _this = (Vdl2DecoderModule*)ctx;
        std::lock_guard<std::mutex> lck(_this->rxMtx);
        _this->rx.process((const vdl2::cf*)data, count);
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

    static std::string hex6(uint32_t a) {
        char b[8];
        snprintf(b, sizeof(b), "%06X", a & 0xFFFFFF);
        return b;
    }

    static std::string oneLine(std::string s) {
        std::replace(s.begin(), s.end(), '\r', ' ');
        std::replace(s.begin(), s.end(), '\n', ' ');
        return s;
    }

    // DSP thread (rxMtx held): only queue things, never touch files here
    void addFrame(const vdl2::Frame& f) {
        Entry e{ nowText("%Y-%m-%d"), nowText("%H:%M:%S"), tunedHz.load(), f };
        {
            std::lock_guard<std::mutex> lck(frameMtx);
            if (logToFile && logQueue.size() < 1000) { logQueue.push_back(e); }
            entries.push_front(e);
            if (entries.size() > 1000) { entries.pop_back(); }
            total++;
            if (f.isAcars) { acarsCount++; }
            if (f.srcType == vdl2::ADDR_AIRCRAFT) { aircraft.insert(f.src); }
            if (f.dstType == vdl2::ADDR_AIRCRAFT) { aircraft.insert(f.dst); }
            if (f.srcType == vdl2::ADDR_GS_ADM || f.srcType == vdl2::ADDR_GS_DEL) { groundStations.insert(f.src); }
            lastLevel = f.levelDb;
        }
        if (f.isAcars) { flog::info("VDL2: {}", vdl2::describe(f)); }
    }

    // GUI thread: write out the frames queued by addFrame
    void flushLog() {
        std::vector<Entry> todo;
        {
            std::lock_guard<std::mutex> lck(frameMtx);
            if (logQueue.empty()) { return; }
            todo.swap(logQueue);
        }
        std::string dir = (std::string)core::args["root"] + "/vdl2";
        std::error_code ec;
        std::filesystem::create_directories(dir, ec);
        std::string path = dir + "/vdl2_log.csv";
        bool fresh = !std::filesystem::exists(path, ec);
        std::ofstream o(path, std::ios::app | std::ios::binary);
        if (!o) { return; }
        if (fresh) { o << "utc_date,utc_time,freq_mhz,src,src_type,dst,dst_type,frame,registration,flight,label,text,level_db\n"; }
        for (const auto& e : todo) { writeLog(o, e); }
    }

    static void writeLog(std::ofstream& o, const Entry& e) {
        auto q = [](std::string s) {
            std::replace(s.begin(), s.end(), '"', '\'');
            return "\"" + oneLine(s) + "\"";
        };
        const auto& f = e.f;
        char fr[32], lv[16];
        snprintf(fr, sizeof(fr), "%.4f", e.freqHz / 1e6);
        snprintf(lv, sizeof(lv), "%.1f", f.levelDb);
        o << e.date << "," << e.time << "," << fr << "," << hex6(f.src) << "," << q(vdl2::addrTypeName(f.srcType)) << "," << hex6(f.dst) << ","
          << q(vdl2::addrTypeName(f.dstType)) << "," << q(f.control) << "," << q(f.isAcars ? f.acars.registration : "") << ","
          << q(f.isAcars ? f.acars.flightId : "") << "," << q(f.isAcars ? f.acars.label : "") << "," << q(f.isAcars ? f.acars.text : "") << "," << lv << "\n";
    }

    void save() {
        config.acquire();
        json& c = config.conf[name];
        c["showWindow"] = showWindow;
        c["log"] = logToFile.load();
        c["acarsOnly"] = acarsOnly;
        c["freq"] = freqIdx;
        config.release(true);
    }

    static void menuHandler(void* ctx) {
        Vdl2DecoderModule* _this = (Vdl2DecoderModule*)ctx;
        float w = ImGui::GetContentRegionAvail().x;
        if (!_this->enabled) { style::beginDisabled(); }

        ImGui::LeftLabel("Channel");
        ImGui::FillWidth();
        if (ImGui::Combo(CONCAT("##vdl2_freq_", _this->name), &_this->freqIdx, FREQ_TXT)) { _this->save(); }
        if (ImGui::Button(CONCAT("Tune##vdl2_tune_", _this->name), ImVec2(w, 0))) {
            tuner::tune(tuner::TUNER_MODE_NORMAL, _this->name, FREQS[_this->freqIdx]);
        }
        {
            std::lock_guard<std::mutex> lck(_this->rxMtx);
            ImGui::Text("Bursts %d, frames %d", _this->rx.bursts, _this->rx.frames);
            if (_this->rx.badFrames) {
                ImGui::SameLine();
                ImGui::TextDisabled("(%d failed check)", _this->rx.badFrames);
            }
        }
        {
            std::lock_guard<std::mutex> lck(_this->frameMtx);
            ImGui::Text("ACARS %d, aircraft %d, ground stations %d", _this->acarsCount, (int)_this->aircraft.size(), (int)_this->groundStations.size());
            if (_this->total) { ImGui::TextDisabled("Last burst %.0f dBFS", _this->lastLevel); }
        }
        if (ImGui::Checkbox(CONCAT("Show messages##vdl2_show_", _this->name), &_this->showWindow)) { _this->save(); }
        bool log = _this->logToFile;
        if (ImGui::Checkbox(CONCAT("Log to vdl2/vdl2_log.csv##vdl2_log_", _this->name), &log)) {
            _this->logToFile = log;
            _this->save();
        }
        ImGui::TextDisabled("Needs a strong signal (about 20 dB):\nuse an outdoor airband antenna.");
        if (!_this->enabled) { style::endDisabled(); }
    }

    static void fftRedraw(ImGui::WaterFall::FFTRedrawArgs args, void* ctx) {
        Vdl2DecoderModule* _this = (Vdl2DecoderModule*)ctx;
        if (!_this->enabled) { return; }
        // Where the VFO really is (the user may have dragged it off the channel picked in the menu)
        _this->tunedHz = gui::waterfall.getCenterFrequency() + sigpath::vfoManager.getOffset(_this->name);
        _this->flushLog();
        if (_this->showWindow) { _this->drawWindow(); }
    }

    void drawWindow() {
        ImGui::SetNextWindowSize(ImVec2(950, 320), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowBgAlpha(1.0f);
        bool open = true;
        if (ImGui::Begin(CONCAT("VDL2 messages##", name), &open)) {
            if (ImGui::Checkbox(CONCAT("ACARS only##vdl2_ao_", name), &acarsOnly)) { save(); }
            ImGui::SameLine();
            if (ImGui::Button(CONCAT("Clear##vdl2_clear_", name))) {
                std::lock_guard<std::mutex> lck(frameMtx);
                entries.clear();
            }
            ImGui::SameLine();
            ImGui::TextDisabled("Newest first, UTC. Up = aircraft to ground, down = ground to aircraft.");
            ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_Resizable;
            if (ImGui::BeginTable(CONCAT("##vdl2_table_", name), 7, flags)) {
                ImGui::TableSetupScrollFreeze(0, 1);
                ImGui::TableSetupColumn("Time", ImGuiTableColumnFlags_WidthFixed, 60);
                ImGui::TableSetupColumn("Aircraft", ImGuiTableColumnFlags_WidthFixed, 70);
                ImGui::TableSetupColumn("Dir", ImGuiTableColumnFlags_WidthFixed, 35);
                ImGui::TableSetupColumn("Reg / flight", ImGuiTableColumnFlags_WidthFixed, 120);
                ImGui::TableSetupColumn("Type", ImGuiTableColumnFlags_WidthFixed, 170);
                ImGui::TableSetupColumn("Message", ImGuiTableColumnFlags_WidthStretch);
                ImGui::TableSetupColumn("dB", ImGuiTableColumnFlags_WidthFixed, 35);
                ImGui::TableHeadersRow();
                std::lock_guard<std::mutex> lck(frameMtx);
                for (const auto& e : entries) {
                    const auto& f = e.f;
                    if (acarsOnly && !f.isAcars) { continue; }
                    bool up = f.srcType == vdl2::ADDR_AIRCRAFT;
                    uint32_t ac = up ? f.src : f.dst;
                    bool hasAc = up || f.dstType == vdl2::ADDR_AIRCRAFT;
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    ImGui::TextUnformatted(e.time.c_str());
                    ImGui::TableSetColumnIndex(1);
                    ImGui::TextUnformatted(hasAc ? hex6(ac).c_str() : "-");
                    if (ImGui::IsItemHovered()) {
                        ImGui::SetTooltip("From %s (%s)\nTo %s (%s)%s", hex6(f.src).c_str(), vdl2::addrTypeName(f.srcType).c_str(), hex6(f.dst).c_str(),
                                          vdl2::addrTypeName(f.dstType).c_str(), (!up && f.onGround) ? "\nAircraft on ground" : "");
                    }
                    ImGui::TableSetColumnIndex(2);
                    ImGui::TextUnformatted(up ? "up" : "down");
                    ImGui::TableSetColumnIndex(3);
                    if (f.isAcars) {
                        std::string rf = f.acars.registration;
                        if (!f.acars.flightId.empty()) { rf += " " + f.acars.flightId; }
                        ImGui::TextUnformatted(rf.c_str());
                    }
                    ImGui::TableSetColumnIndex(4);
                    if (f.isAcars) {
                        std::string d = f.acars.labelDescription();
                        std::string ty = "ACARS " + f.acars.label + (d.empty() ? "" : " " + d);
                        if (!f.acarsCrcOk) { ty += " (?)"; }
                        ImGui::TextUnformatted(ty.c_str());
                    }
                    else { ImGui::Text("AVLC %s", f.control.c_str()); }
                    ImGui::TableSetColumnIndex(5);
                    if (f.isAcars) { ImGui::TextWrapped("%s", oneLine(f.acars.text).c_str()); }
                    else if (!f.info.empty()) { ImGui::TextDisabled("%d bytes", (int)f.info.size()); }
                    ImGui::TableSetColumnIndex(6);
                    ImGui::Text("%.0f", f.levelDb);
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
    vdl2::Receiver rx;
    std::mutex frameMtx;
    std::deque<Entry> entries;
    std::vector<Entry> logQueue;   // frames waiting to be written to the CSV by the GUI thread
    std::atomic<double> tunedHz{ 0.0 };
    std::set<uint32_t> aircraft, groundStations;
    int total = 0, acarsCount = 0;
    float lastLevel = 0;
    int freqIdx = 0;
    bool showWindow = true;
    std::atomic<bool> logToFile{ true };   // read on the DSP thread
    bool acarsOnly = false;
};

MOD_EXPORT void _INIT_() {
    json def = json({});
    config.setPath((std::string)core::args["root"] + "/vdl2_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new Vdl2DecoderModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (Vdl2DecoderModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
