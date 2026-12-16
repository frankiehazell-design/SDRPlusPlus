#include <imgui.h>
#include <config.h>
#include <core.h>
#include <gui/gui.h>
#include <gui/style.h>
#include <gui/tuner.h>
#include <gui/widgets/folder_select.h>
#include <signal_path/signal_path.h>
#include <module.h>
#include <dsp/sink/handler_sink.h>
#include <utils/flog.h>
#include <algorithm>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <mutex>
#include "acars/demod.h"

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "acars_decoder",
    /* Description:     */ "ACARS (VHF aircraft datalink) decoder",
    /* Author:          */ "frankiehazell-design",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ -1
};

ConfigManager config;

// VFO output rate: 10 samples per ACARS bit
#define ACARS_SAMPLE_RATE   24000.0
#define ACARS_DEFAULT_BW    10000.0
#define ACARS_MIN_BW        6000.0
#define ACARS_MAX_BW        20000.0
#define MAX_KEPT_MESSAGES   1000

struct ChannelPreset {
    double freq;
    const char* name;
};

// Frequently used VHF ACARS channels. Which ones are active depends on where you are.
static const ChannelPreset PRESETS[] = {
    { 131525000.0, "131.525 MHz" },
    { 131550000.0, "131.550 MHz (primary, Americas/Asia-Pacific)" },
    { 131725000.0, "131.725 MHz (primary, Europe)" },
    { 131825000.0, "131.825 MHz" },
    { 131850000.0, "131.850 MHz" },
    { 136900000.0, "136.900 MHz" },
    { 136975000.0, "136.975 MHz" },
    { 129125000.0, "129.125 MHz" },
    { 130025000.0, "130.025 MHz" },
    { 130425000.0, "130.425 MHz" },
    { 130450000.0, "130.450 MHz" },
    { 131125000.0, "131.125 MHz" },
    { 131450000.0, "131.450 MHz" },
};

class ACARSDecoderModule : public ModuleManager::Instance {
public:
    ACARSDecoderModule(std::string name) : folderSelect("%ROOT%/recordings"), demod(ACARS_SAMPLE_RATE) {
        this->name = name;

        // Preset combo text
        presetTxt = "Select a channel...";
        presetTxt += '\0';
        for (const auto& p : PRESETS) {
            presetTxt += p.name;
            presetTxt += '\0';
        }

        // Load config
        config.acquire();
        if (!config.conf.contains(name)) { config.conf[name] = json({}); }
        json& c = config.conf[name];
        if (c.contains("logEnabled")) { logEnabled = c["logEnabled"]; }
        if (c.contains("logPath")) { folderSelect.setPath(c["logPath"]); }
        if (c.contains("showWindow")) { showWindow = c["showWindow"]; }
        config.release();

        demod.onMessage = [this](const acars::Message& m) { onMessage(m); };

        fftRedrawHandler.ctx = this;
        fftRedrawHandler.handler = fftRedraw;
        gui::waterfall.onFFTRedraw.bindHandler(&fftRedrawHandler);

        gui::menu.registerEntry(name, menuHandler, this, this);

        // SDR++ calls disable() afterwards if this instance is switched off in its config
        enable();
    }

    ~ACARSDecoderModule() {
        gui::menu.removeEntry(name);
        gui::waterfall.onFFTRedraw.unbindHandler(&fftRedrawHandler);
        if (enabled) { stopDSP(); }
        std::lock_guard<std::mutex> lck(logMtx);
        if (logFile.is_open()) { logFile.close(); }
    }

    void postInit() {}

    void enable() {
        if (enabled) { return; }
        double bw = gui::waterfall.getBandwidth();
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, std::clamp<double>(0, -bw / 2.0, bw / 2.0),
                                            ACARS_DEFAULT_BW, ACARS_SAMPLE_RATE, ACARS_MIN_BW, ACARS_MAX_BW, false);
        vfo->setSnapInterval(5000);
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
    void stopDSP() {
        sink.stop();
        demod.flush();
        sigpath::vfoManager.deleteVFO(vfo);
        vfo = NULL;
    }

    static void dataHandler(dsp::complex_t* data, int count, void* ctx) {
        ACARSDecoderModule* _this = (ACARSDecoderModule*)ctx;
        // dsp::complex_t is two packed floats, same layout as std::complex<float>
        _this->demod.process((const std::complex<float>*)data, count);
    }

    // Called from the DSP thread
    void onMessage(const acars::Message& msg) {
        acars::Message m = msg;
        if (vfo) { m.frequency = gui::waterfall.getCenterFrequency() + vfo->getOffset(); }

        {
            std::lock_guard<std::mutex> lck(msgMtx);
            messages.push_back(m);
            while (messages.size() > MAX_KEPT_MESSAGES) { messages.pop_front(); }
            newMessages = true;
        }

        if (logEnabled) { writeLog(m); }
    }

    void writeLog(const acars::Message& m) {
        std::lock_guard<std::mutex> lck(logMtx);
        if (!folderSelect.pathIsValid()) { return; }

        // One JSON-lines file per UTC day
        std::time_t tt = std::chrono::system_clock::to_time_t(m.time);
        std::tm tmv;
#ifdef _WIN32
        gmtime_s(&tmv, &tt);
#else
        gmtime_r(&tt, &tmv);
#endif
        char fname[64];
        strftime(fname, sizeof(fname), "acars_%Y-%m-%d.jsonl", &tmv);
        std::string path = folderSelect.expandString(folderSelect.path) + "/" + fname;

        if (path != logPath || !logFile.is_open()) {
            if (logFile.is_open()) { logFile.close(); }
            logFile.open(path, std::ios::app);
            logPath = path;
            if (!logFile.is_open()) {
                flog::error("ACARS: could not open log file '{}'", path);
                return;
            }
        }
        logFile << m.toJson() << "\n";
        logFile.flush();
    }

    static std::string timeStr(const acars::Message& m) {
        std::time_t tt = std::chrono::system_clock::to_time_t(m.time);
        std::tm tmv;
#ifdef _WIN32
        localtime_s(&tmv, &tt);
#else
        localtime_r(&tt, &tmv);
#endif
        char buf[16];
        strftime(buf, sizeof(buf), "%H:%M:%S", &tmv);
        return buf;
    }

    // Replace CR/LF and other control characters so text fits on one table line
    static std::string oneLine(const std::string& s) {
        std::string o;
        o.reserve(s.size());
        for (unsigned char c : s) {
            if (c == '\r') { continue; }
            o += (c < 0x20) ? ' ' : (char)c;
        }
        return o;
    }

    static void menuHandler(void* ctx) {
        ACARSDecoderModule* _this = (ACARSDecoderModule*)ctx;
        float menuWidth = ImGui::GetContentRegionAvail().x;

        if (!_this->enabled) { style::beginDisabled(); }

        ImGui::LeftLabel("Channel");
        ImGui::FillWidth();
        if (ImGui::Combo(CONCAT("##acars_preset_", _this->name), &_this->presetId, _this->presetTxt.c_str())) {
            if (_this->presetId > 0) {
                tuner::tune(tuner::TUNER_MODE_NORMAL, _this->name, PRESETS[_this->presetId - 1].freq);
            }
            _this->presetId = 0;
        }

        // Status
        bool rx = _this->demod.receiving;
        ImGui::TextUnformatted("Status:");
        ImGui::SameLine();
        if (rx) { ImGui::TextColored(ImVec4(0.2f, 1.0f, 0.2f, 1.0f), "Receiving"); }
        else { ImGui::TextUnformatted("Listening"); }

        ImGui::Text("Carrier: %.1f dBFS", (float)_this->demod.carrierDb);
        uint64_t ok = _this->demod.messagesOk;
        uint64_t fixedCount = _this->demod.messagesCorrected;
        ImGui::Text("Messages: %llu (%llu corrected)", (unsigned long long)(ok + fixedCount), (unsigned long long)fixedCount);

        if (ImGui::Checkbox(CONCAT("Show messages##acars_show_", _this->name), &_this->showWindow)) {
            config.acquire();
            config.conf[_this->name]["showWindow"] = _this->showWindow;
            config.release(true);
        }

        if (ImGui::Checkbox(CONCAT("Log to file (JSON lines)##acars_log_", _this->name), &_this->logEnabled)) {
            config.acquire();
            config.conf[_this->name]["logEnabled"] = _this->logEnabled;
            config.release(true);
        }
        if (_this->logEnabled) {
            std::lock_guard<std::mutex> lck(_this->logMtx);
            if (_this->folderSelect.render("##acars_logdir_" + _this->name)) {
                if (_this->folderSelect.pathIsValid()) {
                    config.acquire();
                    config.conf[_this->name]["logPath"] = _this->folderSelect.path;
                    config.release(true);
                }
            }
        }

        if (ImGui::Button(CONCAT("Clear messages##acars_clear_", _this->name), ImVec2(menuWidth, 0))) {
            std::lock_guard<std::mutex> lck(_this->msgMtx);
            _this->messages.clear();
        }

        if (!_this->enabled) { style::endDisabled(); }
    }

    static void fftRedraw(ImGui::WaterFall::FFTRedrawArgs args, void* ctx) {
        ACARSDecoderModule* _this = (ACARSDecoderModule*)ctx;
        if (_this->enabled && _this->showWindow) { _this->drawMessageWindow(); }
    }

    void drawMessageWindow() {
        const auto* vp = ImGui::GetMainViewport();
        const float w = (std::min)(900.0f, vp->WorkSize.x - 24);
        const float h = (std::min)(350.0f, vp->WorkSize.y * 0.38f);
        ImGui::SetNextWindowPos(ImVec2(vp->WorkPos.x + vp->WorkSize.x - w - 12, vp->WorkPos.y + vp->WorkSize.y - h - 72), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSize(ImVec2(w,h), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowBgAlpha(1.0f);
        bool open = true;
        if (!ImGui::Begin(CONCAT("ACARS Messages##", name), &open)) {
            ImGui::End();
            if (!open) { closeWindow(); }
            return;
        }

        ImGui::Checkbox(CONCAT("Auto-scroll##acars_autoscroll_", name), &autoScroll);
        ImGui::SameLine();
        ImGui::Checkbox(CONCAT("Hide empty##acars_hideempty_", name), &hideEmpty);
        ImGui::SameLine();
        ImGui::SetNextItemWidth(200);
        ImGui::InputTextWithHint(CONCAT("##acars_filter_", name), "Filter (reg, flight, label, text)", filterBuf, sizeof(filterBuf));

        ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_Resizable |
                                ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingFixedFit;
        if (ImGui::BeginTable(CONCAT("##acars_table_", name), 9, flags)) {
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableSetupColumn("Time");
            ImGui::TableSetupColumn("Freq");
            ImGui::TableSetupColumn("Dir");
            ImGui::TableSetupColumn("Reg");
            ImGui::TableSetupColumn("Flight");
            ImGui::TableSetupColumn("Label");
            ImGui::TableSetupColumn("Blk");
            ImGui::TableSetupColumn("Level");
            ImGui::TableSetupColumn("Text", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableHeadersRow();

            std::string filter = filterBuf;
            std::transform(filter.begin(), filter.end(), filter.begin(), ::toupper);

            std::lock_guard<std::mutex> lck(msgMtx);
            for (const auto& m : messages) {
                if (hideEmpty && m.text.empty()) { continue; }
                if (!filter.empty()) {
                    std::string hay = m.registration + " " + m.flightId + " " + m.label + " " + m.text;
                    std::transform(hay.begin(), hay.end(), hay.begin(), ::toupper);
                    if (hay.find(filter) == std::string::npos) { continue; }
                }

                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::TextUnformatted(timeStr(m).c_str());
                ImGui::TableSetColumnIndex(1);
                ImGui::Text("%.3f", m.frequency / 1e6);
                ImGui::TableSetColumnIndex(2);
                ImGui::TextUnformatted(m.downlink ? "A>G" : "G>A");
                ImGui::TableSetColumnIndex(3);
                ImGui::TextUnformatted(m.registration.c_str());
                ImGui::TableSetColumnIndex(4);
                ImGui::TextUnformatted(m.flightId.c_str());
                ImGui::TableSetColumnIndex(5);
                ImGui::TextUnformatted(m.label.c_str());
                std::string desc = m.labelDescription();
                if (!desc.empty() && ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", desc.c_str()); }
                ImGui::TableSetColumnIndex(6);
                ImGui::Text("%c", m.blockId ? m.blockId : ' ');
                ImGui::TableSetColumnIndex(7);
                ImGui::Text("%.0f", m.levelDb);
                ImGui::TableSetColumnIndex(8);
                std::string line = oneLine(m.text);
                if (m.moreToFollow) { line += " [more]"; }
                ImGui::TextUnformatted(line.c_str());
                if (!m.text.empty() && ImGui::IsItemHovered()) {
                    ImGui::BeginTooltip();
                    ImGui::PushTextWrapPos(600.0f);
                    ImGui::TextUnformatted(m.text.c_str());
                    if (m.correctedBits) { ImGui::TextDisabled("%d bit(s) corrected", m.correctedBits); }
                    ImGui::PopTextWrapPos();
                    ImGui::EndTooltip();
                }
            }

            if (autoScroll && newMessages) {
                ImGui::SetScrollHereY(1.0f);
                newMessages = false;
            }
            ImGui::EndTable();
        }

        ImGui::End();
        if (!open) { closeWindow(); }
    }

    void closeWindow() {
        showWindow = false;
        config.acquire();
        config.conf[name]["showWindow"] = false;
        config.release(true);
    }

    std::string name;
    bool enabled = false;

    VFOManager::VFO* vfo = NULL;
    dsp::sink::Handler<dsp::complex_t> sink;
    acars::Demodulator demod;

    EventHandler<ImGui::WaterFall::FFTRedrawArgs> fftRedrawHandler;

    std::mutex msgMtx;
    std::deque<acars::Message> messages;
    bool newMessages = false;

    bool showWindow = true;
    bool autoScroll = true;
    bool hideEmpty = false;
    char filterBuf[128] = { 0 };

    std::string presetTxt;
    int presetId = 0;

    FolderSelect folderSelect;
    std::mutex logMtx;
    bool logEnabled = false;
    std::ofstream logFile;
    std::string logPath;
};

MOD_EXPORT void _INIT_() {
    std::string root = (std::string)core::args["root"];
    if (!std::filesystem::exists(root + "/recordings")) {
        std::filesystem::create_directory(root + "/recordings");
    }
    json def = json({});
    config.setPath(root + "/acars_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new ACARSDecoderModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (ACARSDecoderModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
