#include <imgui.h>
#include <imgui_internal.h>
#include <config.h>
#include <core.h>
#include <gui/gui.h>
#include <gui/style.h>
#include <gui/tuner.h>
#include <signal_path/signal_path.h>
#include <module.h>
#include <dsp/sink/handler_sink.h>
#include <utils/flog.h>
#include <radio_interface.h>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>
#include "sigid/sigid.h"

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "signal_identifier",
    /* Description:     */ "Finds signals in the spectrum and labels their likely type",
    /* Author:          */ "frankiehazell-design",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ 1
};

ConfigManager config;

// Largest capture we take in one go (complex samples). At 20 MS/s this is 0.2 s.
#define MAX_SNAPSHOT_SAMPLES (4 * 1024 * 1024)

class SignalIdentifierModule : public ModuleManager::Instance {
public:
    SignalIdentifierModule(std::string name) {
        this->name = name;

        config.acquire();
        if (!config.conf.contains(name)) { config.conf[name] = json({}); }
        json& c = config.conf[name];
        if (c.contains("thresholdDb")) { thresholdDb = c["thresholdDb"]; }
        if (c.contains("intervalSec")) { intervalSec = c["intervalSec"]; }
        if (c.contains("captureMs")) { captureMs = c["captureMs"]; }
        if (c.contains("showWindow")) { showWindow = c["showWindow"]; }
        if (c.contains("showLabels")) { showLabels = c["showLabels"]; }
        if (c.contains("activeOnly")) { activeOnly = c["activeOnly"]; }
        config.release();
        applyAnalyzerConfig();

        fftRedrawHandler.ctx = this;
        fftRedrawHandler.handler = fftRedraw;
        gui::waterfall.onFFTRedraw.bindHandler(&fftRedrawHandler);

        gui::menu.registerEntry(name, menuHandler, this, this);

        // SDR++ calls disable() afterwards if this instance is switched off in its config
        enable();
    }

    ~SignalIdentifierModule() {
        gui::menu.removeEntry(name);
        gui::waterfall.onFFTRedraw.unbindHandler(&fftRedrawHandler);
        disable();
    }

    void postInit() {}

    void enable() {
        if (enabled) { return; }
        sink.init(&iqStream, iqHandler, this);
        sink.start();
        sigpath::iqFrontEnd.bindIQStream(&iqStream);

        running = true;
        worker = std::thread(&SignalIdentifierModule::workerLoop, this);
        enabled = true;
    }

    void disable() {
        if (!enabled) { return; }
        {
            std::lock_guard<std::mutex> lck(snapMtx);
            running = false;
        }
        snapCv.notify_all();
        if (worker.joinable()) { worker.join(); }

        sigpath::iqFrontEnd.unbindIQStream(&iqStream);
        sink.stop();
        enabled = false;
    }

    bool isEnabled() { return enabled; }

private:
    // ---- Data path ----------------------------------------------------------

    // Runs on the IQ front end's thread: must never block. It only copies samples
    // when the worker has asked for a snapshot.
    static void iqHandler(dsp::complex_t* data, int count, void* ctx) {
        SignalIdentifierModule* _this = (SignalIdentifierModule*)ctx;
        std::unique_lock<std::mutex> lck(_this->snapMtx, std::try_to_lock);
        if (!lck.owns_lock()) { return; }
        if (_this->snapWanted == 0 || _this->snapReady) { return; }
        size_t n = std::min((size_t)count, _this->snapWanted - _this->snapFill);
        memcpy(&_this->snap[_this->snapFill], data, n * sizeof(dsp::complex_t));
        _this->snapFill += n;
        if (_this->snapFill >= _this->snapWanted) {
            _this->snapReady = true;
            lck.unlock();
            _this->snapCv.notify_all();
        }
    }

    void workerLoop() {
        std::vector<sigid::cf> local;
        while (true) {
            double fs = sigpath::iqFrontEnd.getEffectiveSamplerate();
            double center = gui::waterfall.getCenterFrequency();
            size_t want = (size_t)std::clamp(fs * captureMs / 1000.0, 16384.0, (double)MAX_SNAPSHOT_SAMPLES);

            // Ask the IQ handler for a snapshot and wait for it
            {
                std::unique_lock<std::mutex> lck(snapMtx);
                if (!running) { break; }
                snap.resize(want);
                snapFill = 0;
                snapReady = false;
                snapWanted = want;
                snapCv.wait_for(lck, std::chrono::seconds(2), [&] { return snapReady || !running; });
                if (!running) { break; }
                if (!snapReady) {
                    snapWanted = 0;
                    waitingForData = true;
                }
                else {
                    snapWanted = 0;
                    local.swap(snap);
                    waitingForData = false;
                }
            }

            // Skip captures taken while the user retuned or changed sample rate
            if (!waitingForData && gui::waterfall.getCenterFrequency() == center &&
                sigpath::iqFrontEnd.getEffectiveSamplerate() == fs) {
                auto t0 = std::chrono::steady_clock::now();
                analyzer.analyze(local.data(), local.size(), fs, center);
                lastPassMs = (float)std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            }

            // Wait for the next pass
            std::unique_lock<std::mutex> lck(snapMtx);
            snapCv.wait_for(lck, std::chrono::milliseconds((int)(intervalSec * 1000.0f)), [&] { return !running; });
            if (!running) { break; }
        }
    }

    void applyAnalyzerConfig() {
        sigid::AnalyzerConfig c = analyzer.getConfig();
        c.detector.thresholdDb = thresholdDb;
        // Forget signals not seen for ~2 minutes
        c.forgetAfterPasses = std::max(10, (int)(120.0f / std::max(intervalSec, 0.1f)));
        analyzer.setConfig(c);
    }

    void saveSetting(const char* key, const json& v) {
        config.acquire();
        config.conf[name][key] = v;
        config.release(true);
    }

    // ---- Actions ------------------------------------------------------------

    // Tune the Radio module to a signal and pick a matching demodulator
    static void listen(const sigid::TrackedSignal& s) {
        std::string radio = findInstance("radio");
        if (radio.empty()) { return; }
        if (!core::moduleManager.instanceEnabled(radio)) { core::moduleManager.enableInstance(radio); }

        const std::string& d = s.cls.decoder;
        int mode = -1;
        if (d == "radio:AM") { mode = RADIO_IFACE_MODE_AM; }
        else if (d == "radio:NFM") { mode = RADIO_IFACE_MODE_NFM; }
        else if (d == "radio:WFM") { mode = RADIO_IFACE_MODE_WFM; }
        else if (d == "radio:USB") { mode = RADIO_IFACE_MODE_USB; }
        if (mode >= 0 && core::modComManager.interfaceExists(radio)) {
            core::modComManager.callInterface(radio, RADIO_IFACE_CMD_SET_MODE, &mode, NULL);
            if (mode != RADIO_IFACE_MODE_USB) {
                float bw = (float)std::clamp(s.bandwidthHz * 1.2, 5000.0, 250000.0);
                core::modComManager.callInterface(radio, RADIO_IFACE_CMD_SET_BANDWIDTH, &bw, NULL);
            }
        }
        double f = (mode == RADIO_IFACE_MODE_USB) ? s.freqHz - s.bandwidthHz / 2.0 : s.freqHz;
        tuner::tune(tuner::TUNER_MODE_NORMAL, radio, f);
    }

    // Open (creating if needed) the decoder module for a signal and tune it there
    static void openDecoder(const sigid::TrackedSignal& s) {
        const std::string& module = s.cls.decoder;
        std::string inst = findInstance(module);
        if (inst.empty()) {
            inst = instanceNameFor(module);
            if (core::moduleManager.createInstance(inst, module)) {
                flog::error("Signal Identifier: could not create a '{}' instance", module);
                return;
            }
            core::moduleManager.postInit(inst);
        }
        if (!core::moduleManager.instanceEnabled(inst)) { core::moduleManager.enableInstance(inst); }
        tuner::tune(tuner::TUNER_MODE_NORMAL, inst, s.freqHz);
    }

    // Friendly instance names for the decoders in this fork
    static std::string instanceNameFor(const std::string& module) {
        static const std::pair<const char*, const char*> names[] = {
            { "acars_decoder", "ACARS Decoder" }, { "pager_decoder", "Pager Decoder" }, { "tetra_decoder", "TETRA Decoder" },
            { "adsb_decoder", "ADS-B Decoder" }, { "ais_decoder", "AIS Decoder" }, { "aprs_decoder", "APRS Decoder" },
            { "radiosonde_decoder", "Radiosonde Decoder" }, { "dmr_decoder", "DMR Decoder" },
            { "ism_decoder", "ISM Sensor Decoder" }, { "apt_decoder", "NOAA APT Decoder" },
        };
        for (const auto& [m, n] : names) {
            if (module == m) { return n; }
        }
        return module;
    }

    static std::string findInstance(const std::string& module) {
        for (const auto& [n, i] : core::moduleManager.instances) {
            if (core::moduleManager.getInstanceModuleName(n) == module) { return n; }
        }
        return "";
    }

    static bool canDecode(const sigid::TrackedSignal& s) {
        const std::string& d = s.cls.decoder;
        return !d.empty() && d.rfind("radio:", 0) != 0 && core::moduleManager.modules.count(d) > 0;
    }

    static ImU32 labelColor(const sigid::TrackedSignal& s, int alpha) {
        const std::string& d = s.cls.decoder;
        if (!d.empty() && d.rfind("radio:", 0) != 0) { return IM_COL32(255, 160, 40, alpha); } // has a decoder
        if (d.rfind("radio:", 0) == 0) { return IM_COL32(80, 220, 120, alpha); }               // listenable
        if (s.cls.confidence < 0.3f) { return IM_COL32(160, 160, 160, alpha); }                // unsure
        return IM_COL32(90, 170, 255, alpha);                                                   // digital
    }

    // ---- UI -----------------------------------------------------------------

    static void menuHandler(void* ctx) {
        SignalIdentifierModule* _this = (SignalIdentifierModule*)ctx;
        float menuWidth = ImGui::GetContentRegionAvail().x;

        if (!_this->enabled) { style::beginDisabled(); }

        if (_this->waitingForData) {
            ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "Waiting for IQ (press play)");
        }
        else {
            auto sigs = _this->analyzer.signals();
            int active = 0;
            for (const auto& s : sigs) { active += s.activeNow ? 1 : 0; }
            ImGui::Text("%d active, %d recent", active, (int)sigs.size());
            ImGui::Text("Pass %llu, %.0f ms", (unsigned long long)_this->analyzer.passCount(), (float)_this->lastPassMs);
        }

        ImGui::LeftLabel("Threshold");
        ImGui::FillWidth();
        if (ImGui::SliderFloat(CONCAT("##sigid_thr_", _this->name), &_this->thresholdDb, 5.0f, 30.0f, "%.0f dB")) {
            _this->applyAnalyzerConfig();
            _this->saveSetting("thresholdDb", _this->thresholdDb);
        }
        ImGui::LeftLabel("Interval");
        ImGui::FillWidth();
        if (ImGui::SliderFloat(CONCAT("##sigid_int_", _this->name), &_this->intervalSec, 0.5f, 10.0f, "%.1f s")) {
            _this->applyAnalyzerConfig();
            _this->saveSetting("intervalSec", _this->intervalSec);
        }
        ImGui::LeftLabel("Capture");
        ImGui::FillWidth();
        if (ImGui::SliderFloat(CONCAT("##sigid_cap_", _this->name), &_this->captureMs, 50.0f, 500.0f, "%.0f ms")) {
            _this->saveSetting("captureMs", _this->captureMs);
        }

        if (ImGui::Checkbox(CONCAT("Show signal list##sigid_show_", _this->name), &_this->showWindow)) {
            _this->saveSetting("showWindow", _this->showWindow);
        }
        if (ImGui::Checkbox(CONCAT("Label waterfall##sigid_labels_", _this->name), &_this->showLabels)) {
            _this->saveSetting("showLabels", _this->showLabels);
        }
        if (ImGui::Checkbox(CONCAT("Active signals only##sigid_active_", _this->name), &_this->activeOnly)) {
            _this->saveSetting("activeOnly", _this->activeOnly);
        }
        if (ImGui::Button(CONCAT("Clear##sigid_clear_", _this->name), ImVec2(menuWidth, 0))) {
            _this->analyzer.clear();
        }

        if (!_this->enabled) { style::endDisabled(); }
    }

    static void fftRedraw(ImGui::WaterFall::FFTRedrawArgs args, void* ctx) {
        SignalIdentifierModule* _this = (SignalIdentifierModule*)ctx;
        if (!_this->enabled) { return; }
        auto sigs = _this->analyzer.signals();
        if (_this->showLabels) { _this->drawLabels(args, sigs); }
        if (_this->showWindow) { _this->drawWindow(sigs); }
    }

    void drawLabels(const ImGui::WaterFall::FFTRedrawArgs& args, const std::vector<sigid::TrackedSignal>& sigs) {
        ImDrawList* dl = args.window->DrawList;
        float rowH = ImGui::GetTextLineHeight() + 2.0f;
        std::vector<float> rowEnd; // stagger overlapping labels into rows
        for (const auto& s : sigs) {
            if (activeOnly && !s.activeNow) { continue; }
            double lo = s.freqHz - s.bandwidthHz / 2.0, hi = s.freqHz + s.bandwidthHz / 2.0;
            if (hi < args.lowFreq || lo > args.highFreq) { continue; }
            float x0 = (float)(args.min.x + (lo - args.lowFreq) * args.freqToPixelRatio);
            float x1 = (float)(args.min.x + (hi - args.lowFreq) * args.freqToPixelRatio);
            x0 = std::clamp(x0, args.min.x, args.max.x);
            x1 = std::clamp(std::max(x1, x0 + 2.0f), args.min.x, args.max.x);

            char text[96];
            snprintf(text, sizeof(text), "%s %d%%", s.cls.label.c_str(), (int)std::round(s.cls.confidence * 100.0f));
            ImVec2 ts = ImGui::CalcTextSize(text);
            float cx = (x0 + x1) / 2.0f;
            float tx0 = std::clamp(cx - ts.x / 2.0f - 3.0f, args.min.x, args.max.x - ts.x - 6.0f);

            size_t row = 0;
            while (row < rowEnd.size() && rowEnd[row] > tx0) { row++; }
            if (row == rowEnd.size()) { rowEnd.push_back(0.0f); }
            rowEnd[row] = tx0 + ts.x + 10.0f;
            float y0 = args.min.y + 2.0f + row * rowH;

            int alpha = s.activeNow ? 255 : 120;
            dl->AddRectFilled(ImVec2(x0, args.min.y), ImVec2(x1, args.max.y), labelColor(s, s.activeNow ? 28 : 12));
            dl->AddRectFilled(ImVec2(tx0, y0), ImVec2(tx0 + ts.x + 6.0f, y0 + ts.y), labelColor(s, alpha));
            dl->AddText(ImVec2(tx0 + 3.0f, y0), IM_COL32(0, 0, 0, 255), text);
        }
    }

    void drawWindow(const std::vector<sigid::TrackedSignal>& sigs) {
        ImGui::SetNextWindowSize(ImVec2(980, 320), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowBgAlpha(1.0f);
        bool open = true;
        if (!ImGui::Begin(CONCAT("Signal Identifier##", name), &open)) {
            ImGui::End();
            if (!open) { closeWindow(); }
            return;
        }

        uint64_t pass = analyzer.passCount();
        ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_Resizable |
                                ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingFixedFit;
        if (ImGui::BeginTable(CONCAT("##sigid_table_", name), 8, flags)) {
            ImGui::TableSetupScrollFreeze(0, 1);
            float em = ImGui::CalcTextSize("M").x;
            ImGui::TableSetupColumn("Frequency", ImGuiTableColumnFlags_WidthFixed, 10 * em);
            ImGui::TableSetupColumn("Bandwidth", ImGuiTableColumnFlags_WidthFixed, 6 * em);
            ImGui::TableSetupColumn("SNR", ImGuiTableColumnFlags_WidthFixed, 3.5f * em);
            ImGui::TableSetupColumn("Type", ImGuiTableColumnFlags_WidthFixed, 13 * em);
            ImGui::TableSetupColumn("Conf", ImGuiTableColumnFlags_WidthFixed, 5 * em);
            ImGui::TableSetupColumn("Details", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableSetupColumn("Seen", ImGuiTableColumnFlags_WidthFixed, 4.5f * em);
            ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, 8 * em);
            ImGui::TableHeadersRow();

            for (const auto& s : sigs) {
                if (activeOnly && !s.activeNow) { continue; }
                ImGui::TableNextRow();
                ImGui::PushID(s.id);

                ImGui::TableSetColumnIndex(0);
                ImGui::Text("%.4f MHz", s.freqHz / 1e6);
                ImGui::TableSetColumnIndex(1);
                if (s.bandwidthHz >= 1e6) { ImGui::Text("%.2f MHz", s.bandwidthHz / 1e6); }
                else { ImGui::Text("%.1f kHz", s.bandwidthHz / 1e3); }
                ImGui::TableSetColumnIndex(2);
                ImGui::Text("%.0f dB", s.snrDb);
                ImGui::TableSetColumnIndex(3);
                ImVec4 col = ImGui::ColorConvertU32ToFloat4(labelColor(s, 255));
                ImGui::TextColored(col, "%s", s.cls.label.c_str());
                ImGui::TableSetColumnIndex(4);
                char pct[8];
                snprintf(pct, sizeof(pct), "%d%%", (int)std::round(s.cls.confidence * 100.0f));
                ImGui::ProgressBar(s.cls.confidence, ImVec2(-1, 0), pct);
                ImGui::TableSetColumnIndex(5);
                ImGui::TextUnformatted(s.cls.details.c_str());
                if (ImGui::IsItemHovered()) {
                    const auto& f = s.feat;
                    ImGui::SetTooltip("envelope variation %.2f (noise %.2f)\ncarrier share %.2f\nsymbol rate %.1f Bd (line %.0f dB, %s)\nFSK levels %d\npi/4 metric %+.2f\nFM deviation %.0f Hz\nACARS tones %s, stereo pilot %s",
                                      f.envelopeCv, f.envelopeCvNoise, f.carrierRatio, f.symbolRate, f.symbolLineDb,
                                      f.symbolLineFromEnvelope ? "envelope" : "discriminator", f.fskLevels, f.pi4Metric,
                                      f.fmDeviationHz, f.acarsTones ? "yes" : "no", f.stereoPilot ? "yes" : "no");
                }
                ImGui::TableSetColumnIndex(6);
                if (s.activeNow) { ImGui::TextUnformatted("now"); }
                else {
                    float ago = (float)(pass - s.lastSeen) * intervalSec;
                    ImGui::Text("%.0fs ago", ago);
                }
                ImGui::TableSetColumnIndex(7);
                if (ImGui::SmallButton("Listen")) { listen(s); }
                if (canDecode(s)) {
                    ImGui::SameLine();
                    if (ImGui::SmallButton("Decode")) { openDecoder(s); }
                }

                ImGui::PopID();
            }
            ImGui::EndTable();
        }
        ImGui::End();
        if (!open) { closeWindow(); }
    }

    void closeWindow() {
        showWindow = false;
        saveSetting("showWindow", false);
    }

    std::string name;
    bool enabled = false;

    // Data path
    dsp::stream<dsp::complex_t> iqStream;
    dsp::sink::Handler<dsp::complex_t> sink;
    std::mutex snapMtx;
    std::condition_variable snapCv;
    std::vector<sigid::cf> snap;
    size_t snapWanted = 0;
    size_t snapFill = 0;
    bool snapReady = false;
    bool running = false;
    std::thread worker;
    std::atomic<bool> waitingForData{ true };
    std::atomic<float> lastPassMs{ 0.0f };

    sigid::Analyzer analyzer;

    // Settings
    float thresholdDb = 10.0f;
    float intervalSec = 1.0f;
    float captureMs = 200.0f;
    bool showWindow = true;
    bool showLabels = true;
    bool activeOnly = false;

    EventHandler<ImGui::WaterFall::FFTRedrawArgs> fftRedrawHandler;
};

MOD_EXPORT void _INIT_() {
    json def = json({});
    config.setPath(std::string(core::args["root"]) + "/signal_identifier_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new SignalIdentifierModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (SignalIdentifierModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
