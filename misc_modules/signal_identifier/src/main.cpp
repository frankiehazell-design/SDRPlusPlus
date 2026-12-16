#include <imgui.h>
#include <imgui_internal.h>
#include <config.h>
#include <core.h>
#include <gui/gui.h>
#include <gui/receiver_actions.h>
#include <limits>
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
#include <map>
#include <mutex>
#include <thread>
#include "sigid/sigid.h"
#include "sigid/bandmap.h"
#include "sigid/marks.h"
#include "sigid/labels.h"
#include "sigid/autorec.h"
#include "sigid/tetracell.h"
#include <ctime>
#include <filesystem>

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
        if (c.contains("scanStartMHz")) { scanStartMHz = c["scanStartMHz"]; }
        if (c.contains("scanStopMHz")) { scanStopMHz = c["scanStopMHz"]; }
        if (c.contains("dwellPasses")) { dwellPasses = c["dwellPasses"]; }
        if (c.contains("extraPasses")) { extraPasses = c["extraPasses"]; }
        if (c.contains("showMap")) { showMap = c["showMap"]; }
        if (c.contains("showBoxes")) { showBoxes = c["showBoxes"]; }
        if (c.contains("arEnabled")) { arEnabled = c["arEnabled"]; }
        if (c.contains("arTypes")) { snprintf(arTypes, sizeof(arTypes), "%s", c["arTypes"].get<std::string>().c_str()); }
        if (c.contains("arMinConf")) { arMinConf = c["arMinConf"]; }
        if (c.contains("arHang")) { arHang = c["arHang"]; }
        if (c.contains("arMaxSec")) { arMaxSec = c["arMaxSec"]; }
        if (c.contains("arMaxMB")) { arMaxMB = c["arMaxMB"]; }
        config.release();
        applyAnalyzerConfig();
        applyAutoRecConfig();

        fftRedrawHandler.ctx = this;
        fftRedrawHandler.handler = fftRedraw;
        gui::waterfall.onFFTRedraw.bindHandler(&fftRedrawHandler);
        wfRedrawHandler.ctx = this;
        wfRedrawHandler.handler = wfRedraw;
        gui::waterfall.onWaterfallRedraw.bindHandler(&wfRedrawHandler);
        inputHandler.ctx = this;
        inputHandler.handler = wfInput;
        gui::waterfall.onInputProcess.bindHandler(&inputHandler);

        gui::menu.registerEntry(name, menuHandler, this, this);
        core::modComManager.registerInterface("signal_identifier", name, query, this);

        // SDR++ calls disable() afterwards if this instance is switched off in its config
        enable();
    }

    ~SignalIdentifierModule() {
        core::modComManager.unregisterInterface(name);
        gui::menu.removeEntry(name);
        gui::waterfall.onFFTRedraw.unbindHandler(&fftRedrawHandler);
        gui::waterfall.onWaterfallRedraw.unbindHandler(&wfRedrawHandler);
        gui::waterfall.onInputProcess.unbindHandler(&inputHandler);
        disable();
    }

    void postInit() {}

    void enable() {
        if (enabled) { return; }
        if (probing) { disable(); }
        startAnalysis(false);
    }

    void startAnalysis(bool temporary) {
        probing = temporary;
        snapWanted = snapFill = 0;
        snapReady = false;
        analyzer.clear();
        sink.init(&iqStream, iqHandler, this);
        sink.start();
        sigpath::iqFrontEnd.bindIQStream(&iqStream);

        running = true;
        worker = std::thread(&SignalIdentifierModule::workerLoop, this);
        enabled = !temporary;
    }

    void disable() {
        if (!enabled && !probing) { return; }
        stopScan();
        {
            std::lock_guard<std::mutex> lck(snapMtx);
            running = false;
        }
        snapCv.notify_all();
        if (worker.joinable()) { worker.join(); }

        sigpath::iqFrontEnd.unbindIQStream(&iqStream);
        sink.stop();
        autorec.stop();
        enabled = false;
        probing = false;
    }

    bool isEnabled() { return enabled; }

private:
    // A single query can borrow the analyser without enabling the module's
    // windows, recorder, scanner or persistent settings.
    static void query(int command, void* input, void*, void* ctx) {
        auto& self = *static_cast<SignalIdentifierModule*>(ctx);
        if (command == receiver::StopScan) { self.stopScan(); return; }
        if (command == receiver::EndQuery) {
            self.fastScan = false;
            if (self.probing) { self.disable(); }
            return;
        }
        if (!input) { return; }
        if (command == receiver::ReadScan) {
            if (!self.fastScan.exchange(true)) { self.snapCv.notify_all(); }
            auto& frame = *static_cast<receiver::ScanFrame*>(input);
            const auto pass = self.analyzer.passCount();
            if (pass == frame.pass) { return; }
            frame.signals.clear();
            for (const auto& s : self.analyzer.signals()) {
                const bool pilot = s.cls.decoder == "radio:WFM" && s.feat.stereoPilot &&
                    s.freqHz >= 87.5e6 && s.freqHz <= 108e6;
                if (!s.activeNow || s.lastSeen != pass || s.cls.confidence < 0.60f || !s.cls.unsure.empty() ||
                    s.snrDb < (pilot ? 4 : 8) || s.cls.decoder.empty()) { continue; }
                // A stored vote for speech must still be supported by the current capture.
                if (s.cls.decoder == "radio:NFM" && s.feat.voiceBandShare < 0.50f) { continue; }
                receiver::Signal hit;
                hit.fmPilot = pilot;
                hit.hz = std::round(s.freqHz);
                hit.width = s.bandwidthHz;
                hit.level = std::numeric_limits<float>::quiet_NaN();
                hit.snr = s.snrDb;
                hit.confidence = s.cls.confidence;
                hit.label = s.cls.label;
                hit.decoder = s.cls.decoder;
                hit.details = s.cls.details;
                frame.signals.push_back(std::move(hit));
            }
            frame.pass = pass;
            return;
        }
        auto& target = *static_cast<receiver::Signal*>(input);
        if (command == receiver::BeginQuery) {
            if (!self.enabled && !self.probing && gui::mainWindow.isPlaying()) { self.startAnalysis(true); }
            return;
        }
        if (command == receiver::Decode) {
            sigid::TrackedSignal s;
            s.freqHz = target.hz;
            s.bandwidthHz = target.width;
            s.cls.label = target.label;
            s.cls.decoder = target.decoder;
            if (!canDecode(s)) { return; }
            openDecoderNow(s);
            const auto panel = findInstance(target.decoder.substr(0, target.decoder.find(':')));
            if (gui::waterfall.vfos.count(panel)) { target.decoderPanel = panel; }
            return;
        }
        if (command != receiver::PollQuery || (!self.enabled && !self.probing)) { return; }
        double best = 1e12;
        const double originalWidth = target.width;
        const auto signals = self.analyzer.signals();
        for (const auto& s : signals) {
            const double delta = std::abs(target.hz - s.freqHz);
            const double tolerance = std::max(500.0, std::min(originalWidth, s.bandwidthHz) * 0.6);
            if (!s.activeNow || delta > tolerance || delta >= best) { continue; }
            best = delta;
            target.label = s.cls.label;
            target.details = s.cls.details;
            target.unsure = s.cls.unsure;
            target.decoder = s.cls.decoder;
            target.confidence = s.cls.confidence;
            target.snr = s.snrDb;
            if (s.bandwidthHz > 0) { target.width = s.bandwidthHz; }
        }
    }

    // ---- Data path ----------------------------------------------------------

    // Runs on the IQ front end's thread: must never block. It only copies samples
    // when the worker has asked for a snapshot.
    static void iqHandler(dsp::complex_t* data, int count, void* ctx) {
        SignalIdentifierModule* _this = (SignalIdentifierModule*)ctx;
        // The centre comes from a copy the GUI thread keeps (the waterfall's own value is not safe to read here)
        if (!_this->probing) { _this->autorec.push((const sigid::cf*)data, (size_t)count, sigpath::iqFrontEnd.getEffectiveSamplerate(),
                            _this->centreHz.load()); }
        std::unique_lock<std::mutex> lck(_this->snapMtx, std::try_to_lock);
        if (!lck.owns_lock()) { return; }
        if (_this->snapWanted == 0 || _this->snapReady) { return; }
        if (_this->snapFill == 0) { _this->snapStartLine = gui::waterfall.waterfallLinesPushed; }
        size_t n = std::min((size_t)count, _this->snapWanted - _this->snapFill);
        memcpy(&_this->snap[_this->snapFill], data, n * sizeof(dsp::complex_t));
        _this->snapFill += n;
        if (_this->snapFill >= _this->snapWanted) {
            _this->snapEndLine = gui::waterfall.waterfallLinesPushed;
            _this->snapReady = true;
            lck.unlock();
            _this->snapCv.notify_all();
        }
    }

    void workerLoop() {
        std::vector<sigid::cf> local;
        uint64_t capStart = 0, capEnd = 0;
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
                    capStart = snapStartLine;
                    capEnd = snapEndLine;
                    waitingForData = false;
                }
            }

            // Skip captures taken while the user retuned or changed sample rate
            if (!waitingForData && gui::waterfall.getCenterFrequency() == center &&
                sigpath::iqFrontEnd.getEffectiveSamplerate() == fs) {
                auto t0 = std::chrono::steady_clock::now();
                analyzer.analyze(local.data(), local.size(), fs, center);
                {
                    auto sigs = analyzer.signals();
                    std::lock_guard<std::mutex> lck(marksMtx);
                    marks.addPass(sigs, analyzer.passCount(), capStart, capEnd, center, (uint64_t)std::max(wfRows.load(), 100) + 50);
                }
                if (!probing) { autorec.onPass(analyzer.signals(), analyzer.passCount(), nowSec(), std::time(nullptr), scanning); }
                lastPassMs = (float)std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
                if (scanning) {
                    if (settle > 0) { settle--; }   // the first capture after a retune may hold old samples
                    else { scanStep(fs, center); }
                }
            }

            // Wait for the next pass (fast while scanning)
            const bool fast = fastScan.load();
            float wait = scanning ? 0.05f : (probing || fast) ? 0.25f : intervalSec;
            std::unique_lock<std::mutex> lck(snapMtx);
            snapCv.wait_for(lck, std::chrono::milliseconds((int)(wait * 1000.0f)), [&] { return !running || (!fast && fastScan); });
            if (!running) { break; }
        }
    }

    // ---- Band scan ----------------------------------------------------------

    static double nowSec() {
        return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    // Called by the worker after each analysis pass while scanning. It never retunes itself: it leaves the
    // next centre in tuneTo and the GUI thread (applyPendingTune) does the retune.
    void scanStep(double fs, double center) {
        std::lock_guard<std::mutex> lck(mapMtx);
        if (!scanning || tunePending) { return; }
        if (watching && std::abs(center - scanCentre) > 1000.0) {
            // The user moved the view while watching: watch the new window
            scanCentre = center;
            passesHere = 0;
            prevPass.clear();
        }
        if (std::abs(center - scanCentre) > 1000.0) { return; }   // not (yet) at the step we asked for
        // Signals active in this window now, compared with the previous pass here: did any come or go?
        std::vector<sigid::TrackedSignal> cur;
        for (const auto& s : analyzer.signals()) {
            if (s.activeNow && std::abs(s.freqHz - center) <= fs * 0.4) { cur.push_back(s); }
        }
        int changed = passesHere > 0 ? sigid::activityChange(prevPass, cur) : 0;
        prevPass.swap(cur);
        bandMap.addPass(analyzer.signals(), center, fs, nowSec(), sweep);
        passesHere++;
        if (watching) { return; }   // watch mode: stay on this window and keep adding to the map
        int missing = bandMap.missingSince(center, fs, visitStart);
        if (sigid::stayLonger(passesHere, dwellPasses, dwellPasses + extraPasses, changed, missing)) {
            if (passesHere > dwellPasses) { extendedNow = true; }
            return;
        }
        passesHere = 0;
        extendedNow = false;
        prevPass.clear();
        visitStart = nowSec();
        auto centres = sigid::scanCentres(scanStartMHz * 1e6, scanStopMHz * 1e6, fs, 0.8, sweep);
        if (centres.empty()) { return; }
        stepIdx++;
        if (stepIdx >= (int)centres.size()) {
            stepIdx = 0;
            sweep++;
            centres = sigid::scanCentres(scanStartMHz * 1e6, scanStopMHz * 1e6, fs, 0.8, sweep);
        }
        scanCentre = centres[stepIdx];
        scanSteps = (int)centres.size();
        tuneTo = scanCentre;
        tunePending = true;
    }

    // GUI thread, every frame: carry out a retune the scan asked for
    void applyPendingTune() {
        std::lock_guard<std::mutex> lck(mapMtx);
        if (!tunePending) { return; }
        tunePending = false;
        if (!scanning) { return; }
        settle = 1;   // the first capture after a retune may hold old samples
        tuner::centerTuning("", tuneTo);
    }

    // GUI thread
    void startScan() {
        double fs = sigpath::iqFrontEnd.getEffectiveSamplerate();
        if (fs <= 0) { return; }
        {
            std::lock_guard<std::mutex> lck(mapMtx);
            auto centres = sigid::scanCentres(scanStartMHz * 1e6, scanStopMHz * 1e6, fs, 0.8, 0);
            if (centres.empty()) { return; }
            sweep = 0;
            stepIdx = 0;
            passesHere = 0;
            scanCentre = centres[0];
            scanSteps = (int)centres.size();
            tunePending = false;
            watching = false;
            extendedNow = false;
            prevPass.clear();
            visitStart = nowSec();
            settle = 1;
            scanning = true;
            tuner::centerTuning("", centres[0]);
        }
        if (!showMap) {
            showMap = true;
            saveSetting("showMap", true);
        }
    }

    // GUI thread: stay on the current window and keep adding everything seen to the band map, for as long as
    // it takes intermittent signals (pagers, beacons, data bursts) to show up
    void startWatch() {
        double fs = sigpath::iqFrontEnd.getEffectiveSamplerate();
        if (fs <= 0) { return; }
        {
            std::lock_guard<std::mutex> lck(mapMtx);
            scanCentre = gui::waterfall.getCenterFrequency();
            stepIdx = 0;
            scanSteps = 1;
            passesHere = 0;
            tunePending = false;
            watching = true;
            extendedNow = false;
            prevPass.clear();
            visitStart = nowSec();
            watchStart = visitStart;
            settle = 1;
            scanning = true;
        }
        if (!showMap) {
            showMap = true;
            saveSetting("showMap", true);
        }
    }

    // Any thread. After this returns no scan retune can happen until the next startScan.
    void stopScan() {
        std::lock_guard<std::mutex> lck(mapMtx);
        scanning = false;
        watching = false;
        tunePending = false;
    }

    // GUI thread
    void setScanRange(double lo, double hi) {
        {
            std::lock_guard<std::mutex> lck(mapMtx);
            scanStartMHz = lo;
            scanStopMHz = hi;
        }
        saveSetting("scanStartMHz", lo);
        saveSetting("scanStopMHz", hi);
    }

    void exportMap() {
        std::string dir = (std::string)core::args["root"] + "/bandmaps";
        std::error_code ec;
        std::filesystem::create_directories(dir, ec);
        time_t t = time(nullptr);
        tm lt;
#ifdef _WIN32
        localtime_s(&lt, &t);
#else
        localtime_r(&t, &lt);
#endif
        char fn[64];
        strftime(fn, sizeof(fn), "/bandmap_%Y%m%d_%H%M%S.csv", &lt);
        std::lock_guard<std::mutex> lck(mapMtx);
        mapStatus = bandMap.writeCsv(dir + fn) ? "Saved " + dir + fn : "Could not write " + dir + fn;
    }

    // Stop scanning, bring the signal to the middle of the screen, then listen or decode
    void goTo(const sigid::MapEntry& e, int action) {
        stopScan();
        tuner::centerTuning("", e.freqHz);
        sigid::TrackedSignal s;
        s.freqHz = e.freqHz;
        s.bandwidthHz = e.bandwidthHz;
        s.snrDb = e.snrDb;
        s.cls = e.cls;
        if (action == 1) { listen(s); }
        else if (action == 2) { openDecoder(s); }
    }

    static ImU32 groupColor(const std::string& g, int alpha) {
        if (g == "decoder") { return IM_COL32(255, 160, 40, alpha); }
        if (g == "voice") { return IM_COL32(80, 220, 120, alpha); }
        if (g == "digital") { return IM_COL32(90, 170, 255, alpha); }
        if (g == "carrier") { return IM_COL32(200, 120, 255, alpha); }
        return IM_COL32(160, 160, 160, alpha);
    }

    void applyAnalyzerConfig() {
        sigid::AnalyzerConfig c = analyzer.getConfig();
        c.detector.thresholdDb = thresholdDb;
        // Forget signals not seen for ~2 minutes
        c.forgetAfterPasses = std::max(10, (int)(120.0f / std::max(intervalSec, 0.1f)));
        analyzer.setConfig(c);
    }

    std::string autoRecFolder() { return std::string(core::args["root"]) + "/recordings/signal_identifier"; }

    void applyAutoRecConfig() {
        sigid::AutoRecConfig c;
        c.enabled = arEnabled;
        c.types = sigid::splitTypes(arTypes);
        c.minConfidence = arMinConf;
        c.hangSec = arHang;
        c.maxSec = arMaxSec;
        c.maxFolderMB = arMaxMB;
        c.folder = autoRecFolder();
        autorec.setConfig(c);
    }

    void autoRecMenu() {
        ImGui::Separator();
        ImGui::TextUnformatted("Auto record");
        bool changed = false;
        if (ImGui::Checkbox(CONCAT("Record automatically##sigid_ar_", name), &arEnabled)) {
            saveSetting("arEnabled", arEnabled);
            changed = true;
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("When a signal of one of these types appears, save its channel to a WAV file\n"
                              "(from 2 s before it was found until it stops). Recordings can contain\n"
                              "other people's communications: keep them private.");
        }
        ImGui::LeftLabel("Types");
        ImGui::FillWidth();
        if (ImGui::InputText(CONCAT("##sigid_ar_types_", name), arTypes, sizeof(arTypes))) {
            saveSetting("arTypes", std::string(arTypes));
            changed = true;
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("Comma-separated parts of type names, any case, e.g.\n"
                              "TETRA uplink, NFM voice, DMR, POCSAG, Radiosonde");
        }
        ImGui::LeftLabel("Min confidence");
        ImGui::FillWidth();
        if (ImGui::SliderFloat(CONCAT("##sigid_ar_conf_", name), &arMinConf, 0.3f, 1.0f, "%.2f")) {
            saveSetting("arMinConf", arMinConf);
            changed = true;
        }
        ImGui::LeftLabel("Stop after quiet");
        ImGui::FillWidth();
        if (ImGui::SliderFloat(CONCAT("##sigid_ar_hang_", name), &arHang, 1.0f, 30.0f, "%.0f s")) {
            saveSetting("arHang", arHang);
            changed = true;
        }
        ImGui::LeftLabel("Longest");
        ImGui::FillWidth();
        if (ImGui::SliderFloat(CONCAT("##sigid_ar_max_", name), &arMaxSec, 10.0f, 1800.0f, "%.0f s")) {
            saveSetting("arMaxSec", arMaxSec);
            changed = true;
        }
        ImGui::LeftLabel("Folder limit");
        ImGui::FillWidth();
        if (ImGui::SliderFloat(CONCAT("##sigid_ar_mb_", name), &arMaxMB, 100.0f, 20000.0f, "%.0f MB")) {
            saveSetting("arMaxMB", arMaxMB);
            changed = true;
        }
        if (changed) { applyAutoRecConfig(); }

        if (arEnabled) {
            ImGui::Text("%d saved, folder %.0f MB", autorec.recordedCount(), autorec.folderMB());
            std::string st = autorec.status();
            if (!st.empty()) { ImGui::TextDisabled("%s", st.c_str()); }
            auto ev = autorec.events();
            for (size_t i = 0; i < ev.size() && i < 6; i++) {
                const auto& e = ev[i];
                std::tm t{};
                std::time_t w = e.started;
#ifdef _WIN32
                localtime_s(&t, &w);
#else
                localtime_r(&w, &t);
#endif
                char ts[16];
                strftime(ts, sizeof(ts), "%H:%M:%S", &t);
                ImVec4 col = e.active ? ImVec4(1.0f, 0.35f, 0.35f, 1.0f) : ImVec4(0.75f, 0.75f, 0.75f, 1.0f);
                ImGui::TextColored(col, "%s %s %.4f MHz %.0f s%s", ts, e.label.c_str(), e.freqHz / 1e6, e.seconds, e.active ? " (rec)" : "");
                if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s", e.file.c_str()); }
            }
            ImGui::TextDisabled("Saved to recordings/signal_identifier");
            if (ImGui::IsItemHovered()) { ImGui::SetTooltip("%s\nLog: autorecord_log.csv", autoRecFolder().c_str()); }
        }
    }

    void saveSetting(const char* key, const json& v) {
        config.acquire();
        config.conf[name][key] = v;
        config.release(true);
    }

    // ---- Actions ------------------------------------------------------------

    // Tune the Radio module to a signal and pick a matching demodulator
    static void listen(const sigid::TrackedSignal& s) {
        receiver::defer([s] { listenNow(s); });
    }

    static void listenNow(const sigid::TrackedSignal& s) {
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
        receiver::defer([s] { openDecoderNow(s); });
    }

    static void openDecoderNow(const sigid::TrackedSignal& s) {
        // "utility_decoder:<mode>": one module, many modes
        std::string module = s.cls.decoder, utilMode;
        if (module.rfind("utility_decoder:", 0) == 0) {
            utilMode = module.substr(16);
            module = "utility_decoder";
        }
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
        // The pager decoder handles POCSAG and FLEX: pick the one the identifier saw
        if (module == "pager_decoder" && core::modComManager.interfaceExists(inst)) {
            const int PAGER_IFACE_CMD_SET_PROTOCOL = 0;
            int proto = s.cls.label.find("FLEX") != std::string::npos ? 1 : 0;
            core::modComManager.callInterface(inst, PAGER_IFACE_CMD_SET_PROTOCOL, &proto, NULL);
        }
        if (!utilMode.empty() && core::modComManager.interfaceExists(inst)) {
            const int UTILITY_DECODER_IFACE_CMD_SET_MODE = 0;
            core::modComManager.callInterface(inst, UTILITY_DECODER_IFACE_CMD_SET_MODE, &utilMode, NULL);
        }
        tuner::tune(tuner::TUNER_MODE_NORMAL, inst, s.freqHz);
    }

    // Friendly instance names for the decoders in this fork
    static std::string instanceNameFor(const std::string& module) {
        static const std::pair<const char*, const char*> names[] = {
            { "acars_decoder", "ACARS Decoder" }, { "pager_decoder", "Pager Decoder" }, { "tetra_decoder", "TETRA Decoder" },
            { "adsb_decoder", "ADS-B Decoder" }, { "ais_decoder", "AIS Decoder" }, { "aprs_decoder", "APRS Decoder" },
            { "radiosonde_decoder", "Radiosonde Decoder" }, { "dmr_decoder", "DMR Decoder" },
            { "ism_decoder", "ISM Sensor Decoder" }, { "apt_decoder", "NOAA APT Decoder" }, { "text_decoder", "Text Decoder" },
            { "image_decoder", "SSTV / Fax Decoder" }, { "dsc_decoder", "DSC Decoder" }, { "vdl2_decoder", "VDL2 Decoder" },
            { "beacon406_decoder", "406 MHz Beacon Decoder" }, { "meteor_demodulator", "Meteor Demodulator" },
            { "utility_decoder", "Utility Decoder" },
        };
        if (module.rfind("utility_decoder:", 0) == 0) { return "Utility Decoder"; }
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
        std::string d = s.cls.decoder;
        if (d.rfind("utility_decoder:", 0) == 0) { d = "utility_decoder"; }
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
        if (ImGui::Checkbox(CONCAT("Boxes on waterfall##sigid_boxes_", _this->name), &_this->showBoxes)) {
            _this->saveSetting("showBoxes", _this->showBoxes);
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("Outline each identified signal where it appears in the waterfall.\n"
                              "Click a tag to decode or listen; right click for more.");
        }
        if (ImGui::Checkbox(CONCAT("Active signals only##sigid_active_", _this->name), &_this->activeOnly)) {
            _this->saveSetting("activeOnly", _this->activeOnly);
        }
        if (ImGui::Button(CONCAT("Clear##sigid_clear_", _this->name), ImVec2(menuWidth, 0))) {
            _this->analyzer.clear();
            std::lock_guard<std::mutex> lck(_this->marksMtx);
            _this->marks.clear();
        }

        _this->autoRecMenu();

        ImGui::Separator();
        ImGui::TextUnformatted("Band scan");
        // The worker reads these while scanning: edit copies and store them under mapMtx.
        // Only this (GUI) thread writes them, so reading them here without the lock is safe.
        double lo = _this->scanStartMHz, hi = _this->scanStopMHz;
        int dwell = _this->dwellPasses;
        int extra = _this->extraPasses;
        ImGui::LeftLabel("From (MHz)");
        ImGui::FillWidth();
        if (ImGui::InputDouble(CONCAT("##sigid_scan_lo_", _this->name), &lo, 1.0, 10.0, "%.3f")) {
            _this->setScanRange(lo, hi);
        }
        ImGui::LeftLabel("To (MHz)");
        ImGui::FillWidth();
        if (ImGui::InputDouble(CONCAT("##sigid_scan_hi_", _this->name), &hi, 1.0, 10.0, "%.3f")) {
            _this->setScanRange(lo, hi);
        }
        ImGui::LeftLabel("Passes per step");
        ImGui::FillWidth();
        if (ImGui::SliderInt(CONCAT("##sigid_dwell_", _this->name), &dwell, 1, 10)) {
            {
                std::lock_guard<std::mutex> lck(_this->mapMtx);
                _this->dwellPasses = dwell;
            }
            _this->saveSetting("dwellPasses", dwell);
        }
        ImGui::LeftLabel("Wait for bursts");
        ImGui::FillWidth();
        if (ImGui::SliderInt(CONCAT("##sigid_extra_", _this->name), &extra, 0, 30, "up to %d more passes")) {
            {
                std::lock_guard<std::mutex> lck(_this->mapMtx);
                _this->extraPasses = extra;
            }
            _this->saveSetting("extraPasses", extra);
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("Stay longer at a step while signals come and go, or until a signal seen there\n"
                              "on an earlier sweep shows up again (pagers and beacons send every few seconds).");
        }
        struct Preset { const char* name; double lo, hi; };
        static const Preset presets[] = {
            { "FM broadcast", 87.5, 108.0 }, { "Airband", 118.0, 137.0 }, { "VHF 2 m and marine", 144.0, 163.0 },
            { "UHF 380-470", 380.0, 470.0 }, { "ISM 433", 433.0, 435.0 }, { "Everything (25-1700)", 25.0, 1700.0 },
        };
        ImGui::LeftLabel("Preset");
        ImGui::FillWidth();
        if (ImGui::BeginCombo(CONCAT("##sigid_preset_", _this->name), "choose...")) {
            for (const auto& p : presets) {
                if (ImGui::Selectable(p.name)) { _this->setScanRange(p.lo, p.hi); }
            }
            ImGui::EndCombo();
        }
        if (!_this->scanning) {
            float half = (menuWidth - ImGui::GetStyle().ItemSpacing.x) / 2.0f;
            if (ImGui::Button(CONCAT("Start scan##sigid_scan_", _this->name), ImVec2(half, 0))) { _this->startScan(); }
            ImGui::SameLine();
            if (ImGui::Button(CONCAT("Watch here##sigid_watch_", _this->name), ImVec2(half, 0))) { _this->startWatch(); }
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("Stay on the current view and map everything that transmits, however rarely.");
            }
        }
        else {
            bool w = _this->watching;
            if (ImGui::Button(w ? CONCAT("Stop watching##sigid_scan_", _this->name) : CONCAT("Stop scan##sigid_scan_", _this->name), ImVec2(menuWidth, 0))) {
                _this->stopScan();
            }
            std::lock_guard<std::mutex> lck(_this->mapMtx);
            if (_this->watching) {
                ImGui::Text("Watching %.3f MHz for %.0f s", _this->scanCentre / 1e6, nowSec() - _this->watchStart);
            }
            else {
                ImGui::Text("Sweep %d, step %d of %d", _this->sweep + 1, _this->stepIdx + 1, _this->scanSteps);
                ImGui::Text("At %.3f MHz%s", _this->scanCentre / 1e6, _this->extendedNow ? " (waiting for bursts)" : "");
            }
        }
        {
            std::lock_guard<std::mutex> lck(_this->mapMtx);
            ImGui::Text("Band map: %d signals", (int)_this->bandMap.entries().size());
        }
        if (ImGui::Checkbox(CONCAT("Show band map##sigid_map_", _this->name), &_this->showMap)) {
            _this->saveSetting("showMap", _this->showMap);
        }
        ImGui::TextDisabled("Scanning retunes the source; a wider\nsample rate scans faster.");

        if (!_this->enabled) { style::endDisabled(); }
    }

    static void fftRedraw(ImGui::WaterFall::FFTRedrawArgs args, void* ctx) {
        SignalIdentifierModule* _this = (SignalIdentifierModule*)ctx;
        _this->centreHz = gui::waterfall.getCenterFrequency();
        _this->pollTetraCells();
        // Tooltip and menu for the tags drawn last frame, then start this frame's list
        if (_this->enabled) { _this->tagPopups(); }
        _this->hitBoxes.clear();
        if (!_this->enabled) { return; }
        _this->applyPendingTune();
        auto sigs = _this->analyzer.signals();
        if (_this->showLabels) { _this->drawLabels(args, sigs); }
        if (_this->showWindow) { _this->drawWindow(sigs); }
        if (_this->showMap) { _this->drawMap(); }
    }

    void drawLabels(const ImGui::WaterFall::FFTRedrawArgs& args, const std::vector<sigid::TrackedSignal>& sigs) {
        ImDrawList* dl = args.window->DrawList;
        float rowH = ImGui::GetTextLineHeight() + 2.0f;
        sigid::LabelLayout layout;
        std::vector<const sigid::TrackedSignal*> order;
        for (const auto& s : sigs) { order.push_back(&s); }
        std::stable_sort(order.begin(), order.end(), [](auto a, auto b) {
            if (a->activeNow != b->activeNow) { return a->activeNow; }
            if (a->lastSeen != b->lastSeen) { return a->lastSeen > b->lastSeen; }
            if (a->cls.unsure.empty() != b->cls.unsure.empty()) { return a->cls.unsure.empty(); }
            return a->snrDb > b->snrDb;
        });
        dl->PushClipRect(args.min, args.max, true);
        for (const auto* item : order) {
            const auto& s = *item;
            if (activeOnly && !s.activeNow) { continue; }
            double lo = s.freqHz - s.bandwidthHz / 2.0, hi = s.freqHz + s.bandwidthHz / 2.0;
            if (hi < args.lowFreq || lo > args.highFreq) { continue; }
            float x0 = (float)(args.min.x + (lo - args.lowFreq) * args.freqToPixelRatio);
            float x1 = (float)(args.min.x + (hi - args.lowFreq) * args.freqToPixelRatio);
            x0 = std::clamp(x0, args.min.x, args.max.x);
            x1 = std::clamp(std::max(x1, x0 + 2.0f), args.min.x, args.max.x);

            char text[96];
            // A "?" marks an unsure answer (the tooltip says what else it might be)
            snprintf(text, sizeof(text), "%s%s %d%%", sigid::overlayName(s.cls), s.cls.unsure.empty() ? "" : "?",
                     (int)std::round(s.cls.confidence * 100.0f));
            ImVec2 ts = ImGui::CalcTextSize(text);
            float cx = (x0 + x1) / 2.0f;
            if (ts.x + 6 > args.max.x - args.min.x) { continue; }
            float tx0 = std::clamp(cx - ts.x / 2.0f - 3.0f, args.min.x, args.max.x - ts.x - 6.0f);
            float y0 = args.min.y + 2;
            const float bottom = args.min.y + 0.40f * (args.max.y - args.min.y);
            bool placed = false;
            for (int row = 0; row < 2 && y0 + ts.y <= bottom; ++row, y0 += rowH) {
                if (layout.place(tx0, y0, ts.x+6, ts.y, s.cls)) { placed = true; break; }
            }
            if (!placed) { continue; }

            int alpha = s.activeNow ? 255 : 120;
            dl->AddRectFilled(ImVec2(x0, args.min.y), ImVec2(x1, args.max.y), labelColor(s, s.activeNow ? 28 : 12));
            dl->AddRectFilled(ImVec2(tx0, y0), ImVec2(tx0 + ts.x + 6.0f, y0 + ts.y), labelColor(s, alpha));
            dl->AddText(ImVec2(tx0 + 3.0f, y0), IM_COL32(0, 0, 0, 255), text);
            hitBoxes.push_back({ ImVec2(tx0, y0), ImVec2(tx0 + ts.x + 6.0f, y0 + ts.y), s });
        }
        dl->PopClipRect();
    }

    // ---- Boxes on the waterfall ---------------------------------------------

    static void wfRedraw(ImGui::WaterFall::FFTRedrawArgs args, void* ctx) {
        SignalIdentifierModule* _this = (SignalIdentifierModule*)ctx;
        _this->wfRows = (int)(args.max.y - args.min.y);
        if (!_this->enabled || !_this->showBoxes) { return; }
        std::vector<sigid::Mark> ms;
        {
            std::lock_guard<std::mutex> lck(_this->marksMtx);
            ms = _this->marks.marks();
        }
        _this->drawBoxes(args, ms);
    }

    static sigid::TrackedSignal markSignal(const sigid::Mark& m) {
        sigid::TrackedSignal s;
        s.id = m.signalId;
        s.freqHz = m.freqHz;
        s.bandwidthHz = m.bandwidthHz;
        s.snrDb = m.snrDb;
        s.cls = m.cls;
        s.activeNow = true;
        return s;
    }

    // One box per stretch of time a signal was seen: the rows of the captures that saw it. Rows drawn before a
    // retune show the old centre frequency, so each box is shifted by how far the centre has moved since.
    void drawBoxes(const ImGui::WaterFall::FFTRedrawArgs& args, const std::vector<sigid::Mark>& ms) {
        ImDrawList* dl = args.window->DrawList;
        uint64_t now = gui::waterfall.waterfallLinesPushed;
        double centreNow = gui::waterfall.getCenterFrequency();
        float th = ImGui::GetTextLineHeight();
        std::map<int, size_t> newest;
        for (size_t i = 0; i < ms.size(); i++) { newest[ms[i].signalId] = i; }
        sigid::LabelLayout layout;
        std::vector<size_t> order;
        for (size_t i = 0; i < ms.size(); i++) { order.push_back(i); }
        std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) {
            if (ms[a].lastLine != ms[b].lastLine) { return ms[a].lastLine > ms[b].lastLine; }
            return ms[a].snrDb > ms[b].snrDb;
        });

        dl->PushClipRect(args.min, args.max, true);
        for (size_t i : order) {
            const sigid::Mark& m = ms[i];
            if (m.cls.label == "Signal") { continue; }
            double shift = centreNow - m.centreHz;
            double lo = m.freqHz - m.bandwidthHz / 2.0 + shift, hi = m.freqHz + m.bandwidthHz / 2.0 + shift;
            if (hi < args.lowFreq || lo > args.highFreq) { continue; }
            float y0 = args.min.y + (float)(now > m.lastLine ? now - m.lastLine : 0);
            float y1 = args.min.y + (float)(now > m.firstLine ? now - m.firstLine : 0);
            if (y0 >= args.max.y) { continue; }
            y1 = std::min(std::max(y1, y0 + 4.0f), args.max.y);
            float x0 = (float)(args.min.x + (lo - args.lowFreq) * args.freqToPixelRatio);
            float x1 = (float)(args.min.x + (hi - args.lowFreq) * args.freqToPixelRatio);
            x0 = std::clamp(x0, args.min.x, args.max.x);
            x1 = std::clamp(std::max(x1, x0 + 3.0f), args.min.x, args.max.x);

            sigid::TrackedSignal s = markSignal(m);
            dl->AddRectFilled(ImVec2(x0, y0), ImVec2(x1, y1), labelColor(s, 40));
            dl->AddRect(ImVec2(x0, y0), ImVec2(x1, y1), labelColor(s, 230), 0.0f, 0, 1.5f * style::uiScale);

            // A tag on the newest box of each signal, and on any box tall enough to hold one without clutter
            if (newest[m.signalId] != i && (y1 - y0) < 3.0f * th) { continue; }
            const char* text = sigid::overlayName(m.cls);
            ImVec2 tsz = ImGui::CalcTextSize(text);
            float tx = std::clamp(x0, args.min.x, std::max(args.min.x, args.max.x - tsz.x - 6.0f));
            float ty = y0 + 1.0f;
            if (ty + tsz.y > args.max.y || tx + tsz.x + 6 > args.max.x ||
                !layout.place(tx, ty, tsz.x+6, tsz.y, m.cls)) { continue; }
            ImVec2 a(tx, ty), b(tx + tsz.x + 6.0f, ty + tsz.y);
            dl->AddRectFilled(a, b, labelColor(s, 220));
            dl->AddText(ImVec2(tx + 3.0f, ty), IM_COL32(0, 0, 0, 255), text);
            hitBoxes.push_back({ a, b, s });
        }
        dl->PopClipRect();
    }

    // Before the waterfall handles the mouse: a click on a tag decodes or listens (right click: menu), and the
    // waterfall does not also move the VFO
    static void wfInput(ImGui::WaterFall::InputHandlerArgs args, void* ctx) {
        SignalIdentifierModule* _this = (SignalIdentifierModule*)ctx;
        if (_this->clickedInTag) {
            if (!ImGui::IsMouseDown(ImGuiMouseButton_Left) && !ImGui::IsMouseDown(ImGuiMouseButton_Right)) {
                _this->clickedInTag = false;
            }
            gui::waterfall.inputHandled = true;
            return;
        }
        if (!_this->enabled) { return; }
        for (auto it = _this->hitBoxes.rbegin(); it != _this->hitBoxes.rend(); ++it) {
            if (!ImGui::IsMouseHoveringRect(it->min, it->max)) { continue; }
            if (ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
                if (canDecode(it->sig)) { openDecoder(it->sig); }
                else { listen(it->sig); }
                _this->clickedInTag = true;
                gui::waterfall.inputHandled = true;
            }
            else if (ImGui::IsMouseClicked(ImGuiMouseButton_Right)) {
                _this->menuSig = it->sig;
                _this->openMenu = true;
                _this->clickedInTag = true;
                gui::waterfall.inputHandled = true;
            }
            break;
        }
    }

    // TETRA cells the TETRA decoder instances have decoded, fetched once a second (GUI thread)
    void pollTetraCells() {
        auto now = std::chrono::steady_clock::now();
        if (now - lastCellPoll < std::chrono::seconds(1)) { return; }
        lastCellPoll = now;
        std::vector<TetraCellSummary> v;
        for (auto& [inst, it] : core::moduleManager.instances) {
            if (!it.module.info || std::string(it.module.info->name) != "tetra_decoder") { continue; }
            if (!core::modComManager.interfaceExists(inst)) { continue; }
            core::modComManager.callInterface(inst, TETRA_DECODER_IFACE_CMD_GET_CELLS, nullptr, &v);
        }
        tetraCells = std::move(v);
    }

    // Under a signal's details: its TETRA cell, and for an unsure answer what else it might be
    void noteLines(const sigid::TrackedSignal& s) {
        std::string cell = sigid::tetraCellNote(tetraCells, s.cls.label, s.freqHz, (int64_t)std::time(nullptr));
        if (!cell.empty()) { ImGui::TextColored(ImVec4(0.5f, 0.85f, 1.0f, 1.0f), "%s", cell.c_str()); }
        if (!s.cls.unsure.empty()) { ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.3f, 1.0f), "Unsure: %s", s.cls.unsure.c_str()); }
    }

    void tagPopups() {
        if (openMenu) {
            ImGui::OpenPopup("##sigid_tag_menu");
            openMenu = false;
        }
        if (ImGui::BeginPopup("##sigid_tag_menu")) {
            const sigid::TrackedSignal& s = menuSig;
            ImGui::Text("%s  (%d%%)", s.cls.label.c_str(), (int)std::round(s.cls.confidence * 100.0f));
            ImGui::TextDisabled("%.4f MHz, %.1f kHz wide, SNR %.0f dB", s.freqHz / 1e6, s.bandwidthHz / 1e3, s.snrDb);
            if (!s.cls.details.empty()) { ImGui::TextDisabled("%s", s.cls.details.c_str()); }
            noteLines(s);
            ImGui::Separator();
            if (canDecode(s) && ImGui::MenuItem(("Decode in " + instanceNameFor(s.cls.decoder)).c_str())) { openDecoder(s); }
            if (ImGui::MenuItem("Tune to emitter")) {
                receiver::requestEmitter(s.freqHz, s.bandwidthHz, std::numeric_limits<float>::quiet_NaN());
            }
            if (ImGui::MenuItem("Listen")) { listen(s); }
            if (ImGui::MenuItem("Copy frequency")) {
                char f[32];
                snprintf(f, sizeof(f), "%.0f", s.freqHz);
                ImGui::SetClipboardText(f);
            }
            ImGui::EndPopup();
            return;
        }
        for (auto it = hitBoxes.rbegin(); it != hitBoxes.rend(); ++it) {
            if (!ImGui::IsMouseHoveringRect(it->min, it->max)) { continue; }
            const sigid::TrackedSignal& s = it->sig;
            ImGui::BeginTooltip();
            ImGui::Text("%s  (%d%%)", s.cls.label.c_str(), (int)std::round(s.cls.confidence * 100.0f));
            ImGui::TextDisabled("%.4f MHz, %.1f kHz wide, SNR %.0f dB", s.freqHz / 1e6, s.bandwidthHz / 1e3, s.snrDb);
            if (!s.cls.details.empty()) { ImGui::TextDisabled("%s", s.cls.details.c_str()); }
            noteLines(s);
            ImGui::TextUnformatted(canDecode(s) ? ("Click: decode in " + instanceNameFor(s.cls.decoder) + "\nRight click: more").c_str()
                                                : "Click: listen\nRight click: more");
            ImGui::EndTooltip();
            break;
        }
    }

    void drawWindow(const std::vector<sigid::TrackedSignal>& sigs) {
        const auto* vp = ImGui::GetMainViewport();
        const float w = (std::min)(1070.0f, vp->WorkSize.x - 24);
        const float h = (std::min)(320.0f, vp->WorkSize.y * 0.38f);
        ImGui::SetNextWindowPos(ImVec2(vp->WorkPos.x + vp->WorkSize.x - w - 12, vp->WorkPos.y + vp->WorkSize.y - h - 72), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSize(ImVec2(w, h), ImGuiCond_FirstUseEver);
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
                ImGui::TextColored(col, "%s%s", s.cls.label.c_str(), s.cls.unsure.empty() ? "" : "?");
                if (!s.cls.unsure.empty() && ImGui::IsItemHovered()) { ImGui::SetTooltip("Unsure: %s", s.cls.unsure.c_str()); }
                ImGui::TableSetColumnIndex(4);
                char pct[8];
                snprintf(pct, sizeof(pct), "%d%%", (int)std::round(s.cls.confidence * 100.0f));
                ImGui::ProgressBar(s.cls.confidence, ImVec2(-1, 0), pct);
                ImGui::TableSetColumnIndex(5);
                ImGui::TextUnformatted(s.cls.details.c_str());
                {
                    std::string cell = sigid::tetraCellNote(tetraCells, s.cls.label, s.freqHz, (int64_t)std::time(nullptr));
                    if (!cell.empty()) {
                        bool known = cell.rfind("Cell MCC", 0) == 0;
                        ImGui::TextColored(known ? ImVec4(0.5f, 0.85f, 1.0f, 1.0f) : ImVec4(0.6f, 0.6f, 0.6f, 1.0f), "%s", cell.c_str());
                    }
                }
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

    // Band Map: everything found while scanning, as an overview strip and a sortable list
    void drawMap() {
        ImGui::SetNextWindowSize(ImVec2(1000, 460), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowBgAlpha(1.0f);
        bool open = true;
        if (!ImGui::Begin(CONCAT("Band Map##", name), &open)) {
            ImGui::End();
            if (!open) {
                showMap = false;
                saveSetting("showMap", false);
            }
            return;
        }
        std::vector<sigid::MapEntry> list;
        double scanAt;
        {
            std::lock_guard<std::mutex> lck(mapMtx);
            list = bandMap.entries();
            scanAt = scanCentre;
        }
        double lo = std::min(scanStartMHz, scanStopMHz) * 1e6, hi = std::max(scanStartMHz, scanStopMHz) * 1e6;
        if (!list.empty()) {
            lo = std::min(lo, list.front().freqHz);
            hi = std::max(hi, list.back().freqHz);
        }
        if (hi - lo < 1e5) { hi = lo + 1e5; }
        auto xOf = [&](double f, float x0, float W) { return x0 + (float)((f - lo) / (hi - lo)) * W; };

        // Overview: each signal a bar (height = best SNR, colour = kind); click one to go there
        ImVec2 p0 = ImGui::GetCursorScreenPos();
        float W = ImGui::GetContentRegionAvail().x, H = 90.0f;
        ImDrawList* dl = ImGui::GetWindowDrawList();
        dl->AddRectFilled(p0, ImVec2(p0.x + W, p0.y + H), IM_COL32(20, 20, 24, 255));
        for (int k = 0; k <= 10; k++) {
            float x = p0.x + W * k / 10.0f;
            dl->AddLine(ImVec2(x, p0.y), ImVec2(x, p0.y + H), IM_COL32(60, 60, 70, 255));
            char t[24];
            snprintf(t, sizeof(t), "%.2f", (lo + (hi - lo) * k / 10.0) / 1e6);
            dl->AddText(ImVec2(std::min(x + 2, p0.x + W - 50), p0.y + H - 14), IM_COL32(150, 150, 160, 255), t);
        }
        if (scanning) {
            float x = xOf(scanAt, p0.x, W);
            dl->AddLine(ImVec2(x, p0.y), ImVec2(x, p0.y + H), IM_COL32(255, 255, 255, 120), 2.0f);
        }
        ImGui::InvisibleButton(CONCAT("##sigid_overview_", name), ImVec2(W, H));
        bool hov = ImGui::IsItemHovered();
        bool clicked = ImGui::IsItemClicked();
        float mx = ImGui::GetIO().MousePos.x;
        const sigid::MapEntry* nearest = nullptr;
        for (const auto& e : list) {
            float x = xOf(e.freqHz, p0.x, W);
            float h = std::clamp(e.bestSnrDb / 50.0f, 0.05f, 1.0f) * (H - 18);
            dl->AddRectFilled(ImVec2(x - 1.5f, p0.y + H - 16 - h), ImVec2(x + 1.5f, p0.y + H - 16), groupColor(sigid::signalGroup(e.cls), 255));
            if (!nearest || std::abs(x - mx) < std::abs(xOf(nearest->freqHz, p0.x, W) - mx)) { nearest = &e; }
        }
        if (hov && nearest && std::abs(xOf(nearest->freqHz, p0.x, W) - mx) < 8) {
            ImGui::SetTooltip("%.4f MHz  %s\n%s\nbest %.0f dB, seen %d times\nclick to tune", nearest->freqHz / 1e6, nearest->cls.label.c_str(),
                              nearest->cls.details.c_str(), nearest->bestSnrDb, nearest->hits);
            if (clicked) { goTo(*nearest, 0); }
        }
        const char* groups[] = { "decoder", "voice", "digital", "carrier", "unknown" };
        const char* names[] = { "has a decoder", "listen", "other digital", "carrier", "unsure" };
        for (int g = 0; g < 5; g++) {
            if (g) { ImGui::SameLine(); }
            ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(groupColor(groups[g], 255)), "%s", names[g]);
        }

        ImGui::SetNextItemWidth(220);
        ImGui::InputTextWithHint(CONCAT("##sigid_filter_", name), "filter (e.g. DMR)", mapFilter, sizeof(mapFilter));
        ImGui::SameLine();
        ImGui::Checkbox(CONCAT("Hide carriers and unsure##sigid_hide_", name), &hideWeak);
        ImGui::SameLine();
        if (ImGui::Button(CONCAT("Export CSV##sigid_csv_", name))) { exportMap(); }
        ImGui::SameLine();
        if (ImGui::Button(CONCAT("Clear map##sigid_mapclr_", name))) {
            std::lock_guard<std::mutex> lck(mapMtx);
            bandMap.clear();
        }
        if (!mapStatus.empty()) { ImGui::TextDisabled("%s", mapStatus.c_str()); }

        std::string filt = mapFilter;
        std::transform(filt.begin(), filt.end(), filt.begin(), [](unsigned char c) { return (char)tolower(c); });
        ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_Resizable | ImGuiTableFlags_ScrollY |
                                ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_Sortable;
        if (ImGui::BeginTable(CONCAT("##sigid_map_", name), 7, flags)) {
            ImGui::TableSetupScrollFreeze(0, 1);
            float em = ImGui::CalcTextSize("M").x;
            ImGui::TableSetupColumn("Frequency", ImGuiTableColumnFlags_WidthFixed | ImGuiTableColumnFlags_DefaultSort, 9 * em, 0);
            ImGui::TableSetupColumn("Type", ImGuiTableColumnFlags_WidthFixed, 13 * em, 1);
            ImGui::TableSetupColumn("Details", ImGuiTableColumnFlags_WidthStretch | ImGuiTableColumnFlags_NoSort, 0, 2);
            ImGui::TableSetupColumn("Bandwidth", ImGuiTableColumnFlags_WidthFixed, 6 * em, 3);
            ImGui::TableSetupColumn("Best SNR", ImGuiTableColumnFlags_WidthFixed | ImGuiTableColumnFlags_PreferSortDescending, 5 * em, 4);
            ImGui::TableSetupColumn("Seen", ImGuiTableColumnFlags_WidthFixed | ImGuiTableColumnFlags_PreferSortDescending, 4 * em, 5);
            ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed | ImGuiTableColumnFlags_NoSort, 11 * em, 6);
            ImGui::TableHeadersRow();
            if (ImGuiTableSortSpecs* ss = ImGui::TableGetSortSpecs()) {
                if (ss->SpecsCount > 0) {
                    int col = (int)ss->Specs[0].ColumnUserID;
                    bool asc = ss->Specs[0].SortDirection == ImGuiSortDirection_Ascending;
                    std::stable_sort(list.begin(), list.end(), [&](const sigid::MapEntry& a, const sigid::MapEntry& b) {
                        if (col == 1) {
                            int c = a.cls.label.compare(b.cls.label);
                            return asc ? c < 0 : c > 0;
                        }
                        double x = a.freqHz, y = b.freqHz;
                        if (col == 3) { x = a.bandwidthHz; y = b.bandwidthHz; }
                        else if (col == 4) { x = a.bestSnrDb; y = b.bestSnrDb; }
                        else if (col == 5) { x = a.hits; y = b.hits; }
                        return asc ? x < y : x > y;
                    });
                }
            }
            for (const auto& e : list) {
                std::string g = sigid::signalGroup(e.cls);
                if (hideWeak && (g == "carrier" || g == "unknown")) { continue; }
                if (!filt.empty()) {
                    std::string l = e.cls.label + " " + e.cls.details;
                    std::transform(l.begin(), l.end(), l.begin(), [](unsigned char c) { return (char)tolower(c); });
                    if (l.find(filt) == std::string::npos) { continue; }
                }
                ImGui::TableNextRow();
                ImGui::PushID(e.id);
                ImGui::TableSetColumnIndex(0);
                ImGui::Text("%.4f MHz", e.freqHz / 1e6);
                ImGui::TableSetColumnIndex(1);
                ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(groupColor(g, 255)), "%s", e.cls.label.c_str());
                ImGui::TableSetColumnIndex(2);
                ImGui::TextUnformatted(e.cls.details.c_str());
                ImGui::TableSetColumnIndex(3);
                if (e.bandwidthHz >= 1e6) { ImGui::Text("%.2f MHz", e.bandwidthHz / 1e6); }
                else { ImGui::Text("%.1f kHz", e.bandwidthHz / 1e3); }
                ImGui::TableSetColumnIndex(4);
                ImGui::Text("%.0f dB", e.bestSnrDb);
                ImGui::TableSetColumnIndex(5);
                ImGui::Text("%d", e.hits);
                ImGui::TableSetColumnIndex(6);
                if (ImGui::SmallButton("Go")) { goTo(e, 0); }
                ImGui::SameLine();
                if (ImGui::SmallButton("Listen")) { goTo(e, 1); }
                sigid::TrackedSignal ts;
                ts.cls = e.cls;
                if (canDecode(ts)) {
                    ImGui::SameLine();
                    if (ImGui::SmallButton("Decode")) { goTo(e, 2); }
                }
                ImGui::PopID();
            }
            ImGui::EndTable();
        }
        ImGui::End();
        if (!open) {
            showMap = false;
            saveSetting("showMap", false);
        }
    }

    void closeWindow() {
        showWindow = false;
        saveSetting("showWindow", false);
    }

    std::string name;
    bool enabled = false;
    bool probing = false;
    std::atomic<bool> fastScan{ false };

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
    bool showWindow = false;
    bool showLabels = true;
    bool activeOnly = false;

    // Band scan
    std::mutex mapMtx;
    sigid::BandMap bandMap;
    std::atomic<bool> scanning{ false };
    // Guarded by mapMtx (the GUI thread, their only writer, may read them without it)
    double scanStartMHz = 87.5, scanStopMHz = 108.0;
    int dwellPasses = 2;
    int extraPasses = 8;
    // Guarded by mapMtx
    int stepIdx = 0, passesHere = 0, scanSteps = 0, sweep = 0;
    std::atomic<bool> watching{ false };   // watch mode: no stepping (written under mapMtx)
    bool extendedNow = false;     // staying past the base dwell, waiting for bursts
    double visitStart = 0, watchStart = 0;
    std::vector<sigid::TrackedSignal> prevPass;   // window-local active signals of the previous pass
    double scanCentre = 0;
    bool tunePending = false;   // the worker asked for a retune to tuneTo; the GUI thread carries it out
    double tuneTo = 0;
    bool showMap = false;
    std::atomic<int> settle{ 0 };
    char mapFilter[64] = "";
    bool hideWeak = false;
    std::string mapStatus;

    EventHandler<ImGui::WaterFall::FFTRedrawArgs> fftRedrawHandler;
    EventHandler<ImGui::WaterFall::FFTRedrawArgs> wfRedrawHandler;
    EventHandler<ImGui::WaterFall::InputHandlerArgs> inputHandler;

    // Auto record
    sigid::AutoRecorder autorec;
    std::atomic<double> centreHz{ 0.0 };
    std::vector<TetraCellSummary> tetraCells;   // GUI thread only
    std::chrono::steady_clock::time_point lastCellPoll;   // waterfall centre, copied each frame for the IQ thread
    bool arEnabled = false;
    char arTypes[256] = "TETRA uplink, NFM voice, DMR, POCSAG, Radiosonde";
    float arMinConf = 0.6f;
    float arHang = 4.0f;
    float arMaxSec = 300.0f;
    float arMaxMB = 2000.0f;

    // Waterfall boxes
    bool showBoxes = true;
    std::mutex marksMtx;
    sigid::MarkHistory marks;                 // guarded by marksMtx
    uint64_t snapStartLine = 0, snapEndLine = 0;   // guarded by snapMtx
    std::atomic<int> wfRows{ 1000 };          // waterfall height in rows, from the GUI
    // Clickable tags drawn last frame (GUI thread only)
    struct HitBox {
        ImVec2 min, max;
        sigid::TrackedSignal sig;
    };
    std::vector<HitBox> hitBoxes;
    bool clickedInTag = false;
    sigid::TrackedSignal menuSig;
    bool openMenu = false;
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
