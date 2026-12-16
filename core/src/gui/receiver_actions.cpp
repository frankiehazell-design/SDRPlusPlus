#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <gui/receiver_actions.h>
#include <gui/gui.h>
#include <gui/style.h>
#include <gui/menus/source.h>
#include <utils/hrfreq.h>
#include <signal_path/signal_path.h>
#include <core.h>
#include <algorithm>
#include <cmath>
#include <vector>

namespace receiver {
namespace {
    std::vector<std::function<void()>> pending;
    Signal signal;
    std::string identifier, radio, status, mode, startedDecoder, chosenSource;
    double deadline = 0, nextPoll = 0, initialCenter = 0;
    float radioWidth = 0;
    bool querying = false;
    struct ScanRange { std::string name; double lo = 0, hi = 0; };
    ScanRange chosen;
    struct Scanner {
        bool active = false, listening = false, hold = false;
        ScanRange range;
        double bandwidth = 0, center = 0, next = 0, timeout = 0, target = 0;
        int window = 0, windows = 1, passes = 0, sweep = 1, hits = 0;
        std::string channel, source, notice;
        ScanFrame frame;
        std::vector<Signal> previous;
        double after = -1;
    } scan;
    int listenSeconds = 8;
    float minimumSnr = 10;
    bool includeStereo = true;

    ScanRange selectedRange() {
        if (chosen.hi > chosen.lo && chosenSource == sourcemenu::selectedSource) { return chosen; }
        auto& wf = gui::waterfall;
        const auto center = wf.getCenterFrequency() + wf.getViewOffset();
        const auto half = wf.getViewBandwidth()/2;
        return {"Current view", std::max(0.0,center-half), center+half};
    }

    std::string instance(const std::string& type) {
        std::string match;
        for (const auto& [name, inst] : core::moduleManager.instances) {
            if (type != inst.module.info->name) { continue; }
            if (name == gui::waterfall.selectedVFO) { return name; }
            if (match.empty() || inst.instance->isEnabled()) { match = name; }
        }
        return match;
    }

    bool identify(IdentifierCommand command) {
        return !identifier.empty() && core::modComManager.interfaceExists(identifier)
            && core::modComManager.getModuleName(identifier) == "signal_identifier"
            && core::modComManager.callInterface(identifier, command, &signal, nullptr);
    }

    void finishQuery() {
        if (querying) { identify(EndQuery); }
        querying = false;
    }

    void saveTune(const std::string& channel) {
        core::configManager.acquire();
        auto& conf = core::configManager.conf;
        conf["frequency"] = gui::waterfall.getCenterFrequency();
        for (const auto& name : {channel, signal.decoderPanel}) {
            auto it = gui::waterfall.vfos.find(name);
            if (it != gui::waterfall.vfos.end()) { conf["vfoOffsets"][name] = it->second->generalOffset; }
        }
        core::configManager.release(true);
    }

    void applyMatch(bool manual = false) {
        finishQuery();
        const auto& d = signal.decoder;
        const bool analog = d.rfind("radio:", 0) == 0;
        if (!manual && (signal.confidence < 0.60f || !signal.unsure.empty())) {
            status = "Uncertain match. Mode and decoder unchanged.";
            return;
        }
        std::string suggested;
        if (analog) { suggested = d.substr(6); }
        else if (d == "acars_decoder" || d == "vdl2_decoder") { suggested = "AM"; }
        else if (d == "dmr_decoder" || d == "pager_decoder" || d == "aprs_decoder" ||
                 d == "ais_decoder" || d == "radiosonde_decoder" || d == "apt_decoder") { suggested = "NFM"; }
        else if (signal.label == "Carrier / CW" || signal.label == "CW" || signal.label == "Morse") { suggested = "CW"; }
        else if (d == "utility_decoder:ft8" || d == "utility_decoder:ft4" || d == "utility_decoder:wspr" ||
                 d == "text_decoder" || d.rfind("utility_decoder:olivia", 0) == 0) { suggested = "USB"; }

        // Radio interface commands are defined by the optional radio module.
        int demod = bandplan::demodIndex(suggested);
        if (demod >= 0 && gui::waterfall.vfos.count(radio) && core::modComManager.interfaceExists(radio)
            && core::modComManager.getModuleName(radio) == "radio") {
            core::modComManager.callInterface(radio, 1, &demod, nullptr);
            float width = suggested == "USB" && !analog ? 3000.0f :
                (float)std::clamp(signal.width * 1.2, 100.0, 250000.0);
            if (analog && suggested == "NFM") { width = std::clamp(width, 12500.0f, 25000.0f); }
            if (analog && suggested == "WFM") { width = std::clamp(width, 150000.0f, 200000.0f); }
            core::modComManager.callInterface(radio, 3, &width, nullptr);
            core::modComManager.callInterface(radio, 2, nullptr, &radioWidth);
            mode = suggested;
            const double offset = mode == "USB" ? -radioWidth/2 : mode == "LSB" ? radioWidth/2 : 0;
            tuner::normalTuning(radio, signal.hz + offset);
        }
        if (!d.empty() && !analog) {
            const auto previous = instance(d.substr(0,d.find(':')));
            const bool wasOn = !previous.empty() && core::moduleManager.instanceEnabled(previous);
            identify(Decode);
            if (!signal.decoderPanel.empty()) {
                if (!wasOn) { startedDecoder = signal.decoderPanel; }
                gui::waterfall.selectVFO(signal.decoderPanel);
                status = d == "dmr_decoder" ? "DMR decoder tuned. Review its notice before first use." :
                    "Decoder tuned. Open its panel to see output and settings.";
            }
            else { status = "Matching decoder unavailable in this build."; }
        }
        else { status = mode.empty() ? "No supported mode identified." : "Radio set to the detected mode."; }
        saveTune(radio);
    }
}

void defer(std::function<void()> action) { pending.emplace_back(std::move(action)); }

bool temporaryDecoder(const std::string& name) { return !name.empty() && name == startedDecoder; }

static void clearChannel() {
    finishQuery();
    if (!startedDecoder.empty() && core::moduleManager.instances.count(startedDecoder) &&
        core::moduleManager.instanceEnabled(startedDecoder)) {
        core::moduleManager.disableInstance(startedDecoder);
    }
    startedDecoder.clear();
    signal = {};
    mode.clear();
}

static void stopScanner(const std::string& reason) {
    if (scan.active) {
        identify(EndQuery);
        sigpath::sinkManager.setScanMuted(radio,false);
    }
    scan.active = false;
    scan.notice = reason;
}

void leaveEmitter() {
    stopScanner("");
    clearChannel();
}

void setScanRange(const std::string& name, double low, double high) {
    chosen = {name, low, high};
    chosenSource = sourcemenu::selectedSource;
}

bool scanActive() { return scan.active; }

std::string scanRangeText() {
    const auto r = scan.active ? scan.range : selectedRange();
    return r.name + "   " + hrfreq::toString(r.lo) + " - " + hrfreq::toString(r.hi);
}

static bool readScan() {
    return core::modComManager.interfaceExists(identifier) &&
        core::modComManager.getModuleName(identifier) == "signal_identifier" &&
        core::modComManager.callInterface(identifier, ReadScan, &scan.frame, nullptr);
}

static void beginWindow(bool retune) {
    auto& wf = gui::waterfall;
    sigpath::sinkManager.setScanMuted(radio,true);
    clearChannel();
    if (retune && !wf.centerFrequencyLocked) {
        // Each window owns a non-overlapping part of the range. Keep the
        // outer 10% of the receiver on either side clear of filter roll-off.
        const double step = (scan.range.hi-scan.range.lo) / scan.windows;
        const double mid = scan.range.lo + (scan.window+0.5)*step;
        if (std::abs(wf.getCenterFrequency()-mid) > 0.5) {
            tuner::centerTuning(radio, std::round(mid));
        }
        const double span = std::min(scan.bandwidth,scan.range.hi-scan.range.lo);
        wf.setViewBandwidth(span);
        gui::mainWindow.setViewBandwidthSlider(scan.bandwidth <= 1000 ? 1 :
            std::sqrt(std::max(0.0,(span-1000)/(scan.bandwidth-1000))));
        wf.setViewOffset(0);
    }
    scan.center = wf.getCenterFrequency();
    wf.selectVFO(radio);
    scan.channel = radio;
    scan.target = wf.vfos.at(radio)->generalOffset;
    scan.listening = scan.hold = false;
    scan.previous.clear();
    scan.passes = 0;
    scan.next = ImGui::GetTime() + 0.12;
    scan.timeout = scan.next + 12;
    if (!readScan()) { stopScanner("Signal Identifier is unavailable."); }
}

void toggleScan() {
    defer([] {
        if (scan.active) { stopScanner("Scan stopped."); return; }
        gui::mainWindow.openPanel("Signal details");
        auto& wf = gui::waterfall;
        const auto r = selectedRange();
        leaveEmitter();
        scan = {};
        scan.range = r;
        identifier = instance("signal_identifier");
        radio = instance("radio");
        if (identifier.empty() || radio.empty() || !core::modComManager.interfaceExists(identifier)) {
            scan.notice = "Scanning needs the Radio and Signal Identifier modules.";
            return;
        }
        if ((!gui::mainWindow.isPlaying() && gui::mainWindow.playButtonLocked) || sourcemenu::selectedSource.empty()) {
            scan.notice = "Choose an available source first.";
            return;
        }
        if (!core::moduleManager.instanceEnabled(radio)) { core::moduleManager.enableInstance(radio); }
        if (!wf.vfos.count(radio)) { scan.notice = "No radio channel is available."; return; }
        if (!gui::mainWindow.isPlaying()) { gui::mainWindow.setPlayState(true); }
        scan.source = sourcemenu::selectedSource;
        scan.bandwidth = wf.getBandwidth();
        if (wf.centerFrequencyLocked) {
            scan.range.lo = std::max(r.lo, wf.getCenterFrequency() - scan.bandwidth/2);
            scan.range.hi = std::min(r.hi, wf.getCenterFrequency() + scan.bandwidth/2);
        }
        const double span = scan.range.hi-scan.range.lo;
        if (scan.bandwidth <= 0 || span <= 0 || span/(0.8*scan.bandwidth) > 1000000) {
            scan.notice = "Choose a range covered by this source.";
            return;
        }
        if (!wf.centerFrequencyLocked) { scan.windows = (int)std::ceil(span / (0.8 * scan.bandwidth)); }
        identify(StopScan);
        if (!identify(BeginQuery)) { scan.notice = "Could not start Signal Identifier."; return; }
        scan.active = true;
        wf.selectVFO(radio);
        beginWindow(true);
    });
}

static void advanceScanner() {
    // Recheck the current window instead of tuning to stale hits from
    // before the listening period. A voice transmission may have ended.
    if (!scan.listening) {
        scan.after = -1;
        if (++scan.window == scan.windows) { scan.window = 0; ++scan.sweep; }
    }
    beginWindow(!scan.listening);
}

static void updateScanner() {
    auto& wf = gui::waterfall;
    if (!gui::mainWindow.isPlaying() || !wf.vfos.count(radio) || scan.source != sourcemenu::selectedSource ||
        wf.getBandwidth() != scan.bandwidth || std::abs(wf.getCenterFrequency()-scan.center) > 1) {
        stopScanner("Scan stopped after a receiver change.");
        return;
    }
    const double now = ImGui::GetTime();
    auto channel = wf.vfos.find(scan.channel);
    if (channel == wf.vfos.end() || wf.selectedVFO != scan.channel || gui::freqSelect.frequencyChanged ||
        std::abs(channel->second->generalOffset - scan.target) > 1) {
        stopScanner("Scan stopped after manual tuning.");
        return;
    }
    if (scan.listening) {
        if (!scan.hold && now >= scan.next) { advanceScanner(); }
        return;
    }
    if (now < scan.next) { return; }
    scan.next = now + 0.08;
    const auto last = scan.frame.pass;
    if (now > scan.timeout || !readScan()) {
        stopScanner("No fresh analysis. Check the input and Signal Identifier.");
        return;
    }
    if (last == scan.frame.pass) { return; }
    if (++scan.passes == 1) { return; } // Skip the capture spanning a retune.
    const double step = (scan.range.hi - scan.range.lo)/scan.windows;
    const double lo = scan.range.lo + scan.window*step;
    for (const auto& hit : scan.frame.signals) {
        const bool weakStereo = includeStereo && hit.fmPilot;
        if (hit.hz < lo || hit.hz > lo + step || hit.hz <= scan.after || (hit.snr < minimumSnr && !weakStereo) ||
            (hit.hz == lo + step && scan.window+1 != scan.windows)) { continue; }
        const auto same = [&](const Signal& prev) {
            const bool bothPilots = weakStereo && prev.fmPilot;
            return prev.decoder == hit.decoder && prev.label == hit.label &&
                (bothPilots || (prev.snr >= minimumSnr && hit.snr >= minimumSnr)) &&
                std::abs(prev.hz-hit.hz) <= std::max(bothPilots ? 15000.0 : 500.0, std::min(hit.width,prev.width)*0.35);
        };
        if (std::none_of(scan.previous.begin(),scan.previous.end(),same)) { continue; }
        signal = hit;
        gui::waterfall.selectVFO(radio);
        tuner::normalTuning(radio,signal.hz);
        applyMatch();
        sigpath::sinkManager.setScanMuted(radio,hit.decoder.rfind("radio:",0) != 0);
        scan.listening = true;
        scan.channel = wf.selectedVFO;
        scan.center = wf.getCenterFrequency();
        scan.target = wf.vfos.at(scan.channel)->generalOffset;
        scan.after = hit.hz + std::max(hit.fmPilot ? 75000.0 : 1000.0,hit.width*0.5);
        ++scan.hits;
        scan.next = now + listenSeconds;
        return;
    }
    scan.previous = scan.frame.signals;
    if (scan.passes >= 3) { advanceScanner(); }
}

void requestEmitter(double hz, double width, float level) {
    defer([=] {
        leaveEmitter();
        signal.hz = std::round(hz);
        signal.width = width;
        signal.level = level;
        mode.clear();
        identifier = instance("signal_identifier");
        radio = instance("radio");
        if (!radio.empty() && !core::moduleManager.instanceEnabled(radio)) { core::moduleManager.enableInstance(radio); }
        const auto channel = radio.empty() ? gui::waterfall.selectedVFO : radio;
        identify(StopScan);
        gui::waterfall.selectVFO(channel);
        tuner::normalTuning(channel, signal.hz);
        initialCenter = gui::waterfall.getCenterFrequency();
        saveTune(channel);
        gui::mainWindow.openPanel("Signal details");
        querying = identify(BeginQuery);
        status = querying ? "Identifying signal..." : "Signal Identifier unavailable. Tuned by frequency.";
        deadline = ImGui::GetTime() + 5;
        nextPoll = 0;
    });
}

void update() {
    if (!startedDecoder.empty() && (!core::moduleManager.instances.count(startedDecoder) ||
        !core::moduleManager.instanceEnabled(startedDecoder))) { startedDecoder.clear(); }
    std::vector<std::function<void()>> work;
    pending.swap(work);
    for (auto& action : work) { action(); }
    if (scan.active) { updateScanner(); }
    if (!querying) { return; }
    auto it = gui::waterfall.vfos.find(radio);
    if (gui::waterfall.getCenterFrequency() != initialCenter ||
        (!radio.empty() && (it == gui::waterfall.vfos.end() || gui::waterfall.selectedVFO != radio ||
         std::abs(initialCenter + it->second->generalOffset - signal.hz) > 1))) {
        finishQuery();
        status = "Identification cancelled after a tuning change.";
        return;
    }
    const double now = ImGui::GetTime();
    if (now < nextPoll) { return; }
    nextPoll = now + 0.12;
    if (identify(PollQuery) && !signal.label.empty()) {
        // Let the analyser accumulate votes on an ambiguous first capture.
        if (now < deadline - 2 && gui::mainWindow.isPlaying() &&
            (signal.confidence < 0.60f || !signal.unsure.empty())) {
            status = "Checking another sample...";
            return;
        }
        applyMatch();
    }
    else if (now >= deadline || !gui::mainWindow.isPlaying()) {
        finishQuery();
        status = "No live match. Tuned by frequency only.";
    }
}

void drawDetails(void*) {
    ImGui::TextWrapped("%s",scanRangeText().c_str());
    if (scan.active) {
        ImGui::TextColored(ImGui::GetStyleColorVec4(ImGuiCol_CheckMark), "%s  |  %d / %d  |  %d %s",
            scan.hold ? "Holding" : scan.listening ? "Tuned" : "Scanning", scan.window+1, scan.windows,
            scan.hits, scan.hits == 1 ? "hit" : "hits");
        if (scan.listening && !scan.hold) {
            ImGui::ProgressBar((float)std::clamp((scan.next-ImGui::GetTime())/listenSeconds,0.0,1.0), ImVec2(-1,4*style::uiScale),"");
        }
        if (ImGui::Button("Stop scan")) { toggleScan(); }
        ImGui::SameLine();
        ImGui::BeginDisabled(!scan.listening);
        if (ImGui::Button(scan.hold ? "Resume" : "Hold")) {
            scan.hold = !scan.hold;
            scan.next = ImGui::GetTime() + listenSeconds;
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        if (ImGui::Button("Next")) { defer([] { if (scan.active) { advanceScanner(); } }); }
        if (scan.listening && signal.decoder.rfind("radio:",0) != 0) {
            ImGui::TextDisabled("Radio muted during digital decoding");
        }
    }
    else {
        if (ImGui::Button("Scan range")) { toggleScan(); }
        ImGui::SameLine();
        if (ImGui::Button("Ranges")) { showRanges(); }
        if (chosen.hi > chosen.lo) {
            ImGui::SameLine();
            if (ImGui::Button("Use view")) { chosen = {}; }
        }
        if (!scan.notice.empty()) { ImGui::TextWrapped("%s",scan.notice.c_str()); }
    }
    if (ImGui::TreeNode("Scan settings")) {
        ImGui::SetNextItemWidth(-1);
        ImGui::SliderInt("##seconds", &listenSeconds, 2, 60, "Listen for %d s");
        ImGui::SetNextItemWidth(-1);
        ImGui::SliderFloat("##snr",&minimumSnr,8,35,"Minimum SNR  %.0f dB");
        ImGui::Checkbox("Include weak stereo FM", &includeStereo);
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("Allow broadcast FM down to 4 dB SNR when two captures confirm a 19 kHz pilot."); }
        ImGui::TextWrapped("Only matching signals seen in two consecutive samples are selected. Each sweep repeats until stopped.");
        ImGui::TreePop();
    }
    ImGui::Separator();
    if (!signal.hz) {
        if (scan.active) { ImGui::Text("Sweep %d   %.6f MHz",scan.sweep,scan.center/1e6); }
        else { ImGui::TextWrapped("Right-click a red box in the spectrum and select Tune to emitter."); }
        return;
    }
    ImGui::TextColored(ImGui::GetStyleColorVec4(ImGuiCol_CheckMark), "%.6f MHz", signal.hz / 1e6);
    if (!signal.label.empty()) {
        ImGui::TextWrapped("%s  (%.0f%% confidence)", signal.label.c_str(), signal.confidence * 100);
        ImGui::TextWrapped("%s", signal.details.c_str());
        ImGui::Text("SNR  %.1f dB", signal.snr);
        if (!signal.unsure.empty()) { ImGui::TextWrapped("%s", signal.unsure.c_str()); }
    }
    ImGui::Text("Signal width  %.2f kHz", signal.width / 1000);
    if (std::isfinite(signal.level)) { ImGui::Text("Peak  %.1f dBFS", signal.level); }
    if (!mode.empty()) { ImGui::Text("Radio  %s   %.2f kHz", mode.c_str(), radioWidth / 1000); }
    ImGui::TextWrapped("%s", status.c_str());
    if (!querying && !scan.active && signal.hz >= 87500000 && signal.hz <= 108000000 && mode != "WFM") {
        ImGui::TextWrapped("In the FM broadcast band, try the full station width.");
        if (ImGui::Button("Try wideband FM")) {
            defer([] {
                signal.decoder = "radio:WFM";
                applyMatch(true);
                status = "Wideband FM selected manually.";
            });
        }
    }
    if (!signal.decoderPanel.empty() && gui::menu.hasEntry(signal.decoderPanel)) {
        if (ImGui::Button(("Open " + signal.decoderPanel).c_str())) { gui::menu.focusPanel(signal.decoderPanel); }
    }
    else if (!querying && !signal.decoder.empty() && mode.empty() && (signal.confidence < 0.60f || !signal.unsure.empty())) {
        if (ImGui::Button("Use suggested settings")) { defer([] { applyMatch(true); }); }
    }
    if (!radio.empty() && ImGui::Button("Radio settings")) { gui::menu.focusPanel(radio); }
    if (!scan.active && !querying && ImGui::Button("Identify again")) { requestEmitter(signal.hz, signal.width, signal.level); }
    if (querying && ImGui::Button("Cancel identification")) {
        defer([] { finishQuery(); status = "Identification cancelled."; });
    }
}
}
