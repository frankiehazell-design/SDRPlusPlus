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
#include <chrono>
#include <cmath>
#include <filesystem>
#include "tetra/phy.h"
#include "tetra/receiver.h"
#include "tetra_decoder_interface.h"
#include <map>
#include <mutex>

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "tetra_decoder",
    /* Description:     */ "TETRA cell broadcast decoder (network and cell information only)",
    /* Author:          */ "frankiehazell-design",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ -1
};

ConfigManager config;

#define TETRA_BW      25000.0
#define TETRA_MIN_BW  20000.0
#define TETRA_MAX_BW  30000.0

class TETRADecoderModule : public ModuleManager::Instance {
public:
    TETRADecoderModule(std::string name) {
        this->name = name;

        config.acquire();
        if (!config.conf.contains(name)) { config.conf[name] = json({}); }
        if (config.conf[name].contains("showWindow")) { showWindow = config.conf[name]["showWindow"]; }
        config.release();

        fftRedrawHandler.ctx = this;
        fftRedrawHandler.handler = fftRedraw;
        gui::waterfall.onFFTRedraw.bindHandler(&fftRedrawHandler);

        gui::menu.registerEntry(name, menuHandler, this, this);
        core::modComManager.registerInterface("tetra_decoder", name, moduleInterfaceHandler, this);

        // SDR++ calls disable() afterwards if this instance is switched off in its config
        enable();
    }

    ~TETRADecoderModule() {
        core::modComManager.unregisterInterface(name);
        gui::menu.removeEntry(name);
        gui::waterfall.onFFTRedraw.unbindHandler(&fftRedrawHandler);
        if (enabled) { stopDSP(); }
    }

    void postInit() {}

    void enable() {
        if (enabled) { return; }
        double bw = gui::waterfall.getBandwidth();
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, std::clamp<double>(0, -bw / 2.0, bw / 2.0),
                                            TETRA_BW, tetra::SAMPLE_RATE, TETRA_MIN_BW, TETRA_MAX_BW, false);
        vfo->setSnapInterval(6250);
        resetRequested = true;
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
        sigpath::vfoManager.deleteVFO(vfo);
        vfo = NULL;
    }

    static void dataHandler(dsp::complex_t* data, int count, void* ctx) {
        TETRADecoderModule* _this = (TETRADecoderModule*)ctx;
        if (_this->resetRequested.exchange(false)) {
            _this->demod.reset();
            _this->receiver.reset();
        }
        _this->soft.clear();
        _this->demod.process((const std::complex<float>*)data, count, _this->soft);
        _this->receiver.push(_this->soft.data(), (int)_this->soft.size());
    }

    // Start afresh when the VFO moves to another channel
    void checkRetune() {
        if (!vfo) { return; }
        double f = gui::waterfall.getCenterFrequency() + vfo->getOffset();
        if (std::abs(f - lastFreq) > 3000.0) {
            lastFreq = f;
            resetRequested = true;
        }
    }

    static std::string ageText(std::chrono::system_clock::time_point t) {
        auto s = std::chrono::duration_cast<std::chrono::seconds>(std::chrono::system_clock::now() - t).count();
        if (s < 2) { return "now"; }
        if (s < 120) { return std::to_string(s) + " s ago"; }
        return std::to_string(s / 60) + " min ago";
    }

    static void menuHandler(void* ctx) {
        TETRADecoderModule* _this = (TETRADecoderModule*)ctx;
        float menuWidth = ImGui::GetContentRegionAvail().x;

        if (!_this->enabled) { style::beginDisabled(); }
        _this->checkRetune();

        bool locked = _this->receiver.locked;
        ImGui::TextUnformatted("Status:");
        ImGui::SameLine();
        if (locked) { ImGui::TextColored(ImVec4(0.2f, 1.0f, 0.2f, 1.0f), "Synchronised"); }
        else { ImGui::TextUnformatted("Searching for a TETRA downlink..."); }

        float pe = _this->demod.phaseErrorDeg;
        const char* q = pe < 12.0f ? "good" : pe < 18.0f ? "fair" : pe < 23.0f ? "weak" : "no signal";
        ImGui::Text("Signal: %s (%.0f deg phase error)", q, pe);
        ImGui::Text("Carrier offset: %+.0f Hz", (float)_this->demod.freqOffsetHz);

        tetra::CellInfo c = _this->receiver.snapshot();
        if (c.haveSync) {
            std::string country = tetra::countryForMcc(c.mcc);
            ImGui::Text("Network: MCC %d / MNC %d%s%s", c.mcc, c.mnc, country.empty() ? "" : " - ", country.c_str());
        }

        if (ImGui::Checkbox(CONCAT("Show cell details##tetra_show_", _this->name), &_this->showWindow)) {
            config.acquire();
            config.conf[_this->name]["showWindow"] = _this->showWindow;
            config.release(true);
        }
        if (ImGui::Button(CONCAT("Reset##tetra_reset_", _this->name), ImVec2(menuWidth, 0))) {
            _this->resetRequested = true;
        }
        ImGui::TextDisabled("Broadcast cell information only:");
        ImGui::TextDisabled("no identities, messages, voice or decryption.");

        if (!_this->enabled) { style::endDisabled(); }
    }

    static void fftRedraw(ImGui::WaterFall::FFTRedrawArgs args, void* ctx) {
        TETRADecoderModule* _this = (TETRADecoderModule*)ctx;
        if (_this->enabled) {
            _this->checkRetune();
            _this->recordCell();
        }
        if (_this->enabled && _this->showWindow) { _this->drawCellWindow(); }
    }

    // Remember every cell decoded this session, by frequency, for other modules (the signal identifier names the
    // cell of a TETRA uplink or downlink it spots). Broadcast information only.
    void recordCell() {
        if (!receiver.isLocked()) { return; }
        tetra::CellInfo c = receiver.snapshot();
        if (!c.haveSync) { return; }
        TetraCellSummary s;
        s.downlinkHz = c.haveSysinfo && c.downlinkHz > 0.0 ? c.downlinkHz : lastFreq;
        if (s.downlinkHz <= 0.0) { return; }
        s.uplinkHz = c.haveSysinfo ? c.uplinkHz : 0.0;
        s.mcc = c.mcc;
        s.mnc = c.mnc;
        s.colourCode = c.colourCode;
        s.locationArea = c.haveSysinfo ? c.locationArea : -1;
        s.country = tetra::countryForMcc(c.mcc);
        s.encryptedShare = c.resourcePdus ? (double)c.encryptedPdus / c.resourcePdus : -1.0;
        s.lastSeenUnix = (int64_t)std::chrono::duration_cast<std::chrono::seconds>(c.lastSync.time_since_epoch()).count();
        std::lock_guard<std::mutex> lck(cellsMtx);
        auto& old = cells[std::llround(s.downlinkHz / 1000.0)];
        // Keep what an earlier visit learnt if this one has not decoded SYSINFO yet
        if (s.locationArea < 0 && old.locationArea >= 0 && old.mcc == s.mcc && old.mnc == s.mnc) {
            s.locationArea = old.locationArea;
            s.uplinkHz = old.uplinkHz;
        }
        old = s;
    }

    static void moduleInterfaceHandler(int code, void* in, void* out, void* ctx) {
        TETRADecoderModule* _this = (TETRADecoderModule*)ctx;
        if (code == TETRA_DECODER_IFACE_CMD_GET_CELLS && out) {
            auto* v = (std::vector<TetraCellSummary>*)out;
            std::lock_guard<std::mutex> lck(_this->cellsMtx);
            for (auto& [k, c] : _this->cells) { v->push_back(c); }
        }
    }

    static void row(const char* label, const std::string& value) {
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        ImGui::TextDisabled("%s", label);
        ImGui::TableSetColumnIndex(1);
        ImGui::TextWrapped("%s", value.c_str());
    }

    static std::string mhz(double hz) {
        char b[32];
        snprintf(b, sizeof(b), "%.4f MHz", hz / 1e6);
        return b;
    }

    void drawCellWindow() {
        checkRetune();
        // First time: open at the right-hand side, clear of other decoder windows
        const ImGuiViewport* vp = ImGui::GetMainViewport();
        const float w = (std::min)(600.0f, vp->WorkSize.x - 24.0f);
        const float h = (std::min)(680.0f, vp->WorkSize.y - 160.0f);
        ImGui::SetNextWindowPos(ImVec2(vp->WorkPos.x + vp->WorkSize.x - w - 16, vp->WorkPos.y + vp->WorkSize.y - h - 72), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSize(ImVec2(w,h), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowBgAlpha(1.0f);
        bool open = true;
        if (!ImGui::Begin(CONCAT("TETRA Cell##", name), &open)) {
            ImGui::End();
            if (!open) { closeWindow(); }
            return;
        }

        tetra::CellInfo c = receiver.snapshot();
        if (!c.haveSync) {
            ImGui::TextUnformatted(receiver.locked ? "Synchronising..." : "No TETRA downlink decoded yet.");
            ImGui::TextWrapped("Tune the VFO onto a TETRA base station carrier (continuous signal, about 25 kHz wide).");
        }
        else if (ImGui::BeginTable(CONCAT("##tetra_cell_", name), 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV)) {
            ImGui::TableSetupColumn("Field", ImGuiTableColumnFlags_WidthFixed, ImGui::CalcTextSize("Air encryption (observed)").x + 8);
            ImGui::TableSetupColumn("Value", ImGuiTableColumnFlags_WidthStretch);
            char b[160];

            std::string country = tetra::countryForMcc(c.mcc);
            snprintf(b, sizeof(b), "MCC %d, MNC %d%s%s", c.mcc, c.mnc, country.empty() ? "" : " (", country.c_str());
            row("Network", std::string(b) + (country.empty() ? "" : ")"));
            row("Colour code", std::to_string(c.colourCode));
            snprintf(b, sizeof(b), "System %d, sharing %d, service level %d, neighbour broadcast %d",
                     c.systemCode, c.sharingMode, c.cellServiceLevel, c.neighbourBroadcast);
            row("SYNC codes", b);
            row("Late entry", c.lateEntry ? "Enabled" : "Disabled");
            if (c.haveSysinfo) {
                row("Location area", std::to_string(c.locationArea));
                row("Main carrier (downlink)", mhz(c.downlinkHz));
                row("Uplink", c.uplinkHz > 0 ? mhz(c.uplinkHz) : "not defined");
                snprintf(b, sizeof(b), "Band %d, carrier %d, offset code %d, duplex code %d (%s)",
                         c.freqBand, c.mainCarrier, c.freqOffset, c.duplexSpacing, c.reverseOperation ? "reverse" : "normal");
                row("Channel plan", b);
                row("Secondary controls", std::to_string(c.secondaryChannels));
                snprintf(b, sizeof(b), "Access %d, downlink timeout %d, subscriber mask 0x%04X",
                         c.accessParameter, c.downlinkTimeout, (unsigned)c.subscriberClass);
                row("SYSINFO codes", b);
                row(c.cckValid ? "CCK identifier" : "Hyperframe", std::to_string(c.cckOrHyperframe));
                row("Services", tetra::serviceDetailsText(c.serviceDetails));
                row("Air encryption (cell)", (c.serviceDetails & 2) ? "Supported" : "Not supported");
                snprintf(b, sizeof(b), "%d dBm", c.msTxPowerMaxDbm);
                row("Max radio power", c.msTxPowerMaxDbm ? b : "-");
                snprintf(b, sizeof(b), "%d dBm", c.rxLevAccessMinDbm);
                row("Min access level", b);
            }
            else {
                row("System info", "waiting for SYSINFO...");
            }

            if (c.resourcePdus) {
                snprintf(b, sizeof(b), "%.0f%% of %llu signalling headers marked encrypted",
                         100.0 * c.encryptedPdus / c.resourcePdus, (unsigned long long)c.resourcePdus);
                row("Air encryption (observed)", b);
            }

            for (int i = 0; i < 4; i++) {
                const auto n = c.usageSamples[i];
                std::string label = "Timeslot " + std::to_string(i+1);
                if (n) {
                    snprintf(b, sizeof(b), "%s | %.1f%% traffic in %llu valid markers, %llu missed",
                             tetra::slotUsageName(c.slotUsage[i]), 100.0*c.trafficSamples[i]/n,
                             (unsigned long long)n, (unsigned long long)c.missedUsage[i]);
                    row(label.c_str(), b);
                }
                else { row(label.c_str(), "Waiting for a valid usage marker"); }
            }

            snprintf(b, sizeof(b), "TN %d  FN %d  MN %d", c.tn, c.fn, c.mn);
            row("TDMA time", b);
            row("Last SYNC", ageText(c.lastSync));
            uint64_t total = c.blocksOk + c.blocksFailed;
            snprintf(b, sizeof(b), "SYNC %llu, SYSINFO %llu, signalling blocks %llu/%llu ok",
                     (unsigned long long)c.syncBlocks, (unsigned long long)c.sysinfoBlocks,
                     (unsigned long long)c.blocksOk, (unsigned long long)total);
            row("Decoded", b);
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
    tetra::Demodulator demod;
    tetra::Receiver receiver;
    std::vector<float> soft;
    std::atomic<bool> resetRequested { true };
    double lastFreq = 0.0;
    std::mutex cellsMtx;
    std::map<long long, TetraCellSummary> cells;   // by downlink frequency in kHz

    EventHandler<ImGui::WaterFall::FFTRedrawArgs> fftRedrawHandler;
    bool showWindow = true;
};

MOD_EXPORT void _INIT_() {
    std::string root = (std::string)core::args["root"];
    json def = json({});
    config.setPath(root + "/tetra_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new TETRADecoderModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (TETRADecoderModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
