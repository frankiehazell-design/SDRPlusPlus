#include <imgui.h>
#include <config.h>
#include <core.h>
#include <gui/gui.h>
#include <gui/style.h>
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
#include "dmr/receiver.h"

// windows.h (pulled in by SDR++ headers) defines min/max macros that break std::min/std::max
#ifdef min
#undef min
#endif
#ifdef max
#undef max
#endif

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "dmr_decoder",
    /* Description:     */ "DMR / dPMR / NXDN metadata decoder (IDs and call activity, no voice)",
    /* Author:          */ "frankiehazell-design",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ 1
};

ConfigManager config;

class DmrDecoderModule : public ModuleManager::Instance {
public:
    DmrDecoderModule(std::string name) {
        this->name = name;
        config.acquire();
        if (!config.conf.contains(name)) { config.conf[name] = json({}); }
        json& c = config.conf[name];
        if (c.contains("showWindow")) { showWindow = c["showWindow"]; }
        if (c.contains("accepted")) { accepted = c["accepted"]; }
        config.release();

        rx.onEvent = [this](const dmr::Event& e) { handleEvent(e); };
        fftRedrawHandler.ctx = this;
        fftRedrawHandler.handler = fftRedraw;
        gui::waterfall.onFFTRedraw.bindHandler(&fftRedrawHandler);
        gui::menu.registerEntry(name, menuHandler, this, this);
        enable();
    }

    ~DmrDecoderModule() {
        gui::menu.removeEntry(name);
        gui::waterfall.onFFTRedraw.unbindHandler(&fftRedrawHandler);
        if (enabled) { stopDSP(); }
    }

    void postInit() {}

    void enable() {
        if (enabled) { return; }
        double bw = gui::waterfall.getBandwidth();
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, std::clamp<double>(0, -bw / 2.0, bw / 2.0),
                                            12500, dmr::SAMPLE_RATE, 12500, 12500, true);
        vfo->setSnapInterval(3125);
        rx.reset();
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
    struct LogEntry {
        std::string clock;
        dmr::Event e;
    };
    struct Heard {
        dmr::Proto proto;
        bool group;
        uint32_t id;
        std::string role;   // "talkgroup", "radio"
        int calls = 0;
        bool encrypted = false;
        double lastSeen = 0;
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
        DmrDecoderModule* _this = (DmrDecoderModule*)ctx;
        if (!_this->accepted) { return; }   // nothing is decoded until the notice has been accepted
        std::lock_guard<std::mutex> lck(_this->rxMtx);
        _this->rx.process((const std::complex<float>*)data, count);
    }

    static std::string idText(const dmr::Event& e, uint32_t id, bool isDst) {
        if (e.proto == dmr::Proto::DPMR) { return dmr::dpmrIdString(id); }
        if (isDst && e.group) { return "TG " + std::to_string(id); }
        return std::to_string(id);
    }

    void note(const dmr::Event& e, uint32_t id, bool group, const char* role, bool newCall) {
        uint64_t key = ((uint64_t)e.proto << 40) | ((uint64_t)group << 32) | id;
        Heard& h = heard[key];
        h.proto = e.proto;
        h.group = group;
        h.id = id;
        h.role = role;
        if (newCall) { h.calls++; }
        h.encrypted |= e.encrypted;
        h.lastSeen = nowSec();
    }

    void handleEvent(const dmr::Event& e) {
        std::lock_guard<std::mutex> lck(mtx);
        log.push_front({ clockNow(), e });
        if (log.size() > 1000) { log.pop_back(); }
        if (e.hasIds) {
            bool newCall = e.kind == "Call start" || e.kind == "Call (late entry)";
            if (e.src) { note(e, e.src, false, "radio", newCall); }
            if (e.dst) { note(e, e.dst, e.group, e.group ? "talkgroup" : "radio", newCall); }
        }
    }

    void save() {
        config.acquire();
        json& c = config.conf[name];
        c["showWindow"] = showWindow;
        c["accepted"] = accepted;
        config.release(true);
    }

    static void notice() {
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.82f, 0.35f, 1.0f));
        ImGui::TextWrapped("Your responsibility: receiving and decoding these transmissions may be restricted where you live "
                           "(in the UK, the Wireless Telegraphy Act 2006 makes it an offence to use or pass on the content of "
                           "messages you are not authorised to receive). You are responsible for how you use this decoder.");
        ImGui::PopStyleColor();
        ImGui::TextWrapped("This decoder shows call activity and radio/talkgroup IDs only. It never decodes voice and "
                           "never decrypts: encrypted calls are only marked as encrypted.");
    }

    static void menuHandler(void* ctx) {
        DmrDecoderModule* _this = (DmrDecoderModule*)ctx;
        float w = ImGui::GetContentRegionAvail().x;
        if (!_this->enabled) { style::beginDisabled(); }
        notice();
        if (ImGui::Checkbox(CONCAT("I understand and accept##dmr_accept_", _this->name), &_this->accepted)) {
            if (!_this->accepted) {
                std::lock_guard<std::mutex> lck(_this->rxMtx);
                _this->rx.reset();
            }
            _this->save();
        }
        if (!_this->accepted) {
            ImGui::TextDisabled("Decoding is off until you accept.");
            if (!_this->enabled) { style::endDisabled(); }
            return;
        }
        ImGui::Separator();
        int p = _this->rx.lastProto;
        ImGui::Text("Last protocol: %s", p < 0 ? "none yet" : dmr::protoName((dmr::Proto)p));
        int cc = _this->rx.lastColourCode;
        if (cc >= 0) { ImGui::Text("DMR colour code: %d", cc); }
        ImGui::Text("DMR bursts: %llu", (unsigned long long)_this->rx.dmrBursts);
        ImGui::Text("NXDN frames: %llu", (unsigned long long)_this->rx.nxdnFrames);
        ImGui::Text("YSF frames: %llu", (unsigned long long)_this->rx.ysfFrames);
        ImGui::Text("dPMR frames: %llu", (unsigned long long)_this->rx.dpmrFrames);
        if (ImGui::Checkbox(CONCAT("Show activity window##dmr_show_", _this->name), &_this->showWindow)) { _this->save(); }
        if (ImGui::Button(CONCAT("Clear##dmr_clear_", _this->name), ImVec2(w, 0))) {
            std::lock_guard<std::mutex> lck(_this->mtx);
            _this->log.clear();
            _this->heard.clear();
        }
        ImGui::TextDisabled("Place the VFO on the channel centre.");
        if (!_this->enabled) { style::endDisabled(); }
    }

    static void fftRedraw(ImGui::WaterFall::FFTRedrawArgs args, void* ctx) {
        DmrDecoderModule* _this = (DmrDecoderModule*)ctx;
        if (!_this->enabled || !_this->showWindow || !_this->accepted) { return; }
        {
            // Copy the call state first (the DSP thread holds rxMtx, then mtx; never the other way round)
            std::lock_guard<std::mutex> lck(_this->rxMtx);
            for (int s = 0; s < 3; s++) { _this->slotView[s] = _this->rx.slots[s]; }
        }
        std::lock_guard<std::mutex> lck(_this->mtx);
        _this->drawWindow();
    }

    void drawWindow() {
        const ImGuiViewport* vp = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(ImVec2(vp->WorkPos.x + vp->WorkSize.x - 980, vp->WorkPos.y + 90), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSize(ImVec2(940, 640), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowBgAlpha(1.0f);
        bool open = true;
        if (ImGui::Begin(CONCAT("DMR / dPMR / NXDN##", name), &open)) {
            ImGui::TextDisabled("Metadata only: no voice, no decryption. Use is your responsibility.");
            drawActive();
            drawHeard();
            drawLog();
        }
        ImGui::End();
        if (!open) {
            showWindow = false;
            save();
        }
    }

    void drawActive() {
        heading("On air now");
        bool any = false;
        double t = nowSec();
        const char* names[3] = { "Channel", "TS1", "TS2" };
        ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit;
        if (ImGui::BeginTable(CONCAT("##dmr_active_", name), 5, flags)) {
            ImGui::TableSetupColumn("Slot", ImGuiTableColumnFlags_WidthFixed, 70);
            ImGui::TableSetupColumn("From", ImGuiTableColumnFlags_WidthFixed, 110);
            ImGui::TableSetupColumn("To", ImGuiTableColumnFlags_WidthFixed, 120);
            ImGui::TableSetupColumn("Flags", ImGuiTableColumnFlags_WidthFixed, 170);
            ImGui::TableSetupColumn("Since", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableHeadersRow();
            for (int s = 0; s < 3; s++) {
                const auto& st = slotView[s];
                if (!st.active) { continue; }
                any = true;
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::TextUnformatted(names[s]);
                ImGui::TableSetColumnIndex(1);
                ImGui::TextUnformatted(st.idsKnown ? std::to_string(st.src).c_str() : "?");
                ImGui::TableSetColumnIndex(2);
                ImGui::TextUnformatted(st.idsKnown ? ((st.group ? "TG " : "") + std::to_string(st.dst)).c_str() : "?");
                ImGui::TableSetColumnIndex(3);
                flagText(st.encrypted, st.emergency);
                ImGui::TableSetColumnIndex(4);
                ImGui::Text("voice %.0f s", std::max(0.0, st.lastVoice - st.start));
            }
            ImGui::EndTable();
        }
        if (!any) { ImGui::TextDisabled("No call in progress."); }
        (void)t;
    }

    static void heading(const char* t) {
        ImGui::Spacing();
        ImGui::TextUnformatted(t);
        ImGui::Separator();
    }

    static void flagText(bool encrypted, bool emergency) {
        if (emergency) {
            ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.35f, 1.0f), "EMERGENCY");
            if (encrypted) { ImGui::SameLine(); }
        }
        if (encrypted) { ImGui::TextColored(ImVec4(1.0f, 0.75f, 0.3f, 1.0f), "encrypted"); }
    }

    void drawHeard() {
        heading("Heard");
        if (heard.empty()) {
            ImGui::TextDisabled("Nothing heard yet.");
            return;
        }
        std::vector<const Heard*> list;
        for (const auto& [k, h] : heard) { list.push_back(&h); }
        std::sort(list.begin(), list.end(), [](const Heard* a, const Heard* b) { return a->lastSeen > b->lastSeen; });
        double now = nowSec();
        ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_ScrollY;
        float h = std::min(30.0f + 24.0f * list.size(), 170.0f);
        if (ImGui::BeginTable(CONCAT("##dmr_heard_", name), 6, flags, ImVec2(0, h))) {
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableSetupColumn("Protocol", ImGuiTableColumnFlags_WidthFixed, 70);
            ImGui::TableSetupColumn("ID", ImGuiTableColumnFlags_WidthFixed, 110);
            ImGui::TableSetupColumn("Kind", ImGuiTableColumnFlags_WidthFixed, 90);
            ImGui::TableSetupColumn("Calls", ImGuiTableColumnFlags_WidthFixed, 50);
            ImGui::TableSetupColumn("Flags", ImGuiTableColumnFlags_WidthFixed, 90);
            ImGui::TableSetupColumn("Last heard", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableHeadersRow();
            for (const Heard* x : list) {
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::TextUnformatted(dmr::protoName(x->proto));
                ImGui::TableSetColumnIndex(1);
                std::string id = x->proto == dmr::Proto::DPMR ? dmr::dpmrIdString(x->id) : std::to_string(x->id);
                ImGui::TextUnformatted(id.c_str());
                ImGui::TableSetColumnIndex(2);
                ImGui::TextUnformatted(x->role.c_str());
                ImGui::TableSetColumnIndex(3);
                ImGui::Text("%d", x->calls);
                ImGui::TableSetColumnIndex(4);
                flagText(x->encrypted, false);
                ImGui::TableSetColumnIndex(5);
                ImGui::Text("%.0f s ago", now - x->lastSeen);
            }
            ImGui::EndTable();
        }
    }

    void drawLog() {
        heading("Event log");
        ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_ScrollY;
        if (ImGui::BeginTable(CONCAT("##dmr_log_", name), 8, flags, ImVec2(0, std::max(120.0f, ImGui::GetContentRegionAvail().y)))) {
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableSetupColumn("Time", ImGuiTableColumnFlags_WidthFixed, 64);
            ImGui::TableSetupColumn("Protocol", ImGuiTableColumnFlags_WidthFixed, 62);
            ImGui::TableSetupColumn("Slot", ImGuiTableColumnFlags_WidthFixed, 40);
            ImGui::TableSetupColumn("CC", ImGuiTableColumnFlags_WidthFixed, 26);
            ImGui::TableSetupColumn("Event", ImGuiTableColumnFlags_WidthFixed, 170);
            ImGui::TableSetupColumn("From", ImGuiTableColumnFlags_WidthFixed, 80);
            ImGui::TableSetupColumn("To", ImGuiTableColumnFlags_WidthFixed, 90);
            ImGui::TableSetupColumn("Details", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableHeadersRow();
            for (const auto& l : log) {
                const auto& e = l.e;
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::TextUnformatted(l.clock.c_str());
                ImGui::TableSetColumnIndex(1);
                ImGui::TextUnformatted(dmr::protoName(e.proto));
                ImGui::TableSetColumnIndex(2);
                if (e.slot) { ImGui::Text("TS%d", e.slot); }
                ImGui::TableSetColumnIndex(3);
                if (e.colourCode >= 0 && e.proto == dmr::Proto::DMR) { ImGui::Text("%d", e.colourCode); }
                ImGui::TableSetColumnIndex(4);
                ImGui::TextUnformatted(e.kind.c_str());
                ImGui::TableSetColumnIndex(5);
                if (e.hasIds) { ImGui::TextUnformatted(idText(e, e.src, false).c_str()); }
                ImGui::TableSetColumnIndex(6);
                if (e.hasIds) { ImGui::TextUnformatted(idText(e, e.dst, true).c_str()); }
                ImGui::TableSetColumnIndex(7);
                flagText(e.encrypted, e.emergency);
                if (e.encrypted || e.emergency) { ImGui::SameLine(); }
                ImGui::TextUnformatted(e.detail.c_str());
            }
            ImGui::EndTable();
        }
    }

    std::string name;
    bool enabled = false;
    VFOManager::VFO* vfo = NULL;
    dsp::sink::Handler<dsp::complex_t> sink;
    dmr::Receiver rx;
    EventHandler<ImGui::WaterFall::FFTRedrawArgs> fftRedrawHandler;

    std::mutex mtx, rxMtx;
    dmr::Receiver::SlotState slotView[3];
    std::deque<LogEntry> log;
    std::map<uint64_t, Heard> heard;

    bool showWindow = true;
    bool accepted = false;
};

MOD_EXPORT void _INIT_() {
    std::string root = (std::string)core::args["root"];
    json def = json({});
    config.setPath(root + "/dmr_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new DmrDecoderModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (DmrDecoderModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
