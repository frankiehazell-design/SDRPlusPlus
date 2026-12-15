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
#include <ctime>
#include <filesystem>
#include <fstream>
#include <mutex>
#include "text/text.h"

// windows.h (pulled in by SDR++ headers) defines min/max macros that break std::min/std::max
#ifdef min
#undef min
#endif
#ifdef max
#undef max
#endif

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "text_decoder",
    /* Description:     */ "Morse (CW), RTTY and PSK31 text decoder",
    /* Author:          */ "frankiehazell-design",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ -1
};

ConfigManager config;

static const double RTTY_BAUDS[] = { 45.45, 50.0, 75.0, 100.0 };
static const char* RTTY_BAUD_TXT = "45.45\00050\00075\000100\0";
static const double RTTY_SHIFTS[] = { 170.0, 425.0, 450.0, 850.0 };
static const char* RTTY_SHIFT_TXT = "170 Hz\000425 Hz\000450 Hz\000850 Hz\0";

class TextDecoderModule : public ModuleManager::Instance {
public:
    TextDecoderModule(std::string name) {
        this->name = name;
        config.acquire();
        if (!config.conf.contains(name)) { config.conf[name] = json({}); }
        json& c = config.conf[name];
        if (c.contains("mode")) { mode = c["mode"]; }
        if (c.contains("baud")) { baudIdx = c["baud"]; }
        if (c.contains("shift")) { shiftIdx = c["shift"]; }
        if (c.contains("reverse")) { rx.rtty.reverse = c["reverse"]; }
        if (c.contains("afc")) { rx.afc = c["afc"]; }
        if (c.contains("showWindow")) { showWindow = c["showWindow"]; }
        config.release();
        mode = std::clamp(mode, 0, (int)text::MODE_COUNT - 1);
        baudIdx = std::clamp(baudIdx, 0, 3);
        shiftIdx = std::clamp(shiftIdx, 0, 3);
        applySettings();

        rx.onText = [this](const std::string& s) { addText(s); };
        fftRedrawHandler.ctx = this;
        fftRedrawHandler.handler = fftRedraw;
        gui::waterfall.onFFTRedraw.bindHandler(&fftRedrawHandler);
        gui::menu.registerEntry(name, menuHandler, this, this);
        enable();
    }

    ~TextDecoderModule() {
        gui::menu.removeEntry(name);
        gui::waterfall.onFFTRedraw.unbindHandler(&fftRedrawHandler);
        disable();
    }

    void postInit() {}

    void enable() {
        if (enabled) { return; }
        double bw = gui::waterfall.getBandwidth();
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, std::clamp<double>(0, -bw / 2.0, bw / 2.0),
                                            3000, text::FS, 500, 3000, false);
        vfo->setSnapInterval(10);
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
    static void dataHandler(dsp::complex_t* data, int count, void* ctx) {
        TextDecoderModule* _this = (TextDecoderModule*)ctx;
        std::lock_guard<std::mutex> lck(_this->rxMtx);
        _this->rx.process((const text::cf*)data, count);
    }

    void addText(const std::string& s) {
        std::lock_guard<std::mutex> lck(textMtx);
        out += s;
        if (out.size() > 200000) { out.erase(0, out.size() - 150000); }
        newText = true;
    }

    void applySettings() {
        std::lock_guard<std::mutex> lck(rxMtx);
        rx.rtty.baud = RTTY_BAUDS[baudIdx];
        rx.rtty.shiftHz = RTTY_SHIFTS[shiftIdx];
        rx.rtty.reset();
        rx.setMode(mode);
    }

    void save() {
        config.acquire();
        json& c = config.conf[name];
        c["mode"] = mode;
        c["baud"] = baudIdx;
        c["shift"] = shiftIdx;
        c["reverse"] = rx.rtty.reverse;
        c["afc"] = rx.afc;
        c["showWindow"] = showWindow;
        config.release(true);
    }

    void saveText() {
        std::string dir = (std::string)core::args["root"] + "/text";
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
        strftime(fn, sizeof(fn), "/text_%Y%m%d_%H%M%S.txt", &lt);
        std::lock_guard<std::mutex> lck(textMtx);
        std::ofstream f(dir + fn, std::ios::binary);
        if (f) {
            f << out;
            status = "Saved " + dir + fn;
        }
        else { status = "Could not write " + dir + fn; }
    }

    // Move the VFO onto the tone the decoder is tracking, so the waterfall marker sits on the signal
    void centreVfo() {
        double tone;
        {
            std::lock_guard<std::mutex> lck(rxMtx);
            if (!rx.locked) { return; }
            tone = rx.toneHz + (rx.mode() == text::MODE_PSK31 ? rx.psk.freqError() : 0.0);
        }
        double off = sigpath::vfoManager.getOffset(name);
        tuner::tune(tuner::TUNER_MODE_NORMAL, name, gui::waterfall.getCenterFrequency() + off + tone);
    }

    static void menuHandler(void* ctx) {
        TextDecoderModule* _this = (TextDecoderModule*)ctx;
        float w = ImGui::GetContentRegionAvail().x;
        if (!_this->enabled) { style::beginDisabled(); }

        ImGui::LeftLabel("Mode");
        ImGui::FillWidth();
        if (ImGui::Combo(CONCAT("##text_mode_", _this->name), &_this->mode, "CW (Morse)\0RTTY\0PSK31\0")) {
            _this->applySettings();
            _this->save();
        }
        if (_this->mode == text::MODE_RTTY) {
            ImGui::LeftLabel("Baud");
            ImGui::FillWidth();
            if (ImGui::Combo(CONCAT("##text_baud_", _this->name), &_this->baudIdx, RTTY_BAUD_TXT)) {
                _this->applySettings();
                _this->save();
            }
            ImGui::LeftLabel("Shift");
            ImGui::FillWidth();
            if (ImGui::Combo(CONCAT("##text_shift_", _this->name), &_this->shiftIdx, RTTY_SHIFT_TXT)) {
                _this->applySettings();
                _this->save();
            }
            bool rev = _this->rx.rtty.reverse;
            if (ImGui::Checkbox(CONCAT("Reverse (mark low)##text_rev_", _this->name), &rev)) {
                std::lock_guard<std::mutex> lck(_this->rxMtx);
                _this->rx.rtty.reverse = rev;
                _this->save();
            }
            ImGui::TextDisabled("Amateur: 45.45 Bd / 170 Hz. DWD weather:\n50 Bd / 450 Hz on 10.1, 11.0 and 14.5 MHz.");
        }
        bool afc = _this->rx.afc;
        if (ImGui::Checkbox(CONCAT("Follow the signal (AFC)##text_afc_", _this->name), &afc)) {
            std::lock_guard<std::mutex> lck(_this->rxMtx);
            _this->rx.afc = afc;
            _this->save();
        }

        {
            std::lock_guard<std::mutex> lck(_this->rxMtx);
            const auto& r = _this->rx;
            if (r.locked) {
                ImGui::TextColored(ImVec4(0.3f, 1.0f, 0.4f, 1.0f), "Locked");
                ImGui::SameLine();
                ImGui::Text("%+.0f Hz, %.0f dB", r.toneHz, r.snrDb);
                if (r.mode() == text::MODE_CW) { ImGui::Text("Speed %.0f WPM %s", r.cw.wpm(), r.cw.keyDown() ? "[key]" : ""); }
                if (r.mode() == text::MODE_PSK31) { ImGui::Text("Quality %.0f%%", r.psk.quality() * 100.0f); }
                if (r.mode() == text::MODE_RTTY) { ImGui::Text("Frames %d, framing errors %d", r.rtty.frames, r.rtty.framingErrors); }
            }
            else { ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "Searching (put the VFO on the signal)"); }
        }
        if (ImGui::Button(CONCAT("Centre VFO on signal##text_ctr_", _this->name), ImVec2(w, 0))) { _this->centreVfo(); }
        if (ImGui::Checkbox(CONCAT("Show text##text_show_", _this->name), &_this->showWindow)) { _this->save(); }
        if (ImGui::Button(CONCAT("Save text##text_save_", _this->name), ImVec2(w / 2 - 4, 0))) { _this->saveText(); }
        ImGui::SameLine();
        if (ImGui::Button(CONCAT("Clear##text_clear_", _this->name), ImVec2(w / 2 - 4, 0))) {
            std::lock_guard<std::mutex> lck(_this->textMtx);
            _this->out.clear();
        }
        if (!_this->status.empty()) { ImGui::TextWrapped("%s", _this->status.c_str()); }
        ImGui::TextDisabled("HF needs a receiver that covers it: HackRF,\nor RTL-SDR in direct sampling / upconverter.");
        if (!_this->enabled) { style::endDisabled(); }
    }

    static void fftRedraw(ImGui::WaterFall::FFTRedrawArgs args, void* ctx) {
        TextDecoderModule* _this = (TextDecoderModule*)ctx;
        if (!_this->enabled || !_this->showWindow) { return; }
        _this->drawWindow();
    }

    void drawWindow() {
        ImGui::SetNextWindowSize(ImVec2(700, 300), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowBgAlpha(1.0f);
        bool open = true;
        std::string title = std::string("Text: ") + text::modeName(mode) + "##" + name;
        if (ImGui::Begin(title.c_str(), &open)) {
            if (ImGui::BeginChild(CONCAT("##text_out_", name), ImVec2(0, 0), false)) {
                std::lock_guard<std::mutex> lck(textMtx);
                ImGui::PushTextWrapPos(0.0f);
                ImGui::TextUnformatted(out.c_str(), out.c_str() + out.size());
                ImGui::PopTextWrapPos();
                if (newText && ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 30) { ImGui::SetScrollHereY(1.0f); }
                newText = false;
            }
            ImGui::EndChild();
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
    text::Receiver rx;
    std::mutex textMtx;
    std::string out;
    bool newText = false;
    std::string status;

    int mode = text::MODE_CW;
    int baudIdx = 0, shiftIdx = 0;
    bool showWindow = true;
};

MOD_EXPORT void _INIT_() {
    json def = json({});
    config.setPath((std::string)core::args["root"] + "/text_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new TextDecoderModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (TextDecoderModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
