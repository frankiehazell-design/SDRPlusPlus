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
#include <utils/opengl_include_code.h>
#include <algorithm>
#include <ctime>
#include <filesystem>
#include <mutex>
#include "img/img.h"

// windows.h (pulled in by SDR++ headers) defines min/max macros that break std::min/std::max
#ifdef min
#undef min
#endif
#ifdef max
#undef max
#endif

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "image_decoder",
    /* Description:     */ "SSTV and HF weather fax picture decoder",
    /* Author:          */ "frankiehazell-design",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ -1
};

ConfigManager config;

enum { KIND_SSTV, KIND_WEFAX };
static const double LPMS[] = { 60.0, 90.0, 120.0, 240.0 };

class ImageDecoderModule : public ModuleManager::Instance {
public:
    ImageDecoderModule(std::string name) {
        this->name = name;
        config.acquire();
        if (!config.conf.contains(name)) { config.conf[name] = json({}); }
        json& c = config.conf[name];
        if (c.contains("kind")) { kind = c["kind"]; }
        if (c.contains("fm")) { fm = c["fm"]; }
        if (c.contains("lpm")) { lpmIdx = c["lpm"]; }
        if (c.contains("ppm")) { ppm = c["ppm"]; }
        if (c.contains("autoSave")) { autoSave = c["autoSave"]; }
        if (c.contains("showWindow")) { showWindow = c["showWindow"]; }
        config.release();
        kind = std::clamp(kind, 0, 1);
        lpmIdx = std::clamp(lpmIdx, 0, 3);

        sstv.reset();
        wefax.reset();
        sstv.onStart = [this](const img::SstvMode& m) {
            status = std::string("Receiving ") + m.name;
            dirty = true;
        };
        sstv.onLine = [this]() { dirty = true; };
        sstv.onEnd = [this](bool complete) {
            status = complete ? "Picture complete" : "Signal lost: picture incomplete";
            if (autoSave && sstv.linesDone() > 8) { saveWanted = true; }   // written by the GUI thread
        };
        wefax.onStart = [this]() { status = "Fax started"; dirty = true; };
        wefax.onLine = [this]() { dirty = true; };
        wefax.onEnd = [this](bool) {
            status = "Fax ended";
            if (autoSave && wefax.lines() > 8) { saveWanted = true; }
        };
        applyWefax();

        fftRedrawHandler.ctx = this;
        fftRedrawHandler.handler = fftRedraw;
        gui::waterfall.onFFTRedraw.bindHandler(&fftRedrawHandler);
        gui::menu.registerEntry(name, menuHandler, this, this);
        enable();
    }

    ~ImageDecoderModule() {
        gui::menu.removeEntry(name);
        gui::waterfall.onFFTRedraw.unbindHandler(&fftRedrawHandler);
        disable();
    }

    void postInit() {}

    void enable() {
        if (enabled) { return; }
        double bw = gui::waterfall.getBandwidth();
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, std::clamp<double>(0, -bw / 2.0, bw / 2.0),
                                            vfoBandwidth(), img::IQ_RATE, 2500, 20000, false);
        vfo->setSnapInterval(100);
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
    double vfoBandwidth() const { return fm ? 15000.0 : 3000.0; }

    static void dataHandler(dsp::complex_t* data, int count, void* ctx) {
        ImageDecoderModule* _this = (ImageDecoderModule*)ctx;
        std::lock_guard<std::mutex> lck(_this->mtx);
        _this->bb.clear();
        _this->fq.clear();
        _this->fe.process((const img::cf*)data, count, _this->fm, _this->bb);
        _this->tracker.process(_this->bb.data(), (int)_this->bb.size(), _this->fq);
        if (_this->kind == KIND_SSTV) { _this->sstv.process(_this->fq.data(), (int)_this->fq.size()); }
        else { _this->wefax.process(_this->fq.data(), (int)_this->fq.size()); }
    }

    void save() {
        config.acquire();
        json& c = config.conf[name];
        c["kind"] = kind;
        c["fm"] = fm;
        c["lpm"] = lpmIdx;
        c["ppm"] = ppm;
        c["autoSave"] = autoSave;
        c["showWindow"] = showWindow;
        config.release(true);
    }

    void applyWefax() {
        wefax.lpm = LPMS[lpmIdx];
        wefax.ppm = ppm;
    }

    // Caller holds mtx
    void saveLocked() {
        std::string dir = (std::string)core::args["root"] + (kind == KIND_SSTV ? "/sstv" : "/wefax");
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
        strftime(fn, sizeof(fn), kind == KIND_SSTV ? "/sstv_%Y%m%d_%H%M%S.png" : "/wefax_%Y%m%d_%H%M%S.png", &lt);
        bool ok;
        if (kind == KIND_SSTV) {
            int rows = std::min(sstv.height, sstv.mode() && sstv.mode()->family == img::FAM_PD ? sstv.linesDone() * 2 : sstv.linesDone());
            ok = rows > 0 && img::writePng(dir + fn, sstv.image, sstv.width, rows, 3);
        }
        else { ok = wefax.lines() > 0 && img::writePng(dir + fn, wefax.image, img::Wefax::WIDTH, wefax.lines(), 1); }
        saved = ok ? "Saved " + dir + fn : "Nothing saved";
        flog::info("Image decoder: {}", saved);
    }

    void setKind(int k) {
        std::lock_guard<std::mutex> lck(mtx);
        kind = k;
        sstv.reset();
        wefax.reset();
        status.clear();
        dirty = true;
    }

    void setFm(bool v) {
        {
            std::lock_guard<std::mutex> lck(mtx);
            if (fm == v) { return; }
            fm = v;
            // The front end and tracker hold filter and phase state from the old demodulation: start them fresh
            fe = img::Frontend();
            tracker = img::FreqTracker();
        }
        if (vfo) { vfo->setBandwidth(vfoBandwidth()); }
    }

    static void menuHandler(void* ctx) {
        ImageDecoderModule* _this = (ImageDecoderModule*)ctx;
        float w = ImGui::GetContentRegionAvail().x;
        if (!_this->enabled) { style::beginDisabled(); }

        int k = _this->kind;
        ImGui::LeftLabel("Picture");
        ImGui::FillWidth();
        if (ImGui::Combo(CONCAT("##img_kind_", _this->name), &k, "SSTV\0Weather fax\0")) {
            _this->setKind(k);
            if (k == KIND_WEFAX) { _this->setFm(false); }
            _this->save();
        }
        int in = _this->fm ? 1 : 0;
        ImGui::LeftLabel("Carried as");
        ImGui::FillWidth();
        if (ImGui::Combo(CONCAT("##img_fm_", _this->name), &in, "USB (HF)\0FM (VHF, ISS)\0")) {
            _this->setFm(in == 1);
            _this->save();
        }
        ImGui::TextDisabled(_this->fm ? "Put the VFO on the FM carrier." : "Put the VFO on the middle of the signal\n(1900 Hz above the USB dial frequency).");

        // Well-known frequencies (check current schedules)
        if (_this->kind == KIND_SSTV) {
            if (ImGui::Button(CONCAT("ISS 145.800 FM##img_iss_", _this->name), ImVec2(w / 2 - 4, 0))) {
                _this->setFm(true);
                tuner::tune(tuner::TUNER_MODE_NORMAL, _this->name, 145.800e6);
                _this->save();
            }
            ImGui::SameLine();
            if (ImGui::Button(CONCAT("20 m 14.230 USB##img_20m_", _this->name), ImVec2(w / 2 - 4, 0))) {
                _this->setFm(false);
                tuner::tune(tuner::TUNER_MODE_NORMAL, _this->name, 14.230e6 + 1900);
                _this->save();
            }
        }

        {
            std::lock_guard<std::mutex> lck(_this->mtx);
            if (_this->kind == KIND_SSTV) {
                if (_this->sstv.receiving()) {
                    const auto* m = _this->sstv.mode();
                    int total = m->family == img::FAM_PD ? m->height / 2 : m->height;
                    ImGui::TextColored(ImVec4(0.3f, 1.0f, 0.4f, 1.0f), "%s", m->name);
                    ImGui::ProgressBar((float)_this->sstv.linesDone() / total, ImVec2(w, 0));
                    ImGui::Text("Slant %+.0f ppm", _this->sstv.slantPpm());
                }
                else { ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "Waiting for a VIS header"); }
            }
            else {
                static const char* states[] = { "Waiting for the start tone", "Start tone", "Phasing", "Receiving" };
                ImGui::Text("%s", states[_this->wefax.state()]);
                ImGui::Text("%d lines", _this->wefax.lines());
            }
            if (!_this->status.empty()) { ImGui::TextWrapped("%s", _this->status.c_str()); }
        }

        if (_this->kind == KIND_SSTV) {
            const auto& modes = img::sstvModes();
            ImGui::LeftLabel("Mode");
            ImGui::FillWidth();
            if (ImGui::BeginCombo(CONCAT("##img_mode_", _this->name), modes[_this->forceMode].name)) {
                for (int i = 0; i < (int)modes.size(); i++) {
                    if (ImGui::Selectable(modes[i].name, i == _this->forceMode)) { _this->forceMode = i; }
                }
                ImGui::EndCombo();
            }
            if (ImGui::Button(CONCAT("Start now (no VIS)##img_force_", _this->name), ImVec2(w / 2 - 4, 0))) {
                std::lock_guard<std::mutex> lck(_this->mtx);
                _this->sstv.forceStart(_this->forceMode);
            }
            ImGui::SameLine();
            if (ImGui::Button(CONCAT("Stop##img_stop_", _this->name), ImVec2(w / 2 - 4, 0))) {
                std::lock_guard<std::mutex> lck(_this->mtx);
                _this->sstv.reset();
                _this->status = "Stopped";
            }
        }
        else {
            ImGui::LeftLabel("Lines/min");
            ImGui::FillWidth();
            if (ImGui::Combo(CONCAT("##img_lpm_", _this->name), &_this->lpmIdx, "60\00090\000120\000240\0")) {
                std::lock_guard<std::mutex> lck(_this->mtx);
                _this->applyWefax();
                _this->save();
            }
            ImGui::LeftLabel("Slant (ppm)");
            ImGui::FillWidth();
            if (ImGui::InputDouble(CONCAT("##img_ppm_", _this->name), &_this->ppm, 10.0, 100.0, "%.0f")) {
                _this->ppm = std::clamp(_this->ppm, -2000.0, 2000.0);
                std::lock_guard<std::mutex> lck(_this->mtx);
                _this->applyWefax();
                _this->save();
            }
            if (ImGui::Button(CONCAT("Start now##img_wfstart_", _this->name), ImVec2(w / 2 - 4, 0))) {
                std::lock_guard<std::mutex> lck(_this->mtx);
                _this->wefax.forceStart();
            }
            ImGui::SameLine();
            if (ImGui::Button(CONCAT("Stop##img_wfstop_", _this->name), ImVec2(w / 2 - 4, 0))) {
                std::lock_guard<std::mutex> lck(_this->mtx);
                _this->wefax.stop();
            }
            ImGui::TextDisabled("UK/DE fax: Northwood 4610 / 8040 kHz,\nDWD 3855 / 7880 kHz (carrier).");
        }

        if (ImGui::Checkbox(CONCAT("Save pictures automatically##img_auto_", _this->name), &_this->autoSave)) { _this->save(); }
        if (ImGui::Checkbox(CONCAT("Show picture##img_show_", _this->name), &_this->showWindow)) { _this->save(); }
        {
            std::lock_guard<std::mutex> lck(_this->mtx);
            if (ImGui::Button(CONCAT("Save PNG##img_save_", _this->name), ImVec2(w, 0))) { _this->saveLocked(); }
            if (!_this->saved.empty()) { ImGui::TextWrapped("%s", _this->saved.c_str()); }
        }
        if (!_this->enabled) { style::endDisabled(); }
    }

    static void fftRedraw(ImGui::WaterFall::FFTRedrawArgs args, void* ctx) {
        ImageDecoderModule* _this = (ImageDecoderModule*)ctx;
        if (!_this->enabled) { return; }
        {
            // Pictures finished on the DSP thread are saved here, off the radio thread
            std::lock_guard<std::mutex> lck(_this->mtx);
            if (_this->saveWanted) {
                _this->saveWanted = false;
                _this->saveLocked();
            }
        }
        if (_this->showWindow) { _this->drawWindow(); }
    }

    void updateTexture() {
        int w, h;
        if (kind == KIND_SSTV) {
            w = sstv.width;
            h = sstv.height;
            if (w <= 0 || h <= 0 || sstv.image.size() < (size_t)w * h * 3) { return; }
            rgba.resize((size_t)w * h * 4);
            for (size_t i = 0; i < (size_t)w * h; i++) {
                rgba[i * 4] = sstv.image[i * 3];
                rgba[i * 4 + 1] = sstv.image[i * 3 + 1];
                rgba[i * 4 + 2] = sstv.image[i * 3 + 2];
                rgba[i * 4 + 3] = 255;
            }
        }
        else {
            w = img::Wefax::WIDTH;
            h = std::min(wefax.lines(), 4096);
            if (h <= 0) { return; }
            rgba.resize((size_t)w * h * 4);
            for (size_t i = 0; i < (size_t)w * h; i++) {
                uint8_t v = wefax.image[i];
                rgba[i * 4] = rgba[i * 4 + 1] = rgba[i * 4 + 2] = v;
                rgba[i * 4 + 3] = 255;
            }
        }
        if (!texture) { glGenTextures(1, &texture); }
        glBindTexture(GL_TEXTURE_2D, texture);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());
        texW = w;
        texH = h;
    }

    void drawWindow() {
        ImGui::SetNextWindowSize(ImVec2(680, 560), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowBgAlpha(1.0f);
        bool open = true;
        if (ImGui::Begin(CONCAT(kind == KIND_SSTV ? "SSTV##" : "Weather Fax##", name), &open)) {
            std::lock_guard<std::mutex> lck(mtx);
            bool have = kind == KIND_SSTV ? sstv.width > 0 : wefax.lines() > 0;
            if (!have) { ImGui::TextUnformatted(kind == KIND_SSTV ? "No picture yet: waiting for an SSTV transmission." : "No fax yet: waiting for the start tone (or press Start now)."); }
            else {
                if (dirty) {
                    dirty = false;
                    updateTexture();
                }
                if (ImGui::BeginChild(CONCAT("##img_pic_", name), ImVec2(0, 0), false, ImGuiWindowFlags_HorizontalScrollbar)) {
                    float dw = ImGui::GetContentRegionAvail().x;
                    float dh = dw * texH / (float)std::max(texW, 1);
                    if (kind == KIND_SSTV) {
                        // Whole picture in view, keeping its shape
                        float avH = ImGui::GetContentRegionAvail().y;
                        if (dh > avH && avH > 50) {
                            dh = avH;
                            dw = dh * texW / (float)texH;
                        }
                    }
                    ImGui::Image((void*)(intptr_t)texture, ImVec2(dw, dh));
                    if (kind == KIND_WEFAX && ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 40) { ImGui::SetScrollHereY(1.0f); }
                }
                ImGui::EndChild();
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

    std::mutex mtx;
    img::Frontend fe;
    img::FreqTracker tracker;
    std::vector<img::cf> bb;
    std::vector<float> fq;
    img::Sstv sstv;
    img::Wefax wefax;
    std::string status, saved;
    bool dirty = false;
    bool saveWanted = false;   // guarded by mtx

    GLuint texture = 0;
    int texW = 1, texH = 1;
    std::vector<uint8_t> rgba;

    int kind = KIND_SSTV;
    bool fm = true;
    int lpmIdx = 2;
    double ppm = 0;
    int forceMode = 0;
    bool autoSave = true;
    bool showWindow = true;
};

MOD_EXPORT void _INIT_() {
    json def = json({});
    config.setPath((std::string)core::args["root"] + "/image_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new ImageDecoderModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (ImageDecoderModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
