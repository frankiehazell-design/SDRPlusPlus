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
#include <atomic>
#include <ctime>
#include <filesystem>
#include <mutex>
#include <thread>
#include "apt/apt.h"

// windows.h (pulled in by SDR++ headers) defines min/max macros that break std::min/std::max
#ifdef min
#undef min
#endif
#ifdef max
#undef max
#endif

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "apt_decoder",
    /* Description:     */ "NOAA APT weather image decoder (live FM or recorded audio WAV)",
    /* Author:          */ "frankiehazell-design",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ 1
};

ConfigManager config;

class AptDecoderModule : public ModuleManager::Instance {
public:
    AptDecoderModule(std::string name) {
        this->name = name;
        config.acquire();
        if (!config.conf.contains(name)) { config.conf[name] = json({}); }
        json& c = config.conf[name];
        if (c.contains("showWindow")) { showWindow = c["showWindow"]; }
        if (c.contains("view")) { view = c["view"]; }
        if (c.contains("rotate")) { rotate = c["rotate"]; }
        if (c.contains("calibrate")) { calibrate = c["calibrate"]; }
        if (c.contains("wavPath")) {
            std::string p = c["wavPath"];
            snprintf(wavPath, sizeof(wavPath), "%s", p.c_str());
        }
        config.release();

        rx.sync.onLine = [this](const std::vector<float>& l, float q) { addLine(l, q); };
        fftRedrawHandler.ctx = this;
        fftRedrawHandler.handler = fftRedraw;
        gui::waterfall.onFFTRedraw.bindHandler(&fftRedrawHandler);
        gui::menu.registerEntry(name, menuHandler, this, this);
        enable();
    }

    ~AptDecoderModule() {
        gui::menu.removeEntry(name);
        gui::waterfall.onFFTRedraw.unbindHandler(&fftRedrawHandler);
        if (enabled) { stopDSP(); }
        if (fileThread.joinable()) { fileThread.join(); }
    }

    void postInit() {}

    void enable() {
        if (enabled) { return; }
        double bw = gui::waterfall.getBandwidth();
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, std::clamp<double>(0, -bw / 2.0, bw / 2.0),
                                            40000, apt::IQ_RATE, 40000, 40000, true);
        vfo->setSnapInterval(2500);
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
    void stopDSP() {
        sink.stop();
        sigpath::vfoManager.deleteVFO(vfo);
        vfo = NULL;
    }

    static void dataHandler(dsp::complex_t* data, int count, void* ctx) {
        AptDecoderModule* _this = (AptDecoderModule*)ctx;
        if (_this->fileBusy) { return; }   // a WAV file is being decoded into the image
        _this->rx.process((const std::complex<float>*)data, count);
    }

    void addLine(const std::vector<float>& l, float q) {
        std::lock_guard<std::mutex> lck(mtx);
        if (lines.size() >= 4000) { return; }   // about 33 minutes: more than any pass
        lines.push_back(l);
        lastQuality = q;
        dirty = true;
    }

    void save() {
        config.acquire();
        json& c = config.conf[name];
        c["showWindow"] = showWindow;
        c["view"] = view;
        c["rotate"] = rotate;
        c["calibrate"] = calibrate;
        c["wavPath"] = std::string(wavPath);
        config.release(true);
    }

    // Telemetry wedges: recomputed as lines arrive (caller holds mtx)
    void refreshTelemetry() {
        if (lines.size() == telemLines) { return; }
        if (lines.size() < telemLines || lines.size() - telemLines >= 32 || !telem.valid) {
            telem = apt::analyseTelemetry(lines);
            telemLines = lines.size();
        }
    }

    bool useCal() const { return calibrate && telem.valid; }

    float value(const std::vector<float>& l, int x) const {
        if (!useCal()) { return l[x]; }
        int ch = x >= apt::LINE_PX / 2 ? 1 : 0;
        return apt::calibrated(telem, ch, l[x]);
    }

    // Black and white points from the picture areas (0.5% and 99.5% of pixel values); 0..1 when calibrated
    void levels(float& lo, float& hi) {
        if (useCal()) {
            lo = 0;
            hi = 1;
            return;
        }
        std::vector<float> v;
        size_t step = std::max<size_t>(1, lines.size() / 200);
        for (size_t y = 0; y < lines.size(); y += step) {
            for (int x = 0; x < apt::CH_WIDTH; x += 5) {
                v.push_back(lines[y][apt::CH_A_START + x]);
                v.push_back(lines[y][apt::CH_B_START + x]);
            }
        }
        if (v.size() < 10) {
            lo = 0;
            hi = 1;
            return;
        }
        std::sort(v.begin(), v.end());
        lo = v[v.size() / 200];
        hi = v[v.size() - 1 - v.size() / 200];
        if (hi <= lo) { hi = lo + 1e-6f; }
    }

    void viewRange(int& x0, int& w) {
        if (view == 1) { x0 = apt::CH_A_START; w = apt::CH_WIDTH; }
        else if (view == 2 || view == 3) { x0 = view == 2 ? apt::CH_B_START : apt::CH_A_START; w = apt::CH_WIDTH; }
        else { x0 = 0; w = apt::LINE_PX; }
    }

    // RGB pixels of the current view (caller holds mtx)
    std::vector<uint8_t> render(int& w, int& h) {
        refreshTelemetry();
        int x0;
        viewRange(x0, w);
        h = (int)lines.size();
        float lo, hi;
        levels(lo, hi);
        std::vector<uint8_t> rgb((size_t)w * h * 3);
        for (int y = 0; y < h; y++) {
            const auto& l = lines[rotate ? h - 1 - y : y];
            for (int x = 0; x < w; x++) {
                int sx = rotate ? w - 1 - x : x;
                uint8_t* o = &rgb[((size_t)y * w + x) * 3];
                if (view == 3) {
                    float vis = std::clamp((value(l, apt::CH_A_START + sx) - lo) / (hi - lo), 0.0f, 1.0f);
                    float ir = std::clamp((value(l, apt::CH_B_START + sx) - lo) / (hi - lo), 0.0f, 1.0f);
                    apt::falseColour(vis, ir, o);
                }
                else {
                    float v = (value(l, x0 + sx) - lo) / (hi - lo);
                    o[0] = o[1] = o[2] = (uint8_t)std::clamp(v * 255.0f, 0.0f, 255.0f);
                }
            }
        }
        return rgb;
    }

    void updateTexture() {
        int w, h;
        std::vector<uint8_t> c = render(w, h);
        rgba.resize((size_t)w * h * 4);
        for (size_t i = 0; i < (size_t)w * h; i++) {
            rgba[i * 4] = c[i * 3];
            rgba[i * 4 + 1] = c[i * 3 + 1];
            rgba[i * 4 + 2] = c[i * 3 + 2];
            rgba[i * 4 + 3] = 255;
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
    void savePng() {
        std::lock_guard<std::mutex> lck(mtx);
        if (lines.empty()) {
            status = "Nothing to save yet.";
            return;
        }
        int w, h;
        auto c = render(w, h);
        std::string dir = (std::string)core::args["root"] + "/apt";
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
        strftime(fn, sizeof(fn), "/apt_%Y%m%d_%H%M%S.png", &lt);
        std::string path = dir + fn;
        bool ok;
        if (view == 3) { ok = apt::writePngRgb(path, c, w, h); }
        else {
            std::vector<uint8_t> g((size_t)w * h);
            for (size_t i = 0; i < g.size(); i++) { g[i] = c[i * 3]; }
            ok = apt::writePngGrey(path, g, w, h);
        }
        status = ok ? "Saved " + path : "Could not write " + path;
        flog::info("APT: {}", status);
    }

    void startFile() {
        if (fileBusy) { return; }
        if (fileThread.joinable()) { fileThread.join(); }
        {
            std::lock_guard<std::mutex> lck(mtx);
            lines.clear();
            telem = apt::Telemetry();
            telemLines = 0;
            dirty = true;
        }
        fileBusy = true;
        status = "Decoding file...";
        std::string path = wavPath;
        fileThread = std::thread([this, path]() {
            std::string err;
            bool ok = apt::decodeAudioWav(path, [this](const std::vector<float>& l, float q) { addLine(l, q); }, err);
            std::lock_guard<std::mutex> lck(mtx);
            status = ok ? "File decoded: " + std::to_string(lines.size()) + " lines" : "File error: " + err;
            fileBusy = false;
        });
    }

    static void menuHandler(void* ctx) {
        AptDecoderModule* _this = (AptDecoderModule*)ctx;
        float w = ImGui::GetContentRegionAvail().x;
        if (!_this->enabled) { style::beginDisabled(); }
        ImGui::TextWrapped("NOAA ended APT transmissions in 2025. Live reception only works if a satellite is still "
                           "sending; archived recordings can be decoded below.");
        float bw = w / 3 - 4;
        if (ImGui::Button(CONCAT("NOAA 15##apt_15_", _this->name), ImVec2(bw, 0))) { tuner::tune(tuner::TUNER_MODE_NORMAL, _this->name, 137.620e6); }
        ImGui::SameLine();
        if (ImGui::Button(CONCAT("NOAA 18##apt_18_", _this->name), ImVec2(bw, 0))) { tuner::tune(tuner::TUNER_MODE_NORMAL, _this->name, 137.9125e6); }
        ImGui::SameLine();
        if (ImGui::Button(CONCAT("NOAA 19##apt_19_", _this->name), ImVec2(bw, 0))) { tuner::tune(tuner::TUNER_MODE_NORMAL, _this->name, 137.100e6); }
        {
            std::lock_guard<std::mutex> lck(_this->mtx);
            ImGui::Text("Lines: %d", (int)_this->lines.size());
        }
        ImGui::Text("Sync: %s", _this->rx.sync.locked() ? "locked" : "searching");
        if (ImGui::Checkbox(CONCAT("Show image##apt_show_", _this->name), &_this->showWindow)) { _this->save(); }
        ImGui::LeftLabel("View");
        ImGui::FillWidth();
        if (ImGui::Combo(CONCAT("##apt_view_", _this->name), &_this->view, "Both channels\0Channel A\0Channel B\0False colour (A + B)\0")) {
            _this->dirty = true;
            _this->save();
        }
        if (ImGui::Checkbox(CONCAT("Rotate 180 (northbound pass)##apt_rot_", _this->name), &_this->rotate)) {
            _this->dirty = true;
            _this->save();
        }
        if (ImGui::Checkbox(CONCAT("Calibrate with telemetry wedges##apt_cal_", _this->name), &_this->calibrate)) {
            _this->dirty = true;
            _this->save();
        }
        {
            std::lock_guard<std::mutex> lck(_this->mtx);
            if (_this->telem.valid) {
                ImGui::TextDisabled("A: AVHRR %s", apt::channelName(_this->telem.channelId[0]));
                ImGui::TextDisabled("B: AVHRR %s", apt::channelName(_this->telem.channelId[1]));
            }
            else { ImGui::TextDisabled("Telemetry: needs about 2 minutes of clean lines"); }
        }
        if (_this->view == 3) { ImGui::TextDisabled("False colour needs a daytime pass (A visible, B infrared)."); }
        if (ImGui::Button(CONCAT("Save PNG##apt_save_", _this->name), ImVec2(w / 2 - 4, 0))) { _this->savePng(); }
        ImGui::SameLine();
        if (ImGui::Button(CONCAT("Clear##apt_clear_", _this->name), ImVec2(w / 2 - 4, 0))) {
            std::lock_guard<std::mutex> lck(_this->mtx);
            _this->lines.clear();
            _this->telem = apt::Telemetry();
            _this->telemLines = 0;
            _this->dirty = true;
        }
        ImGui::TextUnformatted("Audio WAV (FM-demodulated APT)");
        ImGui::FillWidth();
        if (ImGui::InputText(CONCAT("##apt_wav_", _this->name), _this->wavPath, sizeof(_this->wavPath))) { _this->save(); }
        if (_this->fileBusy) { style::beginDisabled(); }
        if (ImGui::Button(CONCAT("Decode WAV file##apt_file_", _this->name), ImVec2(w, 0))) { _this->startFile(); }
        if (_this->fileBusy) { style::endDisabled(); }
        {
            std::lock_guard<std::mutex> lck(_this->mtx);
            if (!_this->status.empty()) { ImGui::TextWrapped("%s", _this->status.c_str()); }
        }
        if (!_this->enabled) { style::endDisabled(); }
    }

    static void fftRedraw(ImGui::WaterFall::FFTRedrawArgs args, void* ctx) {
        AptDecoderModule* _this = (AptDecoderModule*)ctx;
        if (!_this->enabled || !_this->showWindow) { return; }
        _this->drawWindow();
    }

    void drawWindow() {
        const ImGuiViewport* vp = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(ImVec2(vp->WorkPos.x + vp->WorkSize.x - 980, vp->WorkPos.y + 90), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSize(ImVec2(940, 700), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowBgAlpha(1.0f);
        bool open = true;
        if (ImGui::Begin(CONCAT("NOAA APT##", name), &open)) {
            std::lock_guard<std::mutex> lck(mtx);
            if (lines.empty()) { ImGui::TextUnformatted("No image lines yet. Tune to a pass, or decode a WAV recording from the menu."); }
            else {
                if (dirty) {
                    dirty = false;
                    updateTexture();
                }
                ImGui::Text("%d lines (%.1f min), sync quality %.2f", (int)lines.size(), lines.size() / 120.0, lastQuality);
                if (ImGui::BeginChild(CONCAT("##apt_img_", name), ImVec2(0, 0), false, ImGuiWindowFlags_HorizontalScrollbar)) {
                    float dw = ImGui::GetContentRegionAvail().x;
                    float dh = dw * texH / (float)texW;
                    ImGui::Image((void*)(intptr_t)texture, ImVec2(dw, dh));
                    // Follow the newest line while receiving top to bottom
                    if (!rotate && ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 40) { ImGui::SetScrollHereY(1.0f); }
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
    apt::Receiver rx;
    EventHandler<ImGui::WaterFall::FFTRedrawArgs> fftRedrawHandler;

    std::mutex mtx;
    std::vector<std::vector<float>> lines;
    float lastQuality = 0;
    bool dirty = false;
    std::string status;

    GLuint texture = 0;
    int texW = 1, texH = 1;
    std::vector<uint8_t> rgba;

    std::thread fileThread;
    std::atomic<bool> fileBusy { false };
    char wavPath[1024] = "";

    bool showWindow = true;
    int view = 0;
    bool rotate = false;
    bool calibrate = true;
    apt::Telemetry telem;
    size_t telemLines = 0;
};

MOD_EXPORT void _INIT_() {
    std::string root = (std::string)core::args["root"];
    json def = json({});
    config.setPath(root + "/apt_decoder_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new AptDecoderModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (AptDecoderModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}
