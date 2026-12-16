#include <imgui.h>
#include <config.h>
#include <core.h>
#include <gui/style.h>
#include <gui/gui.h>
#include <signal_path/signal_path.h>
#include <module.h>
#include <filesystem>
#include "meteor_demod.h"
#include <dsp/routing/splitter.h>
#include <dsp/buffer/reshaper.h>
#include <dsp/sink/handler_sink.h>
#include <meteor_demodulator_interface.h>
#include <gui/widgets/folder_select.h>
#include <gui/widgets/constellation_diagram.h>

#include <fstream>
#include <thread>
#include <cctype>
#include <atomic>
#include <utils/flog.h>
#include <utils/opengl_include_code.h>
#include "lrpt/lrpt.h"

#define CONCAT(a, b) ((std::string(a) + b).c_str())

SDRPP_MOD_INFO{
    /* Name:            */ "meteor_demodulator",
    /* Description:     */ "Meteor demodulator for SDR++",
    /* Author:          */ "Ryzerth",
    /* Version:         */ 0, 1, 0,
    /* Max instances    */ -1
};

ConfigManager config;

std::string genFileName(std::string prefix, std::string suffix) {
    time_t now = time(0);
    tm* ltm = localtime(&now);
    char buf[1024];
    sprintf(buf, "%s_%02d-%02d-%02d_%02d-%02d-%02d%s", prefix.c_str(), ltm->tm_hour, ltm->tm_min, ltm->tm_sec, ltm->tm_mday, ltm->tm_mon + 1, ltm->tm_year + 1900, suffix.c_str());
    return buf;
}

#define INPUT_SAMPLE_RATE 150000

class MeteorDemodulatorModule : public ModuleManager::Instance {
public:
    MeteorDemodulatorModule(std::string name) : folderSelect("%ROOT%/recordings") {
        this->name = name;

        writeBuffer = new int8_t[STREAM_BUFFER_SIZE];

        // Load config
        config.acquire();
        // Note: this first one may not be needed but I'm paranoid
        if (!config.conf.contains(name)) {
            config.conf[name] = json({});
        }
        if (config.conf[name].contains("recPath")) {
            folderSelect.setPath(config.conf[name]["recPath"]);
        }
        if (config.conf[name].contains("brokenModulation")) {
            brokenModulation = config.conf[name]["brokenModulation"];
        }
        if (config.conf[name].contains("oqpsk")) {
            oqpsk = config.conf[name]["oqpsk"];
        }
        if (config.conf[name].contains("liveDecode")) { liveDecode = config.conf[name]["liveDecode"]; }
        if (config.conf[name].contains("showImage")) { showImage = config.conf[name]["showImage"]; }
        if (config.conf[name].contains("passSave")) { passSave = (bool)config.conf[name]["passSave"]; }
        config.release();
        updateSaveDir();
        decBuf.resize(2 * STREAM_BUFFER_SIZE);

        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, 0, INPUT_SAMPLE_RATE, INPUT_SAMPLE_RATE, INPUT_SAMPLE_RATE, INPUT_SAMPLE_RATE, true);
        demod.init(vfo->output, 72000.0f, INPUT_SAMPLE_RATE, 33, 0.6f, 0.1f, 0.005f, brokenModulation, oqpsk, 1e-6, 0.01);
        split.init(&demod.out);
        split.bindStream(&symSinkStream);
        split.bindStream(&sinkStream);
        reshape.init(&symSinkStream, 1024, (72000 / 30) - 1024);
        symSink.init(&reshape.out, symSinkHandler, this);
        sink.init(&sinkStream, sinkHandler, this);

        demod.start();
        split.start();
        reshape.start();
        symSink.start();
        sink.start();

        gui::menu.registerEntry(name, menuHandler, this, this);
        core::modComManager.registerInterface("meteor_demodulator", name, moduleInterfaceHandler, this);
        fftRedrawHandler.ctx = this;
        fftRedrawHandler.handler = fftRedraw;
        gui::waterfall.onFFTRedraw.bindHandler(&fftRedrawHandler);
    }

    ~MeteorDemodulatorModule() {
        if (recording) {
            std::lock_guard<std::mutex> lck(recMtx);
            recording = false;
            recFile.close();
        }
        demod.stop();
        split.stop();
        reshape.stop();
        symSink.stop();
        sink.stop();
        sigpath::vfoManager.deleteVFO(vfo);
        gui::menu.removeEntry(name);
        gui::waterfall.onFFTRedraw.unbindHandler(&fftRedrawHandler);
        if (fileThread.joinable()) { fileThread.join(); }
        autoSave();
        joinSave();
        if (texture) { glDeleteTextures(1, &texture); }
    }

    void postInit() {}

    void enable() {
        double bw = gui::waterfall.getBandwidth();
        vfo = sigpath::vfoManager.createVFO(name, ImGui::WaterfallVFO::REF_CENTER, std::clamp<double>(0, -bw / 2.0, bw / 2.0), 150000, INPUT_SAMPLE_RATE, 150000, 150000, true);

        demod.setBrokenModulation(brokenModulation);
        demod.setInput(vfo->output);

        demod.start();
        split.start();
        reshape.start();
        symSink.start();
        sink.start();

        enabled = true;
    }

    void disable() {
        demod.stop();
        split.stop();
        reshape.stop();
        symSink.stop();
        sink.stop();

        sigpath::vfoManager.deleteVFO(vfo);
        enabled = false;
        // Writing a whole pass's PNGs takes a moment: not on the GUI thread
        autoSave(true);
    }

    bool isEnabled() {
        return enabled;
    }

private:
    static void menuHandler(void* ctx) {
        MeteorDemodulatorModule* _this = (MeteorDemodulatorModule*)ctx;

        float menuWidth = ImGui::GetContentRegionAvail().x;

        if (!_this->enabled) { style::beginDisabled(); }

        ImGui::SetNextItemWidth(menuWidth);
        _this->constDiagram.draw();

        if (_this->folderSelect.render("##meteor_rec" + _this->name)) {
            if (_this->folderSelect.pathIsValid()) {
                config.acquire();
                config.conf[_this->name]["recPath"] = _this->folderSelect.path;
                config.release(true);
            }
            _this->updateSaveDir();
        }

        if (ImGui::Checkbox(CONCAT("Broken modulation##meteor_rec", _this->name), &_this->brokenModulation)) {
            _this->demod.setBrokenModulation(_this->brokenModulation);
            config.acquire();
            config.conf[_this->name]["brokenModulation"] = _this->brokenModulation;
            config.release(true);
        }

        if (ImGui::Checkbox(CONCAT("OQPSK##oqpsk", _this->name), &_this->oqpsk)) {
            _this->demod.setOQPSK(_this->oqpsk);
            config.acquire();
            config.conf[_this->name]["oqpsk"] = _this->oqpsk;
            config.release(true);
        }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("On for Meteor-M2-3 and M2-4; off for the old Meteor-M2"); }

        if (!_this->folderSelect.pathIsValid() && _this->enabled) { style::beginDisabled(); }

        if (_this->recording) {
            if (ImGui::Button(CONCAT("Stop##meteor_rec_", _this->name), ImVec2(menuWidth, 0))) {
                _this->stopRecording();
            }
            ImGui::TextColored(ImVec4(1.0f, 0.0f, 0.0f, 1.0f), "Recording %.2fMB", (float)_this->dataWritten / 1000000.0f);
        }
        else {
            if (ImGui::Button(CONCAT("Record##meteor_rec_", _this->name), ImVec2(menuWidth, 0))) {
                _this->startRecording();
            }
            ImGui::TextUnformatted("Idle --.--MB");
        }

        if (!_this->folderSelect.pathIsValid() && _this->enabled) { style::endDisabled(); }

        _this->imageMenu(menuWidth);

        if (!_this->enabled) { style::endDisabled(); }
    }

    // ---- LRPT images --------------------------------------------------------

    void imageMenu(float menuWidth) {
        ImGui::Separator();
        ImGui::TextUnformatted("LRPT images");
        if (ImGui::Checkbox(CONCAT("Decode live##meteor_live_", name), &liveDecode)) {
            config.acquire();
            config.conf[name]["liveDecode"] = liveDecode;
            config.release(true);
        }
        ImGui::SameLine();
        if (ImGui::Checkbox(CONCAT("Show image##meteor_show_", name), &showImage)) {
            config.acquire();
            config.conf[name]["showImage"] = showImage;
            config.release(true);
        }
        bool ps = passSave;
        if (ImGui::Checkbox(CONCAT("Save each pass, then start afresh##meteor_pass_", name), &ps)) {
            passSave = ps;
            config.acquire();
            config.conf[name]["passSave"] = ps;
            config.release(true);
        }
        if (ImGui::IsItemHovered()) { ImGui::SetTooltip("A minute after the signal is lost, save the pictures and clear them for the next pass"); }
        lrpt::Stats st = lrptDec.stats();
        if (fileBusy) { ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "Decoding file..."); }
        else if (st.locked) { ImGui::TextColored(ImVec4(0.3f, 1.0f, 0.3f, 1.0f), "Frame sync locked"); }
        else { ImGui::TextDisabled("Searching for frame sync"); }
        uint64_t cws = st.rsOk + st.rsFailed;
        ImGui::Text("Frames %llu, good %.0f%%", (unsigned long long)st.frames, cws ? 100.0 * st.rsOk / cws : 0.0);
        ImGui::Text("Packets %llu", (unsigned long long)st.packets);
        std::string lines;
        for (auto& [apid, n] : lrptDec.channelLines()) {
            char b[32];
            snprintf(b, sizeof(b), "%sch%d %d", lines.empty() ? "" : ", ", apid - lrpt::FIRST_APID + 1, n);
            lines += b;
        }
        ImGui::TextWrapped("Lines: %s", lines.empty() ? "none yet" : lines.c_str());
        float half = (menuWidth - ImGui::GetStyle().ItemSpacing.x) / 2.0f;
        if (ImGui::Button(CONCAT("Save images##meteor_save_", name), ImVec2(half, 0))) { saveImages(); }
        ImGui::SameLine();
        // Not while a file is being decoded: that would restart its picture from the middle
        if (fileBusy) { style::beginDisabled(); }
        bool clear = ImGui::Button(CONCAT("Clear##meteor_clear_", name), ImVec2(half, 0));
        if (fileBusy) { style::endDisabled(); }
        if (clear && !fileBusy) {
            autoSave();
            joinSave();   // a save started by disable() must read the pass before it is cleared
            {
                std::lock_guard<std::mutex> lck(decMtx);
                lrptDec.reset();
            }
            savedLines = 0;
            imgDirty = true;
        }
        ImGui::SetNextItemWidth(menuWidth);
        ImGui::InputTextWithHint(CONCAT("##meteor_sfile_", name), "path to a .s recording", sFile, sizeof(sFile));
        if (fileBusy) { style::beginDisabled(); }
        if (ImGui::Button(CONCAT("Decode .s file##meteor_dec_", name), ImVec2(menuWidth, 0))) { startFileDecode(); }
        if (fileBusy) { style::endDisabled(); }
        std::string st2 = getStatus();
        if (!st2.empty()) { ImGui::TextWrapped("%s", st2.c_str()); }
    }

    int totalLines() {
        int m = 0;
        for (auto& [a, n] : lrptDec.channelLines()) { m = (std::max)(m, n); }
        return m;
    }

    // async: write the files on a thread of their own (joined before the next save, a reset or the module's end)
    void saveImages(bool async = false) {
        joinSave();
        std::string dir = getSaveDir();
        std::string prefix = genFileName(dir + "/meteor_lrpt_" + fileTag(), "");
        savedLines = totalLines();
        auto job = [this, dir, prefix]() {
            auto files = lrptDec.saveAll(prefix);
            setStatus(files.empty() ? "Nothing to save yet." : "Saved " + std::to_string(files.size()) + " images to " + dir);
            for (auto& f : files) { flog::info("Meteor LRPT: saved {}", f); }
        };
        if (async) {
            setStatus("Saving images...");
            saveThread = std::thread(job);
        }
        else { job(); }
    }

    // Where pictures go, kept as a string so the DSP thread can read it (folderSelect belongs to the GUI)
    void updateSaveDir() {
        std::string d = folderSelect.pathIsValid() ? folderSelect.expandString(folderSelect.path) : (std::string)core::args["root"] + "/recordings";
        std::lock_guard<std::mutex> lck(statusMtx);
        saveDir = d;
    }
    std::string getSaveDir() {
        std::lock_guard<std::mutex> lck(statusMtx);
        return saveDir;
    }
    // The instance name in file names, so two instances (137.1 and 137.9 MHz) never write the same file
    std::string fileTag() {
        std::string t;
        for (char c : name) { t += std::isalnum((unsigned char)c) ? c : '-'; }
        return t;
    }

    // DSP thread, decMtx held, after each block: once the satellite has been gone for a minute, save the pass and
    // start a fresh picture for the next one. For unattended use: SDR++ does not save module state when it exits.
    void checkPassEnd() {
        // Good frames, not the lock: a moment's false lock on noise must not keep the pass open
        auto now = std::chrono::steady_clock::now();
        uint64_t ok = lrptDec.stats().rsOk;
        if (ok != lastRsOk) {
            lastRsOk = ok;
            lastLocked = now;
            sawLock = true;
            return;
        }
        if (!sawLock || now - lastLocked < std::chrono::seconds(60)) { return; }
        sawLock = false;
        int lines = totalLines();
        if (lines >= 8 && lines > savedLines) {   // a weak, short pass is still worth keeping
            std::string dir = getSaveDir();
            auto files = lrptDec.saveAll(genFileName(dir + "/meteor_lrpt_" + fileTag(), ""));
            setStatus("Pass saved: " + std::to_string(files.size()) + " images, " + std::to_string(lines) + " lines, in " + dir);
            for (auto& f : files) { flog::info("Meteor LRPT: pass saved {}", f); }
        }
        lrptDec.reset();
        lastRsOk = 0;
        savedLines = 0;
        imgDirty = true;
    }

    void joinSave() {
        if (saveThread.joinable()) { saveThread.join(); }
    }

    // Images not saved yet are saved when the module is turned off, cleared or closed
    void autoSave(bool async = false) {
        if (totalLines() > savedLines) { saveImages(async); }
    }

    void startFileDecode() {
        if (fileBusy) { return; }
        if (fileThread.joinable()) { fileThread.join(); }
        std::string path = sFile;
        autoSave();
        joinSave();   // as for Clear
        {
            // Under decMtx, so no live block is pushed between the reset and the file's own symbols
            std::lock_guard<std::mutex> lck(decMtx);
            fileBusy = true;
            lrptDec.reset();
        }
        savedLines = 0;
        setStatus("Decoding " + path);
        fileThread = std::thread([this, path]() {
            FILE* f = fopen(path.c_str(), "rb");
            if (!f) {
                setStatus("Could not open " + path);
                fileBusy = false;
                return;
            }
            std::vector<int8_t> b(2 * 65536);
            size_t got;
            while ((got = fread(b.data(), 1, b.size(), f)) >= 2) {
                lrptDec.push(b.data(), got / 2);
                imgDirty = true;
            }
            fclose(f);
            lrpt::Stats st = lrptDec.stats();
            setStatus("Decoded " + std::to_string(st.frames) + " frames, " + std::to_string(totalLines()) + " lines");
            fileBusy = false;
        });
    }

    static void fftRedraw(ImGui::WaterFall::FFTRedrawArgs args, void* ctx) {
        MeteorDemodulatorModule* _this = (MeteorDemodulatorModule*)ctx;
        if (!_this->showImage) { return; }
        _this->drawImageWindow();
    }

    void drawImageWindow() {
        ImGui::SetNextWindowSize(ImVec2(820, 700), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowBgAlpha(1.0f);
        bool open = true;
        if (ImGui::Begin(CONCAT("Meteor LRPT##", name), &open)) {
            const char* views[] = { "Colour (2-2-1)", "Channel 1", "Channel 2", "Channel 3", "Channel 4", "Channel 5", "Channel 6" };
            ImGui::SetNextItemWidth(200);
            if (ImGui::Combo(CONCAT("##meteor_view_", name), &view, views, 7)) { imgDirty = true; }
            // Refresh the picture about once a second while lines arrive
            auto now = std::chrono::steady_clock::now();
            if (imgDirty || (lrptDec.stats().packets != texPackets && now - lastTex > std::chrono::seconds(1))) {
                updateTexture();
                lastTex = now;
                imgDirty = false;
            }
            if (!viewNote.empty()) { ImGui::TextDisabled("%s", viewNote.c_str()); }
            if (texH == 0) { ImGui::TextUnformatted("No image lines yet. Tune to a Meteor-M pass, or decode a .s recording from the menu."); }
            else if (ImGui::BeginChild(CONCAT("##meteor_img_", name), ImVec2(0, 0), false)) {
                float dw = ImGui::GetContentRegionAvail().x;
                ImGui::Image((void*)(intptr_t)texture, ImVec2(dw, dw * texH / (float)texW));
                if (ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 40) { ImGui::SetScrollHereY(1.0f); }
                ImGui::EndChild();
            }
        }
        ImGui::End();
        if (!open) {
            showImage = false;
            config.acquire();
            config.conf[name]["showImage"] = false;
            config.release(true);
        }
    }

    void updateTexture() {
        texPackets = lrptDec.stats().packets;
        int lines = 0;
        std::vector<uint8_t> rgba;
        viewNote.clear();
        int grey = view == 0 ? 0 : lrpt::FIRST_APID + view - 1;
        if (view == 0) {
            auto rgb = lrptDec.composite(65, 65, 64, lines);
            if (lines == 0) {
                // No channels 1 and 2 (a night pass sends infrared ones): show the first channel there is
                for (auto& [apid, n] : lrptDec.channelLines()) {
                    if (n > 0) {
                        grey = apid;
                        viewNote = "Colour needs channels 1 and 2: showing channel " + std::to_string(apid - lrpt::FIRST_APID + 1);
                        break;
                    }
                }
            }
            rgba.resize((size_t)lines * lrpt::IMAGE_WIDTH * 4);
            for (size_t i = 0; i < (size_t)lines * lrpt::IMAGE_WIDTH; i++) {
                rgba[4 * i] = rgb[3 * i];
                rgba[4 * i + 1] = rgb[3 * i + 1];
                rgba[4 * i + 2] = rgb[3 * i + 2];
                rgba[4 * i + 3] = 255;
            }
        }
        if (grey) {
            auto g = lrptDec.channel(grey, lines);
            rgba.resize((size_t)lines * lrpt::IMAGE_WIDTH * 4);
            for (size_t i = 0; i < (size_t)lines * lrpt::IMAGE_WIDTH; i++) {
                rgba[4 * i] = rgba[4 * i + 1] = rgba[4 * i + 2] = g[i];
                rgba[4 * i + 3] = 255;
            }
        }
        texW = lrpt::IMAGE_WIDTH;
        // A picture taller than the GPU allows shows its newest part
        GLint maxTex = 0;
        glGetIntegerv(GL_MAX_TEXTURE_SIZE, &maxTex);
        size_t skip = 0;
        if (maxTex > 0 && lines > maxTex) {
            skip = (size_t)(lines - maxTex) * texW * 4;
            lines = maxTex;
        }
        texH = lines;
        if (lines == 0) { return; }
        if (!texture) { glGenTextures(1, &texture); }
        glBindTexture(GL_TEXTURE_2D, texture);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, texW, texH, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data() + skip);
    }

    static void symSinkHandler(dsp::complex_t* data, int count, void* ctx) {
        MeteorDemodulatorModule* _this = (MeteorDemodulatorModule*)ctx;

        dsp::complex_t* buf = _this->constDiagram.acquireBuffer();
        memcpy(buf, data, 1024 * sizeof(dsp::complex_t));
        _this->constDiagram.releaseBuffer();
    }

    static void sinkHandler(dsp::complex_t* data, int count, void* ctx) {
        MeteorDemodulatorModule* _this = (MeteorDemodulatorModule*)ctx;
        if (_this->liveDecode) {
            std::lock_guard<std::mutex> dlck(_this->decMtx);
            if (!_this->fileBusy) {
                int n = (std::min)(count, (int)_this->decBuf.size() / 2);
                for (int i = 0; i < n; i++) {
                    _this->decBuf[2 * i] = (int8_t)std::clamp<int>(data[i].re * 84.0f, -127, 127);
                    _this->decBuf[2 * i + 1] = (int8_t)std::clamp<int>(data[i].im * 84.0f, -127, 127);
                }
                _this->lrptDec.push(_this->decBuf.data(), n);
                if (_this->passSave) { _this->checkPassEnd(); }
            }
        }
        std::lock_guard<std::mutex> lck(_this->recMtx);
        if (!_this->recording) { return; }
        for (int i = 0; i < count; i++) {
            _this->writeBuffer[(2 * i)] = std::clamp<int>(data[i].re * 84.0f, -127, 127);
            _this->writeBuffer[(2 * i) + 1] = std::clamp<int>(data[i].im * 84.0f, -127, 127);
        }
        _this->recFile.write((char*)_this->writeBuffer, count * 2);
        _this->dataWritten += count * 2;
    }

    void startRecording() {
        std::lock_guard<std::mutex> lck(recMtx);
        dataWritten = 0;
        std::string filename = genFileName(folderSelect.expandString(folderSelect.path) + "/meteor", ".s");
        recFile = std::ofstream(filename, std::ios::binary);
        if (recFile.is_open()) {
            flog::info("Recording to '{0}'", filename);
            recording = true;
        }
        else {
            flog::error("Could not open file for recording!");
        }
    }

    void stopRecording() {
        std::lock_guard<std::mutex> lck(recMtx);
        recording = false;
        recFile.close();
        dataWritten = 0;
    }

    static void moduleInterfaceHandler(int code, void* in, void* out, void* ctx) {
        MeteorDemodulatorModule* _this = (MeteorDemodulatorModule*)ctx;
        if (code == METEOR_DEMODULATOR_IFACE_CMD_START) {
            if (!_this->recording) { _this->startRecording(); }
        }
        else if (code == METEOR_DEMODULATOR_IFACE_CMD_STOP) {
            if (_this->recording) { _this->stopRecording(); }
        }
    }

    std::string name;
    bool enabled = true;

    // DSP Chain
    VFOManager::VFO* vfo;
    dsp::demod::Meteor demod;
    dsp::routing::Splitter<dsp::complex_t> split;

    dsp::stream<dsp::complex_t> symSinkStream;
    dsp::stream<dsp::complex_t> sinkStream;
    dsp::buffer::Reshaper<dsp::complex_t> reshape;
    dsp::sink::Handler<dsp::complex_t> symSink;
    dsp::sink::Handler<dsp::complex_t> sink;

    ImGui::ConstellationDiagram constDiagram;

    FolderSelect folderSelect;

    std::mutex recMtx;
    bool recording = false;
    uint64_t dataWritten = 0;
    std::ofstream recFile;
    bool brokenModulation = false;
    bool oqpsk = true;   // Meteor-M2-3 and M2-4 send OQPSK; the old Meteor-M2 sent QPSK
    int8_t* writeBuffer;

    // LRPT image decoding
    lrpt::Decoder lrptDec;
    std::vector<int8_t> decBuf;
    bool liveDecode = true;
    bool showImage = true;
    int view = 0;
    std::atomic<int> savedLines{ 0 };
    std::atomic<bool> passSave{ true };   // set by the GUI, read by the DSP thread
    std::string saveDir;   // guarded by statusMtx
    bool sawLock = false;  // DSP thread only
    uint64_t lastRsOk = 0;
    std::chrono::steady_clock::time_point lastLocked;
    std::mutex statusMtx;
    std::string imgStatus;   // guarded by statusMtx
    void setStatus(const std::string& v) {
        std::lock_guard<std::mutex> lck(statusMtx);
        imgStatus = v;
    }
    std::string getStatus() {
        std::lock_guard<std::mutex> lck(statusMtx);
        return imgStatus;
    }
    char sFile[512] = "";
    std::atomic<bool> fileBusy{ false };
    std::atomic<bool> imgDirty{ false };
    std::thread fileThread;
    std::thread saveThread;
    std::string viewNote;   // GUI thread only
    std::mutex decMtx;   // live pushes vs switching the decoder over to a file
    GLuint texture = 0;
    int texW = 0, texH = 0;
    uint64_t texPackets = 0;
    std::chrono::steady_clock::time_point lastTex;
    EventHandler<ImGui::WaterFall::FFTRedrawArgs> fftRedrawHandler;
};

MOD_EXPORT void _INIT_() {
    // Create default recording directory
    std::string root = (std::string)core::args["root"];
    if (!std::filesystem::exists(root + "/recordings")) {
        flog::warn("Recordings directory does not exist, creating it");
        if (!std::filesystem::create_directory(root + "/recordings")) {
            flog::error("Could not create recordings directory");
        }
    }
    json def = json({});
    config.setPath(root + "/meteor_demodulator_config.json");
    config.load(def);
    config.enableAutoSave();
}

MOD_EXPORT ModuleManager::Instance* _CREATE_INSTANCE_(std::string name) {
    return new MeteorDemodulatorModule(name);
}

MOD_EXPORT void _DELETE_INSTANCE_(void* instance) {
    delete (MeteorDemodulatorModule*)instance;
}

MOD_EXPORT void _END_() {
    config.disableAutoSave();
    config.save();
}