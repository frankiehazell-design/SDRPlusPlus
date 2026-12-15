#pragma once
#include "../decoder.h"
#include <signal_path/vfo_manager.h>
#include <gui/style.h>
#include <imgui.h>
#include <dsp/sink/handler_sink.h>
#include <complex>
#include <ctime>
#include <deque>
#include <mutex>
#include "flex.h"

// FLEX pager decoder: frame headers and page metadata (capcode, message type, length). Message contents are
// never decoded or shown: pages are personal.
class FLEXDecoder : public Decoder {
public:
    static constexpr double FLEX_RATE = 32000.0;

    FLEXDecoder(const std::string& name, VFOManager::VFO* vfo) : name(name), vfo(vfo), rx(FLEX_RATE) {
        configureVfo();
        handler.init(vfo->output, _handler, this);
        rx.onFrame = [this](const flex::FrameInfo& f) {
            std::lock_guard<std::mutex> lck(mtx);
            last = f;
            haveFrame = true;
            frames++;
            wordsOk += f.wordsOk;
            words += f.words;
        };
        rx.onPage = [this](const flex::Page& p) {
            Row r;
            time_t t = time(nullptr);
            tm lt;
#ifdef _WIN32
            localtime_s(&lt, &t);
#else
            localtime_r(&t, &lt);
#endif
            strftime(r.time, sizeof(r.time), "%H:%M:%S", &lt);
            r.page = p;
            std::lock_guard<std::mutex> lck(mtx);
            rows.push_front(r);
            if (rows.size() > 500) { rows.pop_back(); }
            pages++;
        };
    }

    ~FLEXDecoder() { stop(); }

    void showMenu() {
        std::lock_guard<std::mutex> lck(mtx);
        if (!haveFrame) {
            ImGui::TextDisabled("Waiting for a FLEX frame...");
        }
        else {
            double s = last.secondsPastHour();
            int mm = (int)(s / 60);
            ImGui::Text("%d bps %d-level, %llu frames", last.mode.bps(), last.mode.levels, (unsigned long long)frames);
            ImGui::Text("Cycle %d frame %d (network clock xx:%02d:%04.1f)", last.cycle, last.frame, mm, s - mm * 60);
            float okPct = words ? 100.0f * wordsOk / words : 0.0f;
            ImGui::Text("Eye %.1f dB, data words OK %.0f%%", last.levelDb, okPct);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("Idle frames only send their first data block, so a\n"
                                  "low data-word figure on a quiet network is normal.");
            }
        }
        ImGui::Text("Pages: %llu", (unsigned long long)pages);
        ImGui::SameLine();
        if (ImGui::SmallButton(("Clear##flex_clear_" + name).c_str())) { rows.clear(); }
        ImGui::TextDisabled("Metadata only, no message text");

        float h = 14 * ImGui::GetTextLineHeightWithSpacing();
        if (ImGui::BeginTable(("##flex_pages_" + name).c_str(), 5, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY,
                              ImVec2(0, h))) {
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableSetupColumn("Time");
            ImGui::TableSetupColumn("Capcode");
            ImGui::TableSetupColumn("Type");
            ImGui::TableSetupColumn("Words");
            ImGui::TableSetupColumn("Frame");
            ImGui::TableHeadersRow();
            for (const auto& r : rows) {
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::TextUnformatted(r.time);
                ImGui::TableSetColumnIndex(1);
                ImGui::Text("%07u%s", r.page.capcode, r.page.longAddress ? " L" : "");
                ImGui::TableSetColumnIndex(2);
                if (r.page.vectorChecksumOk) { ImGui::TextUnformatted(flex::messageTypeName(r.page.type)); }
                else { ImGui::TextDisabled("%s?", flex::messageTypeName(r.page.type)); }
                ImGui::TableSetColumnIndex(3);
                ImGui::Text("%d", r.page.lengthWords);
                ImGui::TableSetColumnIndex(4);
                ImGui::Text("%d/%d %c", r.page.cycle, r.page.frame, r.page.phase);
            }
            ImGui::EndTable();
        }
    }

    void setVFO(VFOManager::VFO* vfo) {
        this->vfo = vfo;
        configureVfo();
        handler.setInput(vfo->output);
    }

    void start() { handler.start(); }
    void stop() { handler.stop(); }

private:
    struct Row {
        char time[16] = "";
        flex::Page page;
    };

    void configureVfo() {
        // +-4.8 kHz FSK at up to 3200 baud: 16 kHz of the channel
        vfo->setBandwidthLimits(12500, 20000, false);
        vfo->setSampleRate(FLEX_RATE, 16000);
    }

    static void _handler(dsp::complex_t* data, int count, void* ctx) {
        FLEXDecoder* _this = (FLEXDecoder*)ctx;
        // Only the DSP thread touches the receiver; its callbacks take the lock
        _this->rx.process((const std::complex<float>*)data, (size_t)count);
    }

    std::string name;
    VFOManager::VFO* vfo;
    dsp::sink::Handler<dsp::complex_t> handler;
    flex::Receiver rx;

    std::mutex mtx;
    flex::FrameInfo last;
    bool haveFrame = false;
    uint64_t frames = 0, pages = 0, wordsOk = 0, words = 0;
    std::deque<Row> rows;
};
