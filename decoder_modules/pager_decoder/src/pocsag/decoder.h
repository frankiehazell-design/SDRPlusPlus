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
#include "pocsag.h"

// POCSAG pager decoder: 512, 1200 and 2400 baud, found automatically. Shows page metadata (capcode, function,
// length); message contents are never decoded or shown: pages are personal.
class POCSAGDecoder : public Decoder {
public:
    static constexpr double POCSAG_RATE = 38400.0;   // a whole number of samples per symbol at every speed

    POCSAGDecoder(const std::string& name, VFOManager::VFO* vfo) : name(name), vfo(vfo), rx(POCSAG_RATE) {
        configureVfo();
        handler.init(vfo->output, _handler, this);
        rx.onBatch = [this](int baud) {
            std::lock_guard<std::mutex> lck(mtx);
            lastBaud = baud;
            batches++;
            lastBatch = time(nullptr);
        };
        rx.onPage = [this](const pocsag::Page& p) {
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

    ~POCSAGDecoder() { stop(); }

    void showMenu() {
        std::lock_guard<std::mutex> lck(mtx);
        if (!batches) { ImGui::TextDisabled("Waiting for POCSAG (512/1200/2400 Bd)..."); }
        else {
            ImGui::Text("%d baud, %llu batches", lastBaud, (unsigned long long)batches);
            long ago = (long)(time(nullptr) - lastBatch);
            ImGui::Text("Last transmission %lds ago", ago);
        }
        ImGui::Text("Pages: %llu", (unsigned long long)pages);
        ImGui::SameLine();
        if (ImGui::SmallButton(("Clear##pocsag_clear_" + name).c_str())) {
            rows.clear();
            pages = 0;
        }
        ImGui::TextDisabled("Metadata only, no message text");

        float h = 14 * ImGui::GetTextLineHeightWithSpacing();
        if (ImGui::BeginTable(("##pocsag_pages_" + name).c_str(), 5, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY,
                              ImVec2(0, h))) {
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableSetupColumn("Time");
            ImGui::TableSetupColumn("Capcode");
            ImGui::TableSetupColumn("Type");
            ImGui::TableSetupColumn("Words");
            ImGui::TableSetupColumn("Baud");
            ImGui::TableHeadersRow();
            static const char* fn[] = { "Numeric", "Tone 1", "Tone 2", "Alpha" };
            for (const auto& r : rows) {
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::TextUnformatted(r.time);
                ImGui::TableSetColumnIndex(1);
                ImGui::Text("%07u", r.page.capcode);
                ImGui::TableSetColumnIndex(2);
                // With no message words a page is tone only, whatever its function bits say
                ImGui::TextUnformatted(r.page.messageWords ? fn[r.page.function & 3] : "Tone only");
                ImGui::TableSetColumnIndex(3);
                if (r.page.complete) { ImGui::Text("%d", r.page.messageWords); }
                else { ImGui::TextDisabled("%d+", r.page.messageWords); }
                ImGui::TableSetColumnIndex(4);
                ImGui::Text("%d", r.page.baud);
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
        pocsag::Page page;
    };

    void configureVfo() {
        vfo->setBandwidthLimits(12500, 16000, false);
        vfo->setSampleRate(POCSAG_RATE, 12500);
    }

    static void _handler(dsp::complex_t* data, int count, void* ctx) {
        POCSAGDecoder* _this = (POCSAGDecoder*)ctx;
        _this->rx.process((const std::complex<float>*)data, (size_t)count);
    }

    std::string name;
    VFOManager::VFO* vfo;
    dsp::sink::Handler<dsp::complex_t> handler;
    pocsag::Receiver rx;

    std::mutex mtx;
    int lastBaud = 0;
    uint64_t batches = 0, pages = 0;
    time_t lastBatch = 0;
    std::deque<Row> rows;
};
