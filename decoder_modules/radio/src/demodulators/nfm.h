#pragma once
#include "../demod.h"
#include "../subtone.h"
#include <dsp/demod/fm.h>
#include <dsp/processor.h>
#include <atomic>

namespace demod {
    // Passes the NFM audio through unchanged and measures its CTCSS tone on the way
    class SubtoneTap : public dsp::Processor<dsp::stereo_t, dsp::stereo_t> {
        using base_type = dsp::Processor<dsp::stereo_t, dsp::stereo_t>;
    public:
        void init(dsp::stream<dsp::stereo_t>* in, double sampleRate) {
            det.setSampleRate(sampleRate);
            base_type::init(in);
        }

        double tone() const { return toneHz.load(); }
        int dcs() const { return dcsN.load(); }
        int dcsInv() const { return dcsI.load(); }
        int bursts() const { return burstCount.load(); }
        bool burstActive() const { return burstOn.load(); }
        double burstAge() const { return burstSince.load(); }

        int run() {
            int count = base_type::_in->read();
            if (count < 0) { return -1; }
            const dsp::stereo_t* in = base_type::_in->readBuf;
            mono.resize(count);
            for (int i = 0; i < count; i++) { mono[i] = in[i].l; }
            det.process(mono.data(), count);
            toneHz = det.tone();
            bool inv = false;
            int c = det.dcsCode(inv);
            dcsN = inv ? -1 : c;
            dcsI = det.dcsInverted();
            burstCount = det.toneBurst().bursts();
            burstOn = det.toneBurst().isActive();
            burstSince = det.toneBurst().secondsSince();
            memcpy(base_type::out.writeBuf, in, count * sizeof(dsp::stereo_t));
            base_type::_in->flush();
            if (!base_type::out.swap(count)) { return -1; }
            return count;
        }

    private:
        subtone::Detector det{ 50000.0 };
        std::vector<float> mono;
        std::atomic<double> toneHz{ 0.0 }, burstSince{ -1.0 };
        std::atomic<int> dcsN{ -1 }, dcsI{ -1 }, burstCount{ 0 };
        std::atomic<bool> burstOn{ false };
    };

    class NFM : public Demodulator {
    public:
        NFM() {}

        NFM(std::string name, ConfigManager* config, dsp::stream<dsp::complex_t>* input, double bandwidth, double audioSR) {
            init(name, config, input, bandwidth, audioSR);
        }

        ~NFM() { stop(); }

        void init(std::string name, ConfigManager* config, dsp::stream<dsp::complex_t>* input, double bandwidth, double audioSR) {
            this->name = name;
            this->_config = config;

            // Load config
            _config->acquire();
            if (config->conf[name][getName()].contains("lowPass")) {
                _lowPass = config->conf[name][getName()]["lowPass"];
            }
            _config->release();


            // Define structure
            demod.init(input, getIFSampleRate(), bandwidth, _lowPass);
            tap.init(&demod.out, getIFSampleRate());
        }

        void start() {
            demod.start();
            tap.start();
        }

        void stop() {
            demod.stop();
            tap.stop();
        }

        void showMenu() {
            if (ImGui::Checkbox(("Low Pass##_radio_wfm_lowpass_" + name).c_str(), &_lowPass)) {
                demod.setLowPass(_lowPass);
                _config->acquire();
                _config->conf[name][getName()]["lowPass"] = _lowPass;
                _config->release(true);
            }
            double t = tap.tone();
            int dn = tap.dcs(), di = tap.dcsInv();
            if (t > 0.0) { ImGui::Text("CTCSS tone: %.1f Hz", t); }
            else if (dn >= 0 && di >= 0) { ImGui::Text("DCS: D%03oN (same as D%03oI)", dn, di); }
            else if (dn >= 0) { ImGui::Text("DCS: D%03oN", dn); }
            else if (di >= 0) { ImGui::Text("DCS: D%03oI", di); }
            else { ImGui::TextDisabled("CTCSS / DCS: none"); }
            if (tap.burstActive()) { ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "1750 Hz tone burst"); }
            else if (tap.bursts() > 0) {
                ImGui::TextDisabled("1750 Hz bursts: %d, last %.0f s ago", tap.bursts(), tap.burstAge());
            }
        }

        void setBandwidth(double bandwidth) {
            demod.setBandwidth(bandwidth);
        }

        void setInput(dsp::stream<dsp::complex_t>* input) { demod.setInput(input); }

        void AFSampRateChanged(double newSR) {}

        // ============= INFO =============

        const char* getName() { return "FM"; }
        double getIFSampleRate() { return 50000.0; }
        double getAFSampleRate() { return getIFSampleRate(); }
        double getDefaultBandwidth() { return 12500.0; }
        double getMinBandwidth() { return 1000.0; }
        double getMaxBandwidth() { return getIFSampleRate(); }
        bool getBandwidthLocked() { return false; }
        double getDefaultSnapInterval() { return 2500.0; }
        int getVFOReference() { return ImGui::WaterfallVFO::REF_CENTER; }
        bool getDeempAllowed() { return true; }
        bool getPostProcEnabled() { return true; }
        int getDefaultDeemphasisMode() { return DEEMP_MODE_NONE; }
        bool getFMIFNRAllowed() { return true; }
        bool getNBAllowed() { return false; }
        bool getHighPassAllowed() { return true; }
        bool getSquelchAllowed() { return true; }
        dsp::stream<dsp::stereo_t>* getOutput() { return &tap.out; }

    private:
        dsp::demod::FM<dsp::stereo_t> demod;
        SubtoneTap tap;

        ConfigManager* _config = NULL;

        bool _lowPass = true;

        std::string name;
    };
}