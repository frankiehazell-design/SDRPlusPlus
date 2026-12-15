#pragma once
// Automatic recording: when the identifier sees a signal of a chosen type, save that signal's channel (shifted to
// 0 Hz, filtered and decimated) to a WAV file that SDR++'s File Source can play, starting a little before it was
// detected and stopping a few seconds after it was last seen. Each recording is logged to a CSV file.
// No GUI code here, so it can be tested on its own.
#include "sigid.h"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace sigid {

    // Shift one channel to 0 Hz, low-pass it and keep every D-th sample, writing 16-bit stereo IQ WAV
    class ChannelRecorder {
    public:
        // fs: input rate; offsetHz: channel centre relative to the input's centre; bwHz: signal width
        ChannelRecorder(const std::string& path, double fs, double offsetHz, double bwHz) : path_(path) {
            double target = std::max(2.0 * bwHz, 25000.0);
            dec_ = std::max(1, (int)std::floor(fs / target));
            outRate_ = fs / dec_;
            // Windowed-sinc low-pass: pass +-0.6 bw, gone by the output Nyquist frequency
            double cut = std::min(0.6 * bwHz + 0.25 * (outRate_ / 2.0 - 0.6 * bwHz), outRate_ / 2.0) / fs;
            int n = std::clamp(16 * dec_ + 1, 31, 4001) | 1;   // Blackman transition ~5.5 fs/n: about the output bandwidth
            taps_.resize(n);
            double sum = 0.0;
            for (int i = 0; i < n; i++) {
                double m = i - (n - 1) / 2.0;
                double s = m == 0.0 ? 2.0 * cut : std::sin(2.0 * PI_ * cut * m) / (PI_ * m);
                double w = 0.42 - 0.5 * std::cos(2.0 * PI_ * i / (n - 1)) + 0.08 * std::cos(4.0 * PI_ * i / (n - 1));
                taps_[i] = (float)(s * w);
                sum += s * w;
            }
            for (auto& t : taps_) { t = (float)(t / sum); }
            hist_.assign(2 * n, cf(0, 0));
            step_ = cf((float)std::cos(-2.0 * PI_ * offsetHz / fs), (float)std::sin(-2.0 * PI_ * offsetHz / fs));
            f_ = fopen(path.c_str(), "wb");
            if (f_) { writeHeader(); }
        }
        ~ChannelRecorder() { close(); }

        bool ok() const { return f_ != nullptr; }
        double outRate() const { return outRate_; }
        double seconds() const { return samplesOut_ / outRate_; }
        uint64_t bytes() const { return 44 + samplesOut_ * 4; }
        const std::string& path() const { return path_; }

        void push(const cf* x, size_t count) {
            if (!f_) { return; }
            const size_t n = taps_.size();
            for (size_t k = 0; k < count; k++) {
                cf v = x[k] * nco_;
                nco_ *= step_;
                if ((++renorm_ & 1023) == 0) { nco_ /= std::abs(nco_); }
                // Doubled history so the newest n samples are always contiguous
                hist_[pos_] = v;
                hist_[pos_ + n] = v;
                pos_ = (pos_ + 1) % n;
                if (++phase_ < dec_) { continue; }
                phase_ = 0;
                cf acc(0, 0);
                const cf* h = &hist_[pos_];   // oldest first
                for (size_t i = 0; i < n; i++) { acc += h[i] * taps_[n - 1 - i]; }
                out_.push_back((int16_t)std::clamp(acc.real() * 32768.0f, -32767.0f, 32767.0f));
                out_.push_back((int16_t)std::clamp(acc.imag() * 32768.0f, -32767.0f, 32767.0f));
                samplesOut_++;
            }
            if (out_.size() >= 16384) { flush(); }
        }

        void close() {
            if (!f_) { return; }
            flush();
            fseek(f_, 0, SEEK_SET);
            writeHeader();
            fclose(f_);
            f_ = nullptr;
        }

    private:
        static constexpr double PI_ = 3.14159265358979323846;

        void flush() {
            if (!f_ || out_.empty()) { return; }
            fwrite(out_.data(), 2, out_.size(), f_);
            out_.clear();
            // Keep the header's sizes current, so a file cut off by a crash or power cut still plays
            fseek(f_, 0, SEEK_SET);
            writeHeader();
            fseek(f_, 0, SEEK_END);
        }
        void writeHeader() {
            uint32_t sr = (uint32_t)std::lround(outRate_);
            uint32_t data = (uint32_t)std::min<uint64_t>(samplesOut_ * 4, 0xFFFFFFF0u);
            auto u32 = [&](uint32_t v) { fwrite(&v, 4, 1, f_); };
            auto u16 = [&](uint16_t v) { fwrite(&v, 2, 1, f_); };
            fwrite("RIFF", 1, 4, f_); u32(36 + data); fwrite("WAVE", 1, 4, f_);
            fwrite("fmt ", 1, 4, f_); u32(16); u16(1); u16(2); u32(sr); u32(sr * 4); u16(4); u16(16);
            fwrite("data", 1, 4, f_); u32(data);
        }

        std::string path_;
        FILE* f_ = nullptr;
        int dec_ = 1, phase_ = 0;
        double outRate_ = 0.0;
        std::vector<float> taps_;
        std::vector<cf> hist_;
        size_t pos_ = 0;
        cf nco_{ 1.0f, 0.0f }, step_{ 1.0f, 0.0f };
        uint32_t renorm_ = 0;
        std::vector<int16_t> out_;
        uint64_t samplesOut_ = 0;
    };

    struct AutoRecConfig {
        bool enabled = false;
        std::vector<std::string> types;   // a signal is recorded when its label contains one of these (any case)
        float minConfidence = 0.6f;
        double preSec = 2.0;     // kept from before the detection (covers the capture and analysis delay)
        double hangSec = 4.0;    // stop this long after the signal was last seen
        double maxSec = 300.0;   // longest single recording
        int maxActive = 4;
        double maxFolderMB = 2000.0;   // no new recordings once the folder holds this much
        std::string folder;
    };

    struct RecEvent {
        int signalId = 0;
        double freqHz = 0.0, bandwidthHz = 0.0;
        std::string label;
        float confidence = 0.0f;
        std::time_t started = 0;
        double seconds = 0.0;
        std::string file;
        bool active = false;
    };

    // Splits "TETRA uplink, NFM voice; DMR" into trimmed entries
    inline std::vector<std::string> splitTypes(const std::string& s) {
        std::vector<std::string> out;
        std::string cur;
        for (char c : s + ",") {
            if (c == ',' || c == ';') {
                size_t a = cur.find_first_not_of(" \t"), b = cur.find_last_not_of(" \t");
                if (a != std::string::npos) { out.push_back(cur.substr(a, b - a + 1)); }
                cur.clear();
            }
            else { cur += c; }
        }
        return out;
    }

    inline bool labelMatches(const std::string& label, const std::vector<std::string>& types) {
        auto lower = [](std::string s) {
            for (auto& c : s) { c = (char)std::tolower((unsigned char)c); }
            return s;
        };
        std::string l = lower(label);
        for (const auto& t : types) {
            if (!t.empty() && l.find(lower(t)) != std::string::npos) { return true; }
        }
        return false;
    }

    class AutoRecorder {
    public:
        void setConfig(const AutoRecConfig& c) {
            std::lock_guard<std::mutex> lck(mtx_);
            bool folderChanged = c.folder != cfg_.folder;
            cfg_ = c;
            if (folderChanged) { folderBytes_ = folderSize(c.folder); }
            if (!c.enabled) {
                stopAll();
                forgetStream();
            }
        }
        AutoRecConfig config() {
            std::lock_guard<std::mutex> lck(mtx_);
            return cfg_;
        }

        // IQ thread: every block of samples. Keeps the last preSec for pre-roll and feeds active recordings.
        // A change of centre frequency or sample rate ends every recording (the channel has moved).
        void push(const cf* x, size_t n, double fs, double centreHz) {
            std::lock_guard<std::mutex> lck(mtx_);
            if (!cfg_.enabled) { return; }
            if (fs != fs_ || centreHz != centre_) {
                stopAll();
                fs_ = fs;
                centre_ = centreHz;
                ring_.assign((size_t)std::max(1.0, fs * cfg_.preSec), cf(0, 0));
                ringPos_ = ringFill_ = 0;
            }
            for (auto& a : active_) { a.rec->push(x, n); }
            for (size_t k = 0; k < n; k++) {
                ring_[ringPos_] = x[k];
                ringPos_ = (ringPos_ + 1) % ring_.size();
            }
            ringFill_ = std::min(ring_.size(), ringFill_ + n);
        }

        // Worker: after each analysis pass. nowSec is a steady clock; wall is the time for file names and the log.
        // While scanning (the source keeps retuning) nothing new starts.
        void onPass(const std::vector<TrackedSignal>& sigs, uint64_t pass, double nowSec, std::time_t wall, bool scanning = false) {
            // Measure the folder again now and then (files may have been deleted), outside the lock: the IQ thread
            // must not wait on the disk
            std::string folder;
            bool rescan;
            {
                std::lock_guard<std::mutex> lck(mtx_);
                folder = cfg_.folder;
                rescan = cfg_.enabled && nowSec - lastScan_ >= RESCAN_SEC;
                if (rescan) { lastScan_ = nowSec; }
            }
            double scanned = rescan ? folderSize(folder) : -1.0;
            std::lock_guard<std::mutex> lck(mtx_);
            if (scanned >= 0.0 && folder == cfg_.folder) {
                // What is on disk includes the recordings still open: keep those apart (they count via activeBytes)
                folderBytes_ = std::max(0.0, scanned - activeBytes());
            }
            if (!cfg_.enabled || fs_ <= 0.0) { return; }
            for (auto& a : active_) {
                for (const auto& s : sigs) {
                    if (s.id == a.ev.signalId && s.lastSeen == pass) { a.lastSeen = nowSec; }
                }
            }
            // Stop the ones that went quiet or ran too long
            for (size_t i = 0; i < active_.size();) {
                Active& a = active_[i];
                if (nowSec - a.lastSeen > cfg_.hangSec || a.rec->seconds() >= cfg_.maxSec) {
                    finish(a);
                    active_.erase(active_.begin() + i);
                }
                else { i++; }
            }
            // The folder limit counts recordings in progress too: at the limit, stop them
            if (!active_.empty() && (folderBytes_ + activeBytes()) / 1e6 >= cfg_.maxFolderMB) {
                stopAll();
                status_ = "Folder size limit reached: stopped recording";
            }
            if (scanning) { return; }
            for (const auto& s : sigs) {
                if (s.lastSeen != pass || s.cls.confidence < cfg_.minConfidence || !labelMatches(s.cls.label, cfg_.types)) { continue; }
                bool busy = false;
                for (const auto& a : active_) {
                    busy = busy || a.ev.signalId == s.id || std::abs(a.ev.freqHz - s.freqHz) < std::max(a.ev.bandwidthHz, s.bandwidthHz) / 2.0;
                }
                if (busy) { continue; }
                if ((int)active_.size() >= cfg_.maxActive) { status_ = "Too many at once: skipped " + s.cls.label; continue; }
                if ((folderBytes_ + activeBytes()) / 1e6 >= cfg_.maxFolderMB) { status_ = "Folder size limit reached: not recording"; continue; }
                start(s, nowSec, wall);
            }
        }

        // Most recent first: active recordings, then finished ones
        std::vector<RecEvent> events() {
            std::lock_guard<std::mutex> lck(mtx_);
            std::vector<RecEvent> out;
            for (auto it = active_.rbegin(); it != active_.rend(); ++it) {
                RecEvent e = it->ev;
                e.seconds = it->rec->seconds();
                out.push_back(e);
            }
            for (auto it = done_.rbegin(); it != done_.rend(); ++it) { out.push_back(*it); }
            return out;
        }
        std::string status() {
            std::lock_guard<std::mutex> lck(mtx_);
            return status_;
        }
        int recordedCount() {
            std::lock_guard<std::mutex> lck(mtx_);
            return (int)done_.size();
        }
        double folderMB() {
            std::lock_guard<std::mutex> lck(mtx_);
            return (folderBytes_ + activeBytes()) / 1e6;
        }
        void stop() {
            std::lock_guard<std::mutex> lck(mtx_);
            stopAll();
            forgetStream();
        }

    private:
        struct Active {
            RecEvent ev;
            std::unique_ptr<ChannelRecorder> rec;
            double lastSeen = 0.0;
        };

        static double folderSize(const std::string& dir) {
            double total = 0.0;
            std::error_code ec;
            if (dir.empty() || !std::filesystem::is_directory(dir, ec)) { return 0.0; }
            for (const auto& e : std::filesystem::directory_iterator(dir, ec)) {
                if (e.is_regular_file(ec)) { total += (double)e.file_size(ec); }
            }
            return total;
        }

        static std::string safeName(const std::string& s) {
            std::string o;
            for (char c : s) { o += std::isalnum((unsigned char)c) ? c : '-'; }
            while (o.find("--") != std::string::npos) { o.erase(o.find("--"), 1); }
            while (!o.empty() && o.back() == '-') { o.pop_back(); }
            return o.empty() ? "signal" : o;
        }

        void start(const TrackedSignal& s, double nowSec, std::time_t wall) {
            std::error_code ec;
            std::filesystem::create_directories(cfg_.folder, ec);
            std::tm t{};
#ifdef _WIN32
            gmtime_s(&t, &wall);
#else
            gmtime_r(&wall, &t);
#endif
            char ts[32];
            strftime(ts, sizeof(ts), "%Y%m%d_%H%M%SZ", &t);
            // File Source reads the frequency from the first "<digits>Hz" in the name
            // Same type and frequency again within the same second (after maxSec, say): number it, never overwrite.
            // The suffix goes before the frequency, which must stay last for File Source.
            std::string stem = cfg_.folder + "/sigid_" + ts + "_" + safeName(s.cls.label);
            std::string tail = "_" + std::to_string((long long)std::llround(s.freqHz)) + "Hz.wav";
            std::string path = stem + tail;
            for (int k = 2; std::filesystem::exists(path, ec) && k < 100; k++) { path = stem + "-" + std::to_string(k) + tail; }
            Active a;
            a.rec = std::make_unique<ChannelRecorder>(path, fs_, s.freqHz - centre_, std::max(s.bandwidthHz, 5000.0));
            if (!a.rec->ok()) {
                status_ = "Could not write " + path;
                return;
            }
            // Pre-roll: the oldest sample in the ring first
            size_t n = ringFill_, first = (ringPos_ + ring_.size() - n) % ring_.size();
            size_t part = std::min(n, ring_.size() - first);
            a.rec->push(&ring_[first], part);
            if (n > part) { a.rec->push(&ring_[0], n - part); }
            a.ev.signalId = s.id;
            a.ev.freqHz = s.freqHz;
            a.ev.bandwidthHz = s.bandwidthHz;
            a.ev.label = s.cls.label;
            a.ev.confidence = s.cls.confidence;
            a.ev.started = wall;
            a.ev.file = path;
            a.ev.active = true;
            a.lastSeen = nowSec;
            status_ = "Recording " + s.cls.label;
            active_.push_back(std::move(a));
        }

        void finish(Active& a) {
            a.ev.seconds = a.rec->seconds();
            a.rec->close();
            folderBytes_ += (double)a.rec->bytes();
            a.ev.active = false;
            appendLog(a.ev);
            done_.push_back(a.ev);
            if (done_.size() > 200) { done_.erase(done_.begin()); }
            status_ = "Saved " + a.ev.label;
        }

        void stopAll() {
            for (auto& a : active_) { finish(a); }
            active_.clear();
        }

        // After a stop the samples in the pre-roll are old: start afresh with the next block
        void forgetStream() {
            ring_.clear();
            ringPos_ = ringFill_ = 0;
            fs_ = 0.0;
            centre_ = 0.0;
        }

        double activeBytes() const {
            double b = 0.0;
            for (const auto& a : active_) { b += (double)a.rec->bytes(); }
            return b;
        }

        void appendLog(const RecEvent& e) {
            if (cfg_.folder.empty()) { return; }
            std::string path = cfg_.folder + "/autorecord_log.csv";
            std::error_code ec;
            bool fresh = !std::filesystem::exists(path, ec);
            FILE* f = fopen(path.c_str(), "a");
            if (!f) { return; }
            if (fresh) { fprintf(f, "start_utc,seconds,frequency_hz,bandwidth_hz,type,confidence,file\n"); }
            std::tm t{};
#ifdef _WIN32
            gmtime_s(&t, &e.started);
#else
            gmtime_r(&e.started, &t);
#endif
            char ts[32];
            strftime(ts, sizeof(ts), "%Y-%m-%dT%H:%M:%SZ", &t);
            std::string file = std::filesystem::path(e.file).filename().string();
            fprintf(f, "%s,%.1f,%.0f,%.0f,\"%s\",%.2f,%s\n", ts, e.seconds, e.freqHz, e.bandwidthHz, e.label.c_str(), e.confidence,
                    file.c_str());
            fclose(f);
        }

        std::mutex mtx_;
        AutoRecConfig cfg_;
        double fs_ = 0.0, centre_ = 0.0;
        std::vector<cf> ring_;
        size_t ringPos_ = 0, ringFill_ = 0;
        std::vector<Active> active_;
        std::vector<RecEvent> done_;
        std::string status_;
        double folderBytes_ = 0.0;   // finished recordings and other files in the folder
        double lastScan_ = -1e9;
        static constexpr double RESCAN_SEC = 60.0;
    };

}
