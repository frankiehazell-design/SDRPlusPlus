#include "lora.h"
#include "ft8.h"

namespace util {
    namespace lora {
        static cf chirp(int n, int N, int shift) {
            // Up-chirp from -BW/2 to +BW/2 over N samples, started 'shift' chips in
            double m = (double)((n + shift) % N);
            return std::polar(1.0f, (float)(PI * (m * m / N - m)));
        }

        std::vector<cf> packet(int sf, int syncWord, const std::vector<int>& data, int preamble) {
            int N = 1 << sf;
            std::vector<cf> out;
            auto sym = [&](int s, bool down) {
                for (int n = 0; n < N; n++) { out.push_back(down ? std::conj(chirp(n, N, 0)) : chirp(n, N, s)); }
            };
            for (int i = 0; i < preamble; i++) { sym(0, false); }
            sym(((syncWord >> 4) & 15) * 8, false);
            sym((syncWord & 15) * 8, false);
            sym(0, true);
            sym(0, true);
            for (int n = 0; n < N / 4; n++) { out.push_back(std::conj(chirp(n, N, 0))); }
            for (int s : data) { sym(s & (N - 1), false); }
            return out;
        }

        std::string networkName(int sw) {
            if (sw == 0x34) { return "LoRaWAN"; }
            if (sw == 0x2B) { return "Meshtastic"; }
            if (sw == 0x12) { return "private LoRa network"; }
            return fmt("LoRa (sync word 0x%02X)", sw);
        }

        std::string meshtasticPreset(int sf, double bw) {
            int k = (int)std::lround(bw / 1000.0);
            if (k == 500 && sf == 7) { return "ShortTurbo"; }
            if (k == 250) {
                switch (sf) {
                case 7: return "ShortFast";
                case 8: return "ShortSlow";
                case 9: return "MediumFast";
                case 10: return "MediumSlow";
                case 11: return "LongFast";
                }
            }
            if (k == 125 && sf == 11) { return "LongModerate"; }
            if (k == 125 && sf == 12) { return "LongSlow"; }
            return "";
        }
    }

    using namespace lora;

    LoraMode::LoraMode(double bw) : bw(bw) {
        ring.assign((size_t)RING, cf(0, 0));
        for (int sf = 7; sf <= 12; sf++) {
            Det d;
            d.sf = sf;
            d.N = 1 << sf;
            for (int n = 0; n < d.N; n++) {
                cf c = lora::chirp(n, d.N, 0);
                d.up.push_back(std::conj(c));   // multiply to dechirp an up-chirp
                d.dn.push_back(c);              // ... a down-chirp
            }
            dets.push_back(d);
        }
        reset();
    }

    void LoraMode::reset() {
        total = 0;
        for (auto& d : dets) {
            d.state = 0;
            d.run = 0;
            d.lastBin = -1;
        }
    }

    void LoraMode::dechirp(const Det& d, int64_t start, bool down, int& bin, double& ratio) {
        buf.resize((size_t)d.N);
        const auto& ref = down ? d.dn : d.up;
        for (int n = 0; n < d.N; n++) { buf[(size_t)n] = at(start + n) * ref[(size_t)n]; }
        fft(buf);
        double best = 0, sum = 0;
        bin = 0;
        for (int k = 0; k < d.N; k++) {
            double p = std::norm(buf[(size_t)k]);
            sum += p;
            if (p > best) {
                best = p;
                bin = k;
            }
        }
        ratio = best / ((sum - best) / (d.N - 1) + 1e-30);
    }

    static int wrapBin(int b, int N) { return ((b % N) + N) % N; }
    static bool nearBin(int a, int b, int N) {
        int d = wrapBin(a - b, N);
        return d <= 1 || d >= N - 1;
    }

    void LoraMode::process(const cf* iq, int n) {
        for (int i = 0; i < n; i++) {
            ring[(size_t)(total & (RING - 1))] = iq[i];
            total++;
            for (auto& d : dets) {
                if (d.state == 2) {
                    if (total >= d.nextSym + d.N) { block(d); }
                }
                else if (total % d.N == 0) { block(d); }
            }
        }
    }

    void LoraMode::block(Det& d) {
        const double TH = 8.0 + 0.5 * d.sf;   // noise peaks reach about ln(N) times the mean
        int N = d.N;
        if (d.state == 2) {
            int b;
            double r;
            dechirp(d, d.nextSym, false, b, r);
            d.nextSym += N;
            if (r > 1.3 * std::log((double)N) + 4.0) {   // noise peaks stay near ln(N) times the mean
                d.dataSyms++;
                d.weak = 0;
            }
            else if (++d.weak >= 2 || d.dataSyms > 1000) { finish(d); }
            return;
        }
        int64_t start = total - N;
        int bu, bd;
        double ru, rd;
        dechirp(d, start, false, bu, ru);
        if (d.state == 0) {
            if (ru > TH && d.lastBin >= 0 && nearBin(bu, d.lastBin, N)) { d.run++; }
            else { d.run = ru > TH ? 1 : 0; }
            d.lastBin = ru > TH ? bu : -1;
            if (d.run >= 4) {
                d.state = 1;
                d.preBin = bu;
                d.preCount = d.run;
                d.misses = 0;
            }
            return;
        }
        // Preamble: wait for the SFD's down-chirps (the sync-word blocks in between match neither)
        if (d.state == 1 && ru > TH && nearBin(bu, d.preBin, N)) {
            d.preCount++;
            d.misses = 0;
            return;
        }
        if (d.state == 3) {
            // One block after the first down-chirp: the SFD's aligned block is now complete in the buffer
            analyse(d, d.downStart, d.downBin, TH);
            return;
        }
        dechirp(d, start, true, bd, rd);
        if (!(rd > TH && rd > ru)) {
            if (++d.misses > 3) {
                d.state = 0;
                d.run = 0;
            }
            return;
        }
        d.state = 3;
        d.downStart = start;
        d.downBin = bd;
    }

    void LoraMode::analyse(Det& d, int64_t start, int bd, double TH) {
        int N = d.N;
        // Up-chirp bin = tau + cfo, down-chirp bin = cfo - tau (tau: how far into a symbol the blocks start).
        // That leaves tau or tau + N/2. Repeated identical chirps look clean at either, so try both and keep the
        // one whose SFD and two sync-word symbols come out as clean single tones.
        int twoTau = wrapBin(d.preBin - bd, N);
        double bestScore = -1, cfo = 0, bestR = 0;
        int64_t sfd = -1;
        int nib[2] = { 0, 0 };
        for (int k = 0; k < 2; k++) {
            int tau = (twoTau / 2 + k * N / 2) % N;
            int64_t gridStart = start - tau;
            double c = wrapBin(d.preBin - tau, N);
            if (c > N / 2) { c -= N; }
            // The first aligned block holding a whole down-chirp is the SFD; look back a few symbols for it
            int64_t found = -1;
            double rs = 0;
            for (int j = -2; j <= 2; j++) {
                int64_t p = gridStart + (int64_t)j * N;
                if (p + N > total) { break; }
                int b1, b2;
                double r1, r2;
                dechirp(d, p, true, b1, r1);
                dechirp(d, p, false, b2, r2);
                if (r1 > TH && r1 > r2) {
                    found = p;
                    rs = r1;
                    break;
                }
            }
            if (found < 0 || total - found > RING / 2) { continue; }
            int nb[2];
            double score = rs;
            for (int j = 0; j < 2; j++) {
                int b;
                double r;
                dechirp(d, found - (2 - j) * N, false, b, r);
                score += r;
                int v = wrapBin((int)std::lround(b - c), N);
                nb[j] = (int)std::lround(v / 8.0) & 15;
            }
            if (score > bestScore) {
                bestScore = score;
                sfd = found;
                cfo = c;
                nib[0] = nb[0];
                nib[1] = nb[1];
                int b;
                dechirp(d, found - 3 * N, false, b, bestR);   // the last preamble symbol, aligned
            }
        }
        if (sfd < 0) {
            d.state = 0;
            d.run = 0;
            return;
        }
        d.syncWord = nib[0] << 4 | nib[1];
        // SNR from the cleanest preamble block (peak against the rest of the band)
        d.snr = 10 * std::log10(std::max(bestR / N, 1e-6));
        d.cfoBins = cfo;
        d.state = 2;
        d.nextSym = sfd + 2 * N + N / 4;
        d.dataSyms = 0;
        d.weak = 0;
    }

    void LoraMode::finish(Det& d) {
        d.state = 0;
        d.run = 0;
        d.lastBin = -1;
        if (d.dataSyms < 8) { return; }   // an explicit header alone is 8 symbols
        packets++;
        double symT = d.N / bw;
        double air = (d.preCount + 4.25 + d.dataSyms) * symT;
        std::string net = networkName(d.syncWord);
        std::string preset = d.syncWord == 0x2B ? meshtasticPreset(d.sf, bw) : "";
        last = fmt("%s, SF%d", net.c_str(), d.sf);
        emit("LoRa", net + (preset.empty() ? "" : " (" + preset + ")"),
             fmt("SF%d, %.0f kHz, sync word 0x%02X, %d data symbols, %.0f ms on air, %+.1f kHz offset, %.0f dB", d.sf, bw / 1000.0, d.syncWord, d.dataSyms,
                 air * 1000.0, d.cfoBins * bw / d.N / 1000.0, d.snr));
    }

    std::string LoraMode::status() { return packets ? fmt("%d packets; last %s", packets, last.c_str()) : "Listening for LoRa preambles"; }
}
