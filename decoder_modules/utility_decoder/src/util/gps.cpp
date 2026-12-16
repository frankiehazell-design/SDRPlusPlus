#include "gps.h"
#include "ft8.h"
#include <algorithm>

namespace util {
    namespace gps {
        std::vector<int> caCode(int prn) {
            // G2 output taps for each satellite (IS-GPS-200 table 3-Ia)
            static const int taps[32][2] = { { 2, 6 }, { 3, 7 }, { 4, 8 }, { 5, 9 }, { 1, 9 }, { 2, 10 }, { 1, 8 }, { 2, 9 }, { 3, 10 }, { 2, 3 }, { 3, 4 },
                                             { 5, 6 }, { 6, 7 }, { 7, 8 }, { 8, 9 }, { 9, 10 }, { 1, 4 }, { 2, 5 }, { 3, 6 }, { 4, 7 }, { 5, 8 }, { 6, 9 },
                                             { 1, 3 }, { 4, 6 }, { 5, 7 }, { 6, 8 }, { 7, 9 }, { 8, 10 }, { 1, 6 }, { 2, 7 }, { 3, 8 }, { 4, 9 } };
            int g1[11], g2[11];
            for (int i = 1; i <= 10; i++) { g1[i] = g2[i] = 1; }
            std::vector<int> c(1023);
            for (int k = 0; k < 1023; k++) {
                c[k] = g1[10] ^ g2[taps[prn - 1][0]] ^ g2[taps[prn - 1][1]];
                int f1 = g1[3] ^ g1[10];
                int f2 = g2[2] ^ g2[3] ^ g2[6] ^ g2[8] ^ g2[9] ^ g2[10];
                for (int i = 10; i > 1; i--) {
                    g1[i] = g1[i - 1];
                    g2[i] = g2[i - 1];
                }
                g1[1] = f1;
                g2[1] = f2;
            }
            return c;
        }
    }

    using namespace gps;

    GpsMode::GpsMode() {
        for (int prn = 1; prn <= 32; prn++) {
            auto c = caCode(prn);
            std::vector<cf> v(N);
            for (int n = 0; n < N; n++) { v[(size_t)n] = cf(c[(size_t)((int64_t)n * 1023 / N) % 1023] ? -1.0f : 1.0f, 0.0f); }
            // 2048 samples cover 1.0002 ms of code at 1.023 Mchip/s: close enough for a 1 ms correlation
            fft(v);
            for (auto& x : v) { x = std::conj(x); }
            codeFft.push_back(v);
        }
        reset();
    }

    void GpsMode::reset() {
        snap.clear();
        state = 0;
        unit = 0;
        found.clear();
    }

    void GpsMode::process(const cf* iq, int n) {
        for (int i = 0; i < n; i++) {
            if (state == 0) {
                snap.push_back(iq[i]);
                if ((int)snap.size() == N * MS) {
                    // FFT of each 1 ms block, as received and shifted down by 500 Hz
                    X.assign(MS * 2, std::vector<cf>(N));
                    for (int m = 0; m < MS; m++) {
                        for (int h = 0; h < 2; h++) {
                            auto& v = X[(size_t)(m * 2 + h)];
                            for (int k = 0; k < N; k++) {
                                int64_t t = (int64_t)m * N + k;
                                v[(size_t)k] = snap[(size_t)t] * std::polar(1.0f, (float)(-2 * PI * 500.0 * h * t / RATE));
                            }
                            fft(v);
                        }
                    }
                    state = 1;
                    unit = 0;
                    found.clear();
                }
            }
            else if (state == 2 && --waitLeft <= 0) {
                state = 0;
                snap.clear();
            }
        }
        // About 6 (satellite, Doppler) cells per call: the 832 cells of a search take a few hundred calls
        if (state == 1) { work(6); }
    }

    void GpsMode::finishNow() {
        while (state == 1) { work(1000); }
    }

    void GpsMode::work(int units) {
        const int cells = 2 * DOP + 0;   // per satellite: 13 whole-kHz shifts x 2 half-kHz offsets
        for (int u = 0; u < units && state == 1; u++, unit++) {
            int prn = unit / cells, cell = unit % cells;
            if (cell == 0) {
                acc.assign((size_t)N, 0.0f);
                bestPeak = 0;
                bestMean = 0;
            }
            int h = cell % 2, k = cell / 2 - DOP / 2;   // Doppler = k kHz + h * 500 Hz
            std::vector<float> sum((size_t)N, 0.0f);
            tmp.resize((size_t)N);
            for (int m = 0; m < MS; m++) {
                const auto& x = X[(size_t)(m * 2 + h)];
                const auto& c = codeFft[(size_t)prn];
                for (int j = 0; j < N; j++) { tmp[(size_t)j] = std::conj(x[(size_t)((j + k + N) % N)] * c[(size_t)j]); }
                fft(tmp);   // conj trick: |IFFT(Y)| = |FFT(conj Y)| / N
                for (int j = 0; j < N; j++) { sum[(size_t)j] += std::norm(tmp[(size_t)j]); }
            }
            double mean = 0;
            int arg = 0;
            for (int j = 0; j < N; j++) {
                mean += sum[(size_t)j];
                if (sum[(size_t)j] > sum[(size_t)arg]) { arg = j; }
            }
            mean /= N;
            if (sum[(size_t)arg] / mean > bestPeak / std::max(bestMean, 1e-30f) || bestPeak == 0) {
                bestPeak = sum[(size_t)arg];
                bestMean = (float)mean;
                bestDop = k * 1000 + h * 500;
                bestPhase = arg;
            }
            if (cell == cells - 1) {
                double ratio = bestPeak / bestMean;
                // Noise: the largest of 53,000 four-look averages rarely passes 5.5 times the mean
                if (ratio > 6.5) {
                    double snr = ratio - 1.0;   // signal against noise in one 1 ms correlation: C/N0 x 1 ms
                    found.push_back(Sat{ prn + 1, 10 * std::log10(std::max(snr, 1e-3)) + 30.0, (double)bestDop,
                                         std::fmod(bestPhase * 1023.0 / N, 1023.0) });
                }
            }
            if (unit + 1 >= 32 * cells) {
                report();
                state = 2;
                waitLeft = (int64_t)(RATE * 5.0);   // next snapshot in 5 s
            }
        }
    }

    void GpsMode::report() {
        scans++;
        std::sort(found.begin(), found.end(), [](const Sat& a, const Sat& b) { return a.cn0 > b.cn0; });
        lastResult = found;
        if (found.empty()) { return; }
        std::string s, d;
        for (auto& f : found) {
            s += fmt("%sG%02d", s.empty() ? "" : " ", f.prn);
            d += fmt("%sG%02d %.0f dB-Hz %+.1f kHz", d.empty() ? "" : "; ", f.prn, f.cn0, f.dopplerHz / 1000.0);
        }
        emit("GPS", fmt("%d satellite%s: ", (int)found.size(), found.size() == 1 ? "" : "s") + s, d);
    }

    std::string GpsMode::status() {
        if (state == 1) { return fmt("Searching: satellite %d of 32", unit / (2 * DOP) + 1); }
        if (scans == 0) { return "Taking a snapshot"; }
        return fmt("%d searches; last found %d satellite%s", scans, (int)lastResult.size(), lastResult.size() == 1 ? "" : "s");
    }
}
