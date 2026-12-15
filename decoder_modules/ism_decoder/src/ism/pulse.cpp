#include "pulse.h"
#include <algorithm>
#include <cmath>

namespace ism {
    static const double PI = 3.14159265358979323846;

    void OokDetector::reset() {
        noise = 1e-6;
        inPacket = high = false;
        n = edge = 0;
        pkt = Packet();
        phaseAcc = 0;
        phaseN = 0;
    }

    double OokDetector::noiseDb() const { return 10 * std::log10(noise + 1e-20); }

    void OokDetector::finish() {
        if (pkt.pulses.size() >= 8 && onPacket) {
            pkt.rssiDb = 10 * std::log10(highLevel + 1e-20);
            pkt.snrDb = pkt.rssiDb - noiseDb();
            pkt.freqOffsetHz = phaseN ? std::arg(phaseAcc) * SAMPLE_RATE / (2 * PI) : 0;
            onPacket(pkt);
        }
        pkt = Packet();
        inPacket = false;
        phaseAcc = 0;
        phaseN = 0;
    }

    void OokDetector::process(const std::complex<float>* in, int count) {
        const double startRatio = std::pow(10.0, thresholdDb / 10.0);
        for (int i = 0; i < count; i++, n++) {
            float p = std::norm(in[i]);
            // 64 us moving average of the power: steady enough to threshold near the noise floor
            avgSum += p - avg[ai];
            avg[ai] = p;
            ai = (ai + 1) & 15;
            double a = std::max(avgSum, 0.0) / 16.0;

            // Learn the noise floor before looking for pulses
            if (n < 2000) {
                noise = (n == 0) ? a : noise + (a - noise) / (double)(n + 1);
                continue;
            }

            // Inside a packet both edges use half the pulse power: the moving average turns each edge into a linear ramp,
            // and only its midpoint is crossed at the same delay on rising and falling edges, keeping pulse widths true
            double mid = std::max(highLevel * 0.5, noise * 2.0);
            if (!high) {
                if (inPacket ? (a > mid * 1.1) : (a > noise * startRatio)) {
                    if (inPacket) { pkt.pulses.back().gapUs = (int)((n - edge) * US_PER_SAMPLE); }
                    else {
                        inPacket = true;
                        highLevel = a;
                    }
                    high = true;
                    edge = n;
                    curPulse = 0;
                }
                else {
                    if (!inPacket) { noise += (a - noise) * 0.0005; }
                    else if ((n - edge) * US_PER_SAMPLE > endGapUs) {
                        pkt.pulses.back().gapUs = endGapUs;
                        finish();
                    }
                }
            }
            else {
                highLevel += (a - highLevel) * 0.05;
                // Frequency offset from the carrier phase during the pulse
                if (a > highLevel * 0.5) {
                    phaseAcc += in[i] * std::conj(lastIq);
                    phaseN++;
                }
                curPulse++;
                if (a < mid / 1.1) {
                    pkt.pulses.push_back({ (int)((n - edge) * US_PER_SAMPLE), 0 });
                    high = false;
                    edge = n;
                    if (pkt.pulses.size() > 4000) {
                        pkt.pulses.back().gapUs = endGapUs;
                        finish();
                    }
                }
                else if ((n - edge) * US_PER_SAMPLE > 100000) {
                    // A steady carrier, not a pulse: treat it as the new floor
                    noise = a;
                    high = false;
                    pkt = Packet();
                    inPacket = false;
                }
            }
            lastIq = in[i];
        }
    }

    const char* codingName(Coding c) {
        switch (c) {
        case Coding::PWM: return "PWM";
        case Coding::PPM: return "PPM";
        case Coding::Manchester: return "Manchester";
        case Coding::FSK: return "FSK";
        default: return "unknown";
        }
    }

    std::string Bits::hex() const {
        static const char* H = "0123456789abcdef";
        std::string s;
        for (size_t i = 0; i < b.size(); i += 4) {
            int v = 0;
            for (size_t k = 0; k < 4; k++) { v = (v << 1) | ((i + k < b.size()) ? b[i + k] : 0); }
            s += H[v];
        }
        return s;
    }

    uint32_t Bits::get(int at, int n) const {
        uint32_t v = 0;
        for (int k = 0; k < n; k++) { v = (v << 1) | ((at + k < (int)b.size()) ? b[at + k] : 0); }
        return v;
    }

    struct Cluster {
        double mean;
        int count;
    };

    static std::vector<Cluster> clusters(std::vector<int> v) {
        std::vector<Cluster> out;
        if (v.empty()) { return out; }
        std::sort(v.begin(), v.end());
        double sum = v[0];
        int cnt = 1;
        for (size_t i = 1; i < v.size(); i++) {
            double m = sum / cnt;
            if (v[i] > m * 1.35 + 40) {
                out.push_back({ m, cnt });
                sum = 0;
                cnt = 0;
            }
            sum += v[i];
            cnt++;
        }
        out.push_back({ sum / cnt, cnt });
        // Drop rare widths (glitches, sync pulses)
        int total = (int)v.size();
        std::vector<Cluster> keep;
        for (const auto& c : out) {
            if (c.count >= 2 && c.count * 20 >= total) { keep.push_back(c); }
        }
        return keep;
    }

    static bool near(double a, double b, double tol) { return a > b * (1 - tol) && a < b * (1 + tol); }

    Analysis analyse(const Packet& p) {
        Analysis a;
        std::vector<int> pw, gw;
        for (size_t i = 0; i < p.pulses.size(); i++) {
            pw.push_back(p.pulses[i].pulseUs);
            if (i + 1 < p.pulses.size()) { gw.push_back(p.pulses[i].gapUs); }
        }
        auto P = clusters(pw), G = clusters(gw);
        if (P.empty() || G.empty()) { return a; }
        a.shortUs = (int)P[0].mean;
        a.longUs = P.size() > 1 ? (int)P[1].mean : 0;
        a.gapShortUs = (int)G[0].mean;
        a.gapLongUs = G.size() > 1 ? (int)G[1].mean : 0;
        auto closeRow = [&](Bits& row) {
            if (row.b.size() >= 4) { a.rows.push_back(row); }
            row.b.clear();
        };

        // Manchester: every width is T or 2T, for both pulses and gaps
        double T = (P[0].mean + G[0].mean) / 2;
        bool manchester = near(P[0].mean, G[0].mean, 0.35) && P.size() <= 2 && (P.size() > 1 || G.size() > 1);
        if (manchester && P.size() > 1) { manchester = near(P[1].mean, 2 * T, 0.25); }
        if (manchester && G.size() > 1) { manchester = near(G[1].mean, 2 * T, 0.25) || G[1].mean > 3 * T; }
        if (manchester) {
            a.coding = Coding::Manchester;
            std::vector<std::vector<uint8_t>> halves(1);
            for (const auto& q : p.pulses) {
                int k = std::clamp((int)std::lround(q.pulseUs / T), 1, 2);
                for (int j = 0; j < k; j++) { halves.back().push_back(1); }
                int g = (int)std::lround(q.gapUs / T);
                if (g > 2) {
                    halves.back().push_back(0);   // the low half of a final 1 lies inside the gap
                    halves.emplace_back();        // a long gap ends the row
                }
                else {
                    for (int j = 0; j < std::max(g, 1); j++) { halves.back().push_back(0); }
                }
            }
            for (auto& h : halves) {
                // The first half-bit may be hidden in the silence before the packet: try both alignments
                Bits best;
                for (int lead = 0; lead < 2; lead++) {
                    std::vector<uint8_t> s = h;
                    if (lead) { s.insert(s.begin(), 0); }
                    Bits r;
                    for (size_t i = 0; i + 1 < s.size(); i += 2) {
                        if (s[i] == 1 && s[i + 1] == 0) { r.b.push_back(1); }
                        else if (s[i] == 0 && s[i + 1] == 1) { r.b.push_back(0); }
                        else { break; }
                    }
                    if (r.b.size() > best.b.size()) { best = r; }
                }
                closeRow(best);
            }
            return a;
        }

        Bits row;
        if (P.size() >= 2) {
            // PWM: a long pulse is a 1, a short pulse a 0; a gap much longer than a bit period ends the row
            a.coding = Coding::PWM;
            double thr = (P[0].mean + P[1].mean) / 2, brk = 2.0 * (P[0].mean + P[1].mean);
            for (const auto& q : p.pulses) {
                row.b.push_back(q.pulseUs > thr ? 1 : 0);
                if (q.gapUs > brk) { closeRow(row); }
            }
            closeRow(row);
            return a;
        }
        if (G.size() >= 2) {
            // PPM: the gap after each pulse carries the bit; a gap well beyond the long one is a row sync
            a.coding = Coding::PPM;
            double thr = (G[0].mean + G[1].mean) / 2, brk = G[1].mean * 1.5;
            for (const auto& q : p.pulses) {
                if (q.gapUs > brk) { closeRow(row); }
                else { row.b.push_back(q.gapUs > thr ? 1 : 0); }
            }
            closeRow(row);
        }
        return a;
    }
}
