#include "fsk.h"
#include "tpms.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ism {
    static const double PI = 3.14159265358979323846;

    void FskDetector::reset() {
        noise = 1e-6;
        learned = false;
        inBurst = false;
        n = 0;
        quiet = 0;
        for (auto& a : avg) { a = 0; }
        avgSum = 0;
        ai = 0;
        freq.clear();
        learnBuf.clear();
    }

    void FskDetector::process(const std::complex<float>* in, int count) {
        const double hzPerRad = SAMPLE_RATE / (2.0 * PI);
        for (int i = 0; i < count; i++) {
            std::complex<float> x = in[i];
            float p = std::norm(x);
            avgSum += p - avg[ai];
            avg[ai] = p;
            ai = (ai + 1) & 15;
            double a = std::max(avgSum / 16.0, 1e-12);
            float f = (float)(std::arg(x * std::conj(last)) * hzPerRad);
            last = x;
            n++;
            if (!learned) {
                // The first 8 ms set the noise floor: the median of the 64 us averages (robust to a signal at the start)
                if (n % 16 == 0) { learnBuf.push_back(a); }
                if (n >= 2000) {
                    std::sort(learnBuf.begin(), learnBuf.end());
                    noise = learnBuf[learnBuf.size() / 2];
                    learnBuf.clear();
                    learned = true;
                }
                continue;
            }
            double on = noise * std::pow(10.0, thresholdDb / 10.0);
            if (!inBurst) {
                if (a > on) {
                    inBurst = true;
                    quiet = 0;
                    freq.clear();
                    sigSum = 0;
                }
                else {
                    noise += (a - noise) * 0.0005;
                    continue;
                }
            }
            freq.push_back(f);
            sigSum += a;
            if (a < on / 1.25) { quiet++; }
            else { quiet = 0; }
            // 200 us below the threshold ends the burst; 150 ms is longer than any sensor message
            if (quiet > 50 || freq.size() > 37500) { finish(); }
        }
    }

    void FskDetector::finish() {
        inBurst = false;
        size_t len = freq.size() - (size_t)std::min<int>(quiet, (int)freq.size());
        double level = sigSum / std::max<size_t>(freq.size(), 1);
        freq.resize(len);
        if (len < 500) { return; }   // under 2 ms
        FskBurst b;
        if (!sliceFsk(freq, b)) { return; }
        b.rssiDb = 10.0 * std::log10(level);
        b.snrDb = 10.0 * std::log10(level / noise);
        b.endSample = n;
        if (onBurst) { onBurst(b); }
    }

    bool sliceFsk(const std::vector<float>& raw, FskBurst& out) {
        // Light smoothing (20 us) and trimming of the ramp at each end: 64 us at the start, but only 24 us at the end,
        // where some sensors (Kia TPMS) put the last bits of their CRC
        const int M = 5, trim = 16, trimEnd = 6;
        if ((int)raw.size() < trim + trimEnd + 100) { return false; }
        std::vector<float> f;
        double s = 0;
        for (size_t i = 0; i < raw.size(); i++) {
            s += raw[i];
            if (i >= (size_t)M) { s -= raw[i - M]; }
            if (i >= (size_t)M - 1) { f.push_back((float)(s / M)); }
        }
        f = std::vector<float>(f.begin() + trim, f.end() - trimEnd);
        std::vector<float> sorted = f;
        std::sort(sorted.begin(), sorted.end());
        double lo = sorted[sorted.size() / 10], hi = sorted[sorted.size() * 9 / 10];
        double dev = (hi - lo) / 2.0;
        if (dev < 4000.0) { return false; }   // a carrier, not 2-FSK
        double mid = (hi + lo) / 2.0;

        // Run lengths of the sliced signal
        std::vector<int> runs;
        std::vector<uint8_t> vals;
        int cur = f[0] > mid, len = 0;
        for (float v : f) {
            int b = v > mid;
            if (b == cur) { len++; }
            else {
                runs.push_back(len);
                vals.push_back((uint8_t)cur);
                cur = b;
                len = 1;
            }
        }
        runs.push_back(len);
        vals.push_back((uint8_t)cur);
        if (runs.size() < 16) { return false; }

        // Bit period: the shortest run length that is common (at least 8 runs within +-25%)
        std::vector<int> rs = runs;
        std::sort(rs.begin(), rs.end());
        double T = 0;
        for (size_t i = 0; i < rs.size(); i++) {
            if (rs[i] < 4) { continue; }   // glitches
            int lo2 = rs[i], cnt = 0;
            double sum = 0;
            for (size_t k = i; k < rs.size() && rs[k] <= lo2 * 1.5; k++) {
                cnt++;
                sum += rs[k];
            }
            if (cnt >= 8) {
                T = sum / cnt;
                break;
            }
        }
        if (T < 4) { return false; }

        // Runs to bits; a run shorter than half a bit is a glitch and joins its neighbour
        out.bits.clear();
        for (size_t i = 0; i < runs.size(); i++) {
            int nb = (int)std::lround(runs[i] / T);
            if (nb == 0) { continue; }
            nb = std::min(nb, 64);
            for (int k = 0; k < nb; k++) { out.bits.push_back(vals[i]); }
        }
        out.bitUs = (int)std::lround(T * US_PER_SAMPLE);
        out.freqOffsetHz = mid;
        out.deviationHz = dev;
        return out.bits.size() >= 24;
    }

    // ---- integrity checks ----
    uint8_t crc8(const uint8_t* b, int n, uint8_t poly, uint8_t init) {
        uint8_t c = init;
        for (int i = 0; i < n; i++) {
            c ^= b[i];
            for (int k = 0; k < 8; k++) { c = (c & 0x80) ? (uint8_t)((c << 1) ^ poly) : (uint8_t)(c << 1); }
        }
        return c;
    }

    uint16_t lfsrDigest16(const uint8_t* msg, int bytes, uint16_t gen, uint16_t key) {
        uint16_t sum = 0;
        for (int k = 0; k < bytes; k++) {
            for (int i = 7; i >= 0; i--) {
                if ((msg[k] >> i) & 1) { sum ^= key; }
                key = (key & 1) ? (uint16_t)((key >> 1) ^ gen) : (uint16_t)(key >> 1);
            }
        }
        return sum;
    }

    // Bytes after each occurrence of the 2DD4 sync word that follows at least 8 bits of 1010 preamble
    static std::vector<std::vector<uint8_t>> framesAfterSync(const std::vector<uint8_t>& bits, int maxBytes) {
        std::vector<std::vector<uint8_t>> out;
        const uint16_t SYNC = 0x2DD4;
        uint32_t sh = 0;
        for (size_t i = 0; i < bits.size(); i++) {
            sh = (sh << 1) | bits[i];
            if (i < 23 || (sh & 0xFFFF) != SYNC) { continue; }
            uint8_t pre = (uint8_t)(sh >> 16);
            if (pre != 0xAA && pre != 0x55) { continue; }
            std::vector<uint8_t> bytes;
            for (size_t p = i + 1; p + 8 <= bits.size() && (int)bytes.size() < maxBytes; p += 8) {
                uint8_t v = 0;
                for (int k = 0; k < 8; k++) { v = (uint8_t)((v << 1) | bits[p + k]); }
                bytes.push_back(v);
            }
            out.push_back(bytes);
        }
        return out;
    }

    static int bcd(uint8_t v) { return (v >> 4) * 10 + (v & 0xF); }
    static bool bcdOk(uint8_t v) { return (v >> 4) <= 9 && (v & 0xF) <= 9; }

    static bool wh31e(const std::vector<uint8_t>& b, Reading& r) {
        if (b.size() < 7) { return false; }
        if (b[0] != 0x30 && b[0] != 0x37) { return false; }
        if (crc8(b.data(), 6, 0x31, 0) != 0) { return false; }
        uint8_t sum = 0;
        for (int i = 0; i < 6; i++) { sum += b[i]; }
        if (sum != b[6]) { return false; }
        r.model = b[0] == 0x30 ? "FineOffset-WH31E" : "FineOffset-WH31B";
        char id[8];
        snprintf(id, sizeof(id), "%02X", b[1]);
        r.id = id;
        r.channel = ((b[2] >> 4) & 7) + 1;
        r.hasBattery = true;
        r.batteryOk = !(b[2] & 0x04);
        r.hasTemp = true;
        r.tempC = ((((b[2] & 3) << 8) | b[3]) - 400) * 0.1;
        r.hasHumidity = true;
        r.humidity = b[4];
        return r.humidity <= 100;
    }

    static bool tx29(const std::vector<uint8_t>& b, Reading& r) {
        if (b.size() < 5 || (b[0] >> 4) != 9) { return false; }
        if (crc8(b.data(), 4, 0x31, 0) != b[4]) { return false; }
        int d1 = b[1] & 0xF, d2 = b[2] >> 4, d3 = b[2] & 0xF;
        if (d1 > 9 || d2 > 9 || d3 > 9) { return false; }
        r.model = "LaCrosse-TX29IT";
        char id[8];
        snprintf(id, sizeof(id), "%d", ((b[0] & 0xF) << 2) | (b[1] >> 6));
        r.id = id;
        r.hasTemp = true;
        r.tempC = (d1 * 100 + d2 * 10 + d3) / 10.0 - 40.0;
        int hum = b[3] & 0x7F;
        if (hum != 106) {   // 106: no humidity sensor (TX29)
            if (hum > 100) { return false; }
            r.hasHumidity = true;
            r.humidity = hum;
        }
        r.hasBattery = true;
        r.batteryOk = !(b[3] & 0x80);
        if (b[1] & 0x20) { r.extra = "new battery"; }
        return true;
    }

    static bool bresser5(const std::vector<uint8_t>& m, Reading& r) {
        if (m.size() < 26) { return false; }
        for (int c = 0; c < 13; c++) {
            if ((m[c] ^ m[c + 13]) != 0xFF) { return false; }
        }
        if ((m[20] & 0xF) > 9 || (m[22] & 0xF) > 9) { return false; }
        r.model = "Bresser-5in1";
        char id[8];
        snprintf(id, sizeof(id), "%d", m[14]);
        r.id = id;
        r.hasTemp = true;
        double t = ((m[20] & 0xF) + (m[20] >> 4) * 10 + (m[21] & 0xF) * 100) * 0.1;
        if (m[25] & 0xF) { t = -t; }
        r.tempC = t;
        r.hasHumidity = true;
        r.humidity = bcd(m[22]);
        r.hasBattery = true;
        r.batteryOk = !(m[25] & 0x80);
        double gust = (((m[17] & 0xF) << 8) + m[16]) * 0.1;
        double wavg = ((m[18] & 0xF) + (m[18] >> 4) * 10 + (m[19] & 0xF) * 100) * 0.1;
        double dir = (m[17] >> 4) * 22.5;
        double rain = ((m[23] & 0xF) + (m[23] >> 4) * 10 + (m[24] & 0xF) * 100 + (m[24] >> 4) * 1000) * 0.1;
        char ex[96];
        snprintf(ex, sizeof(ex), "wind %.1f m/s (gust %.1f) from %.0f deg, rain %.1f mm", wavg, gust, dir, rain);
        r.extra = ex;
        return r.humidity <= 100;
    }

    static bool bresser6(const std::vector<uint8_t>& m, Reading& r) {
        if (m.size() < 18) { return false; }
        uint16_t dig = lfsrDigest16(m.data() + 2, 15, 0x8810, 0x5412);
        if (dig != (uint16_t)((m[0] << 8) | m[1])) { return false; }
        unsigned sum = 0;
        for (int i = 2; i < 18; i++) { sum += m[i]; }
        if ((sum & 0xFF) != 0xFF) { return false; }
        uint32_t id = ((uint32_t)m[2] << 24) | ((uint32_t)m[3] << 16) | ((uint32_t)m[4] << 8) | m[5];
        int type = m[6] >> 4;
        static const char* types[5] = { "", "weather station", "thermo-hygro", "pool", "soil" };
        r.model = "Bresser-6in1";
        char ids[12];
        snprintf(ids, sizeof(ids), "%08X", id);
        r.id = ids;
        r.channel = m[6] & 7;
        if (bcdOk(m[12]) && (m[13] >> 4) <= 9 && bcdOk(m[14]) && !(m[16] & 1)) {
            int raw = (m[12] >> 4) * 100 + (m[12] & 0xF) * 10 + (m[13] >> 4);
            if (m[13] & 0x08) { raw -= 1000; }
            r.hasTemp = true;
            r.tempC = raw * 0.1;
            r.hasHumidity = true;
            r.humidity = bcd(m[14]);
            r.hasBattery = true;
            r.batteryOk = (m[13] >> 1) & 1;
        }
        if (type >= 1 && type <= 4) { r.extra = types[type]; }
        return true;
    }

    std::vector<Reading> decodeFskDevices(const FskBurst& burst) {
        std::vector<Reading> out;
        for (int pol = 0; pol < 2 && out.empty(); pol++) {
            std::vector<uint8_t> bits = burst.bits;
            if (pol) {
                for (auto& b : bits) { b ^= 1; }
            }
            for (const auto& f : framesAfterSync(bits, 26)) {
                Reading r;
                if (wh31e(f, r) || tx29(f, (r = Reading(), r)) || bresser5(f, (r = Reading(), r)) || bresser6(f, (r = Reading(), r))) {
                    out.push_back(r);
                    break;   // one message per burst
                }
            }
        }
        if (out.empty()) { out = decodeTpms(burst); }
        return out;
    }
}
