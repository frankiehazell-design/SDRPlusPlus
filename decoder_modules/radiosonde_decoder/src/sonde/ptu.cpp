#include "ptu.h"
#include "rs41.h"
#include <cmath>
#include <cstring>

namespace sonde {
    void readStatusCal(const uint8_t* p, int len, Rs41Raw& r) {
        if (len < 40 || p[23] >= CAL_FRAGMENTS) { return; }
        r.hasCal = true;
        r.calIndex = p[23];
        memcpy(r.calFrag, p + 24, 16);
    }

    static uint32_t u24(const uint8_t* p) { return p[0] | (p[1] << 8) | ((uint32_t)p[2] << 16); }

    void readPtu(const uint8_t* p, int len, Rs41Raw& r) {
        if (len < 40) { return; }
        for (int i = 0; i < 12; i++) { r.meas[i] = u24(p + 3 * i); }
        r.pressureCorr = (int16_t)(p[38] | (p[39] << 8));
        r.hasPtu = true;
    }

    bool Rs41Calibration::add(int index, const uint8_t* frag) {
        if (index < 0 || index >= CAL_FRAGMENTS) { return false; }
        bool was = complete();
        memcpy(bytes + 16 * index, frag, 16);
        if (!have[index]) {
            have[index] = true;
            count++;
        }
        return !was && complete();
    }

    bool Rs41Calibration::complete() const {
        if (count < CAL_FRAGMENTS) { return false; }
        // CRC over fragments 0..49 after the two CRC bytes
        uint16_t crc = (uint16_t)(bytes[0] | (bytes[1] << 8));
        return crc16ccitt(bytes + 2, 50 * 16 - 2) == crc;
    }

    void Rs41Calibration::clear() {
        memset(bytes, 0, sizeof(bytes));
        memset(have, 0, sizeof(have));
        count = 0;
    }

    float Rs41Calibration::f32(int at) const {
        float v;
        memcpy(&v, bytes + at, 4);
        return v;
    }

    std::string Rs41Calibration::sondeType() const {
        if (!have[0x21]) { return ""; }
        std::string s;
        for (int i = 0; i < 8; i++) {
            char c = (char)bytes[0x21 * 16 + 8 + i];
            if (c < 32 || c > 126) { break; }
            s += c;
        }
        return s;
    }

    bool Rs41Calibration::hasPressureSensor() const {
        if (!have[0x21] || bytes[0x21F] != 'P') { return false; }
        for (int f = 0x25; f <= 0x2A; f++) {
            if (!have[f]) { return false; }
        }
        return true;
    }

    // Resistance from the counts of the sensor and two reference resistors, then the calibration polynomial
    static double tempFrom(double f, double f1, double f2, double rf1, double rf2, const float co[3], const float calT[3], bool& ok) {
        ok = false;
        if (f2 == f1 || rf2 == rf1) { return 0; }
        double g = (f2 - f1) / (rf2 - rf1);
        double rb = (f1 * rf2 - f2 * rf1) / (f2 - f1);
        double rc = f / g - rb;
        double r = rc * calT[0];
        double t = (co[0] + co[1] * r + co[2] * r * r + calT[1]) * (1.0 + calT[2]);
        ok = std::isfinite(t) && t > -120 && t < 80;
        return t;
    }

    double vaporSatP(double t) {
        return std::exp(-5800.2206 / t + 1.3914993 + 6.5459673 * std::log(t) - 4.8640239e-2 * t + 4.1764768e-5 * t * t - 1.4452093e-8 * t * t * t);
    }

    double pressureFromAltitude(double h) {
        double pb, tb, lb, hb;
        if (h > 32000) { pb = 8.6802; tb = 228.65; lb = 0.0028; hb = 32000; }
        else if (h > 20000) { pb = 54.7489; tb = 216.65; lb = 0.001; hb = 20000; }
        else if (h > 11000) { pb = 226.321; tb = 216.65; lb = 0; hb = 11000; }
        else { pb = 1013.25; tb = 288.15; lb = -0.0065; hb = 0; }
        const double gMR = 9.80665 * 0.0289644 / 8.31446;
        if (lb == 0) { return pb * std::exp(-gMR * (h - hb) / tb); }
        return pb * std::pow(1 + lb * (h - hb) / tb, -gMR / lb);
    }

    Ptu computePtu(const Rs41Calibration& cal, const Rs41Raw& raw, double altitudeM) {
        Ptu out;
        if (!cal.complete() || !raw.hasPtu) { return out; }
        double rf1 = cal.f32(61), rf2 = cal.f32(65);
        float co1[3], calT1[3], co2[3], calT2[3];
        for (int i = 0; i < 3; i++) {
            co1[i] = cal.f32(77 + 4 * i);
            calT1[i] = cal.f32(89 + 4 * i);
            co2[i] = cal.f32(293 + 4 * i);
            calT2[i] = cal.f32(305 + 4 * i);
        }
        const uint32_t* m = raw.meas;
        bool ok;
        out.tempC = tempFrom(m[0], m[1], m[2], rf1, rf2, co1, calT1, ok);
        if (!ok) { return out; }
        out.valid = true;
        bool okH;
        out.sensorTempC = tempFrom(m[6], m[7], m[8], rf1, rf2, co2, calT2, okH);
        if (!okH) { out.sensorTempC = out.tempC; }

        // Pressure: measured by the RS41-SGP, otherwise from the GPS altitude
        if (cal.hasPressureSensor() && m[10] != m[11] && m[10] != m[9]) {
            float calP[25] = {};
            const int idx[] = { 0, 4, 8, 12, 16, 20, 24, 1, 5, 9, 13, 2, 6, 10, 14, 3, 7, 11 };
            for (int k = 0; k < 18; k++) { calP[idx[k]] = cal.f32(606 + 4 * k); }
            double a0 = calP[24] / (((double)m[9] - m[10]) / ((double)m[11] - m[10]));
            double a1 = raw.pressureCorr * 0.01;
            double p = 0;
            for (int j = 0; j < 6; j++) {
                double s = 0;
                for (int k = 0; k < 4; k++) {
                    int i = 4 * j + k;
                    if (i < 25) { s += std::pow(a1, k) * calP[i]; }
                }
                p += std::pow(a0, j) * s;
            }
            if (p > 1 && p < 1100) {
                out.pressureHpa = p;
                out.pressureMeasured = true;
            }
        }
        if (out.pressureHpa < 0 && std::isfinite(altitudeM)) { out.pressureHpa = pressureFromAltitude(altitudeM); }

        // Relative humidity from the capacitive sensor, corrected for the sensor's own temperature
        if (m[5] != m[4]) {
            double fh = ((double)m[3] - m[4]) / ((double)m[5] - m[4]);
            double cf1 = cal.f32(69), cf2 = cal.f32(73), calH0 = cal.f32(117), calH1 = cal.f32(121);
            if (calH0 != 0) {
                double cap = cf1 + (cf2 - cf1) * fh;
                double cp = (cap / calH0 - 1.0) * calH1;
                double b[6];
                double x = (out.sensorTempC - 20.0) / 180.0;
                b[0] = 1;
                for (int k = 1; k < 6; k++) { b[k] = b[k - 1] * x; }
                if (out.pressureHpa > 0) {
                    double p = out.pressureHpa / 1000.0;
                    for (int j = 0; j < 3; j++) {
                        double hp = cal.f32(678 + 4 * j);
                        double bp = hp * (p / (1 + hp * p) - std::pow(cp, j) / (1 + hp));
                        double s = 0;
                        for (int k = 0; k < 4; k++) { s += cal.f32(698 + 4 * (4 * j + k)) * b[k]; }
                        cp -= bp * s;
                    }
                }
                double rh = 0;
                for (int j = 0; j < 7; j++) {
                    double s = 0;
                    for (int k = 0; k < 6; k++) { s += b[k] * cal.f32(125 + 4 * (6 * j + k)); }
                    rh += std::pow(cp, j) * s;
                }
                if (out.pressureHpa <= 0 && out.tempC < -40) { rh += (out.tempC + 40) / 12.0; }
                rh *= vaporSatP(out.sensorTempC + 273.15) / vaporSatP(out.tempC + 273.15);
                if (std::isfinite(rh)) { out.humidity = std::fmin(100.0, std::fmax(0.0, rh)); }
            }
        }
        return out;
    }
}
