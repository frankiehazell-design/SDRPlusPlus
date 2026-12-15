#include "rs41.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>

namespace sonde {
    const uint8_t RS41_MASK[64] = {
        0x96, 0x83, 0x3E, 0x51, 0xB1, 0x49, 0x08, 0x98, 0x32, 0x05, 0x59, 0x0E, 0xF9, 0x44, 0xC6, 0x26,
        0x21, 0x60, 0xC2, 0xEA, 0x79, 0x5D, 0x6D, 0xA1, 0x54, 0x69, 0x47, 0x0C, 0xDC, 0xE8, 0x5C, 0xF1,
        0xF7, 0x76, 0x82, 0x7F, 0x07, 0x99, 0xA2, 0x2C, 0x93, 0x7C, 0x30, 0x63, 0xF5, 0x10, 0x2E, 0x61,
        0xD0, 0xBC, 0xB4, 0xB6, 0x06, 0xAA, 0xF4, 0x23, 0x78, 0x6E, 0x3B, 0xAE, 0xBF, 0x7B, 0x4C, 0xC1,
    };
    const uint8_t RS41_HEADER_RAW[8] = { 0x10, 0xB6, 0xCA, 0x11, 0x22, 0x96, 0x12, 0xF8 };

    uint16_t crc16ccitt(const uint8_t* d, int len) {
        uint16_t crc = 0xFFFF;
        for (int i = 0; i < len; i++) {
            crc ^= (uint16_t)(d[i] << 8);
            for (int b = 0; b < 8; b++) { crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1); }
        }
        return crc;
    }

    // ---- GF(2^8) and Reed-Solomon ----
    namespace {
        const int NROOTS = 24;
        struct GF {
            uint8_t exp[512], log[256];
            GF() {
                int x = 1;
                for (int i = 0; i < 255; i++) {
                    exp[i] = (uint8_t)x;
                    log[x] = (uint8_t)i;
                    x <<= 1;
                    if (x & 0x100) { x ^= 0x11D; }
                }
                for (int i = 255; i < 512; i++) { exp[i] = exp[i - 255]; }
                log[0] = 0;
            }
            uint8_t mul(uint8_t a, uint8_t b) const { return (a && b) ? exp[log[a] + log[b]] : 0; }
            uint8_t div(uint8_t a, uint8_t b) const { return a ? exp[(log[a] + 255 - log[b]) % 255] : 0; }
            uint8_t pow(int e) const { return exp[((e % 255) + 255) % 255]; }
        };
        const GF gf;

        // Evaluate polynomial (coefficient i of x^i) at x
        uint8_t evalPoly(const uint8_t* p, int n, uint8_t x) {
            uint8_t r = 0;
            for (int i = n - 1; i >= 0; i--) { r = gf.mul(r, x) ^ p[i]; }
            return r;
        }
    }

    void rsEncode(uint8_t* cw) {
        // g(x) = prod (x - a^i), i = 0..23
        uint8_t g[NROOTS + 1] = { 1 };
        for (int i = 0; i < NROOTS; i++) {
            uint8_t root = gf.pow(i);
            for (int j = i + 1; j > 0; j--) { g[j] = g[j - 1] ^ gf.mul(g[j], root); }
            g[0] = gf.mul(g[0], root);
        }
        // parity = (m(x) * x^24) mod g(x); message in cw[24..254]
        uint8_t rem[NROOTS] = {};
        for (int i = 254; i >= NROOTS; i--) {
            uint8_t fb = cw[i] ^ rem[NROOTS - 1];
            for (int j = NROOTS - 1; j > 0; j--) { rem[j] = rem[j - 1] ^ gf.mul(fb, g[j]); }
            rem[0] = gf.mul(fb, g[0]);
        }
        for (int i = 0; i < NROOTS; i++) { cw[i] = rem[i]; }
    }

    int rsDecode(uint8_t* cw) {
        uint8_t S[NROOTS];
        bool allZero = true;
        for (int j = 0; j < NROOTS; j++) {
            S[j] = evalPoly(cw, 255, gf.pow(j));
            if (S[j]) { allZero = false; }
        }
        if (allZero) { return 0; }

        // Berlekamp-Massey: error locator Lambda
        uint8_t L[NROOTS + 1] = { 1 }, B[NROOTS + 1] = { 1 };
        int Ldeg = 0, m = 1;
        uint8_t b = 1;
        for (int n = 0; n < NROOTS; n++) {
            uint8_t d = S[n];
            for (int i = 1; i <= Ldeg; i++) { d ^= gf.mul(L[i], S[n - i]); }
            if (d == 0) {
                m++;
                continue;
            }
            uint8_t T[NROOTS + 1];
            memcpy(T, L, sizeof(T));
            uint8_t coef = gf.div(d, b);
            for (int i = 0; i + m <= NROOTS; i++) { L[i + m] ^= gf.mul(coef, B[i]); }
            if (2 * Ldeg <= n) {
                Ldeg = n + 1 - Ldeg;
                memcpy(B, T, sizeof(B));
                b = d;
                m = 1;
            }
            else { m++; }
        }
        if (Ldeg > NROOTS / 2) { return -1; }

        // Chien search: roots of Lambda are X^-1 where X = a^pos
        int pos[NROOTS];
        int nroots = 0;
        for (int p = 0; p < 255; p++) {
            if (evalPoly(L, Ldeg + 1, gf.pow(-p)) == 0) {
                if (nroots >= NROOTS) { return -1; }
                pos[nroots++] = p;
            }
        }
        if (nroots != Ldeg) { return -1; }

        // Forney (first root a^0): e = X * Omega(X^-1) / Lambda'(X^-1)
        uint8_t Om[NROOTS] = {};
        for (int i = 0; i < NROOTS; i++) {
            for (int j = 0; j <= i && j <= Ldeg; j++) { Om[i] ^= gf.mul(L[j], S[i - j]); }
        }
        for (int k = 0; k < nroots; k++) {
            uint8_t Xinv = gf.pow(-pos[k]);
            uint8_t num = evalPoly(Om, NROOTS, Xinv);
            uint8_t den = 0;
            for (int i = 1; i <= Ldeg; i += 2) { den ^= gf.mul(L[i], gf.pow(-pos[k] * (i - 1))); }
            if (den == 0) { return -1; }
            uint8_t e = gf.mul(gf.pow(pos[k]), gf.div(num, den));
            cw[pos[k]] ^= e;
        }
        return nroots;
    }

    static const int PARPOS = 8, MSGPOS = 56, MSGLEN = 132;

    int rs41Correct(std::vector<uint8_t>& frame) {
        if ((int)frame.size() < RS41_FRAME_STD) { return -1; }
        int total = 0;
        for (int c = 0; c < 2; c++) {
            uint8_t cw[255] = {};
            for (int i = 0; i < 24; i++) { cw[i] = frame[PARPOS + 24 * c + i]; }
            for (int i = 0; i < MSGLEN; i++) { cw[24 + i] = frame[MSGPOS + 2 * i + c]; }
            int r = rsDecode(cw);
            if (r < 0) { return -1; }
            // Errors in the shortened (always zero) part mean a miscorrection
            for (int i = 24 + MSGLEN; i < 255; i++) {
                if (cw[i]) { return -1; }
            }
            for (int i = 0; i < 24; i++) { frame[PARPOS + 24 * c + i] = cw[i]; }
            for (int i = 0; i < MSGLEN; i++) { frame[MSGPOS + 2 * i + c] = cw[24 + i]; }
            total += r;
        }
        return total;
    }

    void rs41AddParity(std::vector<uint8_t>& frame) {
        for (int c = 0; c < 2; c++) {
            uint8_t cw[255] = {};
            for (int i = 0; i < MSGLEN; i++) { cw[24 + i] = frame[MSGPOS + 2 * i + c]; }
            rsEncode(cw);
            for (int i = 0; i < 24; i++) { frame[PARPOS + 24 * c + i] = cw[i]; }
        }
    }

    static int32_t i32(const uint8_t* p) { return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24)); }
    static int16_t i16(const uint8_t* p) { return (int16_t)(p[0] | (p[1] << 8)); }
    static uint16_t u16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }

    void ecefToGeodetic(double x, double y, double z, double& lat, double& lon, double& alt) {
        const double a = 6378137.0, f = 1 / 298.257223563, e2 = f * (2 - f), b = a * (1 - f), ep2 = (a * a - b * b) / (b * b);
        double p = std::sqrt(x * x + y * y), th = std::atan2(z * a, p * b);
        double la = std::atan2(z + ep2 * b * std::pow(std::sin(th), 3), p - e2 * a * std::pow(std::cos(th), 3));
        double N = a / std::sqrt(1 - e2 * std::sin(la) * std::sin(la));
        alt = p / std::cos(la) - N;
        lat = la * 180 / 3.14159265358979323846;
        lon = std::atan2(y, x) * 180 / 3.14159265358979323846;
    }

    void geodeticToEcef(double lat, double lon, double alt, double& x, double& y, double& z) {
        const double a = 6378137.0, f = 1 / 298.257223563, e2 = f * (2 - f);
        double la = lat * 3.14159265358979323846 / 180, lo = lon * 3.14159265358979323846 / 180;
        double N = a / std::sqrt(1 - e2 * std::sin(la) * std::sin(la));
        x = (N + alt) * std::cos(la) * std::cos(lo);
        y = (N + alt) * std::cos(la) * std::sin(lo);
        z = (N * (1 - e2) + alt) * std::sin(la);
    }

    std::string gpsToUtc(int week, double tow) {
        // GPS epoch 1980-01-06, minus 18 leap seconds
        time_t t = (time_t)315964800 + (time_t)week * 604800 + (time_t)tow - 18;
        struct tm tmv;
#ifdef _WIN32
        gmtime_s(&tmv, &t);
#else
        gmtime_r(&t, &tmv);
#endif
        char buf[32];
        strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &tmv);
        return buf;
    }

    Rs41Data parseRs41(std::vector<uint8_t>& frame) {
        Rs41Data d;
        if ((int)frame.size() < RS41_FRAME_STD) { return d; }
        d.extended = frame[0x38] == 0xF0 && (int)frame.size() >= RS41_FRAME_EXT;
        d.rsCorrected = rs41Correct(frame);
        int end = d.extended ? RS41_FRAME_EXT : RS41_FRAME_STD;

        // Walk the blocks: [id][len][payload][crc lo][crc hi]
        int pos = 0x39;
        while (pos + 4 <= end) {
            uint8_t id = frame[pos], len = frame[pos + 1];
            if (pos + 2 + len + 2 > end) { break; }
            const uint8_t* p = &frame[pos + 2];
            uint16_t crc = (uint16_t)(frame[pos + 2 + len] | (frame[pos + 3 + len] << 8));
            bool ok = crc16ccitt(p, len) == crc;
            if (ok) { d.blocksOk++; }
            else if (id != 0x76) { d.blocksBad++; }
            if (ok) {
                if (id == 0x79 && len >= 11) {
                    d.frameNumber = u16(p);
                    d.serial.assign((const char*)p + 2, 8);
                    for (char& c : d.serial) {
                        if (c < 32 || c > 126) { c = '?'; }
                    }
                    d.batteryV = p[10] / 10.0;
                    d.valid = true;
                    readStatusCal(p, len, d.raw);
                }
                else if (id == 0x7A) { readPtu(p, len, d.raw); }
                else if (id == 0x7C && len >= 6) {
                    d.gpsWeek = u16(p);
                    d.gpsTow = (uint32_t)i32(p + 2) / 1000.0;
                }
                else if (id == 0x7B && len >= 19) {
                    double x = i32(p) / 100.0, y = i32(p + 4) / 100.0, z = i32(p + 8) / 100.0;
                    double vx = i16(p + 12) / 100.0, vy = i16(p + 14) / 100.0, vz = i16(p + 16) / 100.0;
                    d.sats = p[18];
                    if (x != 0 || y != 0 || z != 0) {
                        ecefToGeodetic(x, y, z, d.lat, d.lon, d.altM);
                        double la = d.lat * 3.14159265358979323846 / 180, lo = d.lon * 3.14159265358979323846 / 180;
                        d.velEast = -std::sin(lo) * vx + std::cos(lo) * vy;
                        d.velNorth = -std::sin(la) * std::cos(lo) * vx - std::sin(la) * std::sin(lo) * vy + std::cos(la) * vz;
                        d.velUp = std::cos(la) * std::cos(lo) * vx + std::cos(la) * std::sin(lo) * vy + std::sin(la) * vz;
                        d.hasGps = d.altM > -500 && d.altM < 60000;
                    }
                }
            }
            pos += 2 + len + 2;
        }
        return d;
    }
}
