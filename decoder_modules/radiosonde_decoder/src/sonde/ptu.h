#pragma once
#include <cstdint>
#include <string>

// RS41 meteorological data (PTU). The sonde sends its factory calibration in 51 fragments of 16 bytes, one per
// frame (block 0x79, byte 23 = fragment index, bytes 24..39 = fragment), so the first full set takes 51 seconds.
// Each measurement in block 0x7A is three 24-bit counts: the sensor and two reference resistors/capacitors.
namespace sonde {
    const int CAL_FRAGMENTS = 51;

    struct Rs41Raw {
        bool hasCal = false, hasPtu = false;
        int calIndex = -1;
        uint8_t calFrag[16] = {};
        uint32_t meas[12] = {};   // T (f, f1, f2), humidity C, humidity-sensor T, pressure
        int16_t pressureCorr = 0;
    };

    // Fills Rs41Raw from the descrambled payloads of blocks 0x79 (len 0x28) and 0x7A (len 0x2A)
    void readStatusCal(const uint8_t* p79, int len, Rs41Raw& r);
    void readPtu(const uint8_t* p7a, int len, Rs41Raw& r);

    struct Rs41Calibration {
        uint8_t bytes[CAL_FRAGMENTS * 16] = {};
        bool have[CAL_FRAGMENTS] = {};
        int count = 0;
        bool add(int index, const uint8_t* frag16);   // true when this completed the set
        bool complete() const;                        // all fragments and the CRC agrees
        void clear();
        std::string sondeType() const;                // e.g. "RS41-SG"
        bool hasPressureSensor() const;

        float f32(int at) const;
    };

    struct Ptu {
        bool valid = false;
        double tempC = 0, humidity = -1, pressureHpa = -1, sensorTempC = 0;
        bool pressureMeasured = false;   // false: estimated from GPS altitude
    };

    // altitudeM: GPS altitude for the pressure estimate (NaN if none)
    Ptu computePtu(const Rs41Calibration& cal, const Rs41Raw& raw, double altitudeM);

    // Standard atmosphere pressure (hPa) at a geometric altitude
    double pressureFromAltitude(double h);
    // Saturation vapour pressure over water (Hyland-Wexler), Pa, T in kelvin
    double vaporSatP(double tK);
}
