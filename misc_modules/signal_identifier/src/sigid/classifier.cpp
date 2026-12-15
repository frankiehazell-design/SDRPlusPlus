#include "sigid.h"
#include <cstdio>

namespace sigid {
    namespace {
        bool near(double v, double target, double tol = 0.04) {
            return std::abs(v - target) <= tol * target;
        }

        bool inMHz(double hz, double lo, double hi) {
            return hz >= lo * 1e6 && hz <= hi * 1e6;
        }

        std::string fmtRate(double rs) {
            char buf[32];
            if (rs >= 1000.0) { snprintf(buf, sizeof(buf), "%.1f kBd", rs / 1000.0); }
            else { snprintf(buf, sizeof(buf), "%.0f Bd", rs); }
            return buf;
        }

        std::string fmtBw(double bw) {
            char buf[32];
            if (bw >= 1e6) { snprintf(buf, sizeof(buf), "%.2f MHz", bw / 1e6); }
            else if (bw >= 1000.0) { snprintf(buf, sizeof(buf), "%.1f kHz", bw / 1000.0); }
            else { snprintf(buf, sizeof(buf), "%.0f Hz", bw); }
            return buf;
        }

        Classification make(const std::string& label, const std::string& details, float conf, const std::string& decoder = "") {
            Classification c;
            c.label = label;
            c.details = details;
            c.confidence = std::clamp(conf, 0.0f, 1.0f);
            c.decoder = decoder;
            return c;
        }

        bool airband(double hz) { return inMHz(hz, 118.0, 137.0); }
        bool tetraBand(double hz) { return inMHz(hz, 380.0, 400.0) || inMHz(hz, 410.0, 430.0) || inMHz(hz, 450.0, 470.0) || inMHz(hz, 870.0, 876.0) || inMHz(hz, 915.0, 921.0); }
        bool aisFreq(double hz) { return std::abs(hz - 161.975e6) < 15e3 || std::abs(hz - 162.025e6) < 15e3; }
        bool broadcastFm(double hz) { return inMHz(hz, 64.0, 108.5); }
        bool aprsFreq(double hz) { return std::abs(hz - 144.800e6) < 8e3 || std::abs(hz - 144.390e6) < 8e3 || std::abs(hz - 145.825e6) < 15e3; }
        bool sondeBand(double hz) { return inMHz(hz, 400.0, 406.1); }
        bool aptFreq(double hz) { return std::abs(hz - 137.100e6) < 30e3 || std::abs(hz - 137.620e6) < 30e3 || std::abs(hz - 137.9125e6) < 30e3; }
        bool ismBand(double hz) { return inMHz(hz, 433.05, 434.79) || inMHz(hz, 868.0, 870.0) || inMHz(hz, 314.9, 315.1); }
    }

    Classification classify(const Features& f, double fHz) {
        const double bw = f.bandwidthHz;
        const std::string bwS = fmtBw(bw);
        Classification c;

        // Very wide: label from bandwidth and frequency only
        if (bw > 400000.0) {
            if (inMHz(fHz, 1088.0, 1092.0)) { c = make("ADS-B / Mode S", "1090 MHz pulses, " + bwS, 0.7f, "adsb_decoder"); }
            else if (inMHz(fHz, 174.0, 240.0) && bw > 1.2e6 && bw < 1.8e6) { c = make("DAB (likely)", "OFDM, " + bwS, 0.6f); }
            else if (bw > 4.0e6) { c = make("Wideband (TV/LTE/Wi-Fi?)", bwS, 0.3f); }
            else { c = make("Wideband signal", bwS, 0.3f); }
            return c;
        }

        // Short-range devices (weather sensors, remotes, TPMS): OOK or FSK bursts in the ISM bands
        if (ismBand(fHz) && !(f.carrierRatio > 0.8f && bw < 800.0)) {
            return make("ISM device (433/868 MHz)", "OOK/FSK bursts, " + bwS, 0.6f, "ism_decoder");
        }

        // Narrow, unmodulated
        if (bw < 800.0 && f.symbolRate == 0.0) {
            return make("Carrier / CW", "narrow line, " + bwS, 0.6f);
        }

        // How much envelope variation there is beyond what noise explains
        float cvExcess = std::sqrt(std::max(0.0f, f.envelopeCv * f.envelopeCv - f.envelopeCvNoise * f.envelopeCvNoise));
        bool constEnv = cvExcess < 0.12f;
        bool amCarrier = f.carrierRatio > 0.3f && cvExcess > 0.05f;

        // Nearly all power in one line and a flat envelope: an unmodulated carrier,
        // whatever weak "symbol lines" noise may have produced
        if (f.carrierRatio > 0.8f && cvExcess < 0.05f) {
            return make("Carrier / CW", "unmodulated, " + bwS, 0.6f);
        }

        if (amCarrier) {
            if (f.acarsTones) {
                return make("ACARS", "AM + 2400 bps MSK, " + bwS, airband(fHz) ? 0.95f : 0.8f, "acars_decoder");
            }
            if (bw < 15000.0) {
                return make("AM voice", "AM carrier, " + bwS, airband(fHz) ? 0.8f : 0.6f, "radio:AM");
            }
            return make("AM", "AM carrier, " + bwS, 0.5f, "radio:AM");
        }

        if (constEnv) {
            if (bw > 80000.0) {
                std::string d = std::string(f.stereoPilot ? "stereo pilot, " : "") + bwS;
                return make(f.stereoPilot ? "WFM broadcast (stereo)" : "WFM broadcast", d, broadcastFm(fHz) ? 0.95f : 0.7f, "radio:WFM");
            }
            if (f.symbolRate > 0.0) {
                const double rs = f.symbolRate;
                std::string base = fmtRate(rs) + ", " + bwS;
                // 9600 Bd on the AIS channels is specific enough on its own
                if (near(rs, 9600) && aisFreq(fHz)) { return make("AIS", "GMSK " + base, 0.9f, "ais_decoder"); }
                if (near(rs, 4800) && sondeBand(fHz) && f.fskLevels != 4) { return make("Radiosonde (RS41)", "GFSK " + base, 0.85f, "radiosonde_decoder"); }
                if (f.fskLevels == 4) {
                    if (near(rs, 4800)) { return make("DMR / P25", "4FSK " + base, 0.75f, "dmr_decoder"); }
                    if (near(rs, 2400)) { return make("dPMR / NXDN", "4FSK " + base, 0.65f, "dmr_decoder"); }
                    if (near(rs, 3600)) { return make("YSF / System Fusion", "4FSK " + base, 0.5f); }
                    return make("4FSK digital", "4FSK " + base, 0.4f);
                }
                if (near(rs, 9600)) { return make("2FSK / GMSK data", base, 0.5f); }
                if ((near(rs, 512) || near(rs, 1200) || near(rs, 2400)) && bw < 20000.0) {
                    return make("POCSAG pager", "2FSK " + base, 0.75f, "pager_decoder");
                }
                if ((near(rs, 1600) || near(rs, 3200)) && bw < 20000.0) {
                    return make("FLEX pager", "2FSK " + base, 0.55f);
                }
                return make("FSK digital", "2FSK " + base, 0.4f);
            }
            if (aptFreq(fHz) && bw >= 25000.0 && bw <= 60000.0) {
                return make("NOAA APT (likely)", "FM, 2400 Hz subcarrier, " + bwS, 0.75f, "apt_decoder");
            }
            if (aprsFreq(fHz) && bw >= 4000.0 && bw <= 20000.0) {
                return make("APRS packet", "FM, 1200 Bd AFSK, " + bwS, 0.8f, "aprs_decoder");
            }
            if (bw >= 4000.0 && bw <= 30000.0) {
                return make("NFM voice", "FM, " + bwS, 0.6f, "radio:NFM");
            }
            if (f.carrierRatio > 0.6f) {
                return make("Carrier / CW", "unmodulated, " + bwS, 0.5f);
            }
            return make("FM", bwS, 0.35f, "radio:NFM");
        }

        // Envelope varies, no AM carrier: linear digital modulation, SSB or noise-like
        if (f.symbolRate > 0.0) {
            const double rs = f.symbolRate;
            std::string base = fmtRate(rs) + ", " + bwS;
            bool pi4 = f.pi4Metric < -0.3f;
            if (pi4 && near(rs, 18000, 0.05) && bw > 14000.0 && bw < 30000.0) {
                return make("TETRA", "pi/4-DQPSK " + base, tetraBand(fHz) ? 0.95f : 0.8f, "tetra_decoder");
            }
            if (pi4) { return make("pi/4-DQPSK digital", base, 0.55f); }
            if (f.pi4Metric > 0.3f) { return make("QPSK-type digital", base, 0.5f); }
            return make("Linear digital", base, 0.4f);
        }
        if (bw >= 1500.0 && bw <= 4000.0) {
            return make("SSB voice (likely)", "no carrier, " + bwS, 0.4f, "radio:USB");
        }
        return make("Unknown", "noise-like, " + bwS, 0.2f);
    }
}
