#include "sigid.h"
#include "learned.h"
#include <cstdio>
#include <initializer_list>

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
        bool sondeBand(double hz) { return inMHz(hz, 400.0, 406.0); }
        bool beaconBand(double hz) { return inMHz(hz, 406.0, 406.1); }   // COSPAS-SARSAT distress beacons
        bool aptFreq(double hz) { return std::abs(hz - 137.100e6) < 30e3 || std::abs(hz - 137.620e6) < 30e3 || std::abs(hz - 137.9125e6) < 30e3; }
        bool ismBand(double hz) { return inMHz(hz, 433.05, 434.79) || inMHz(hz, 868.0, 870.0) || inMHz(hz, 314.9, 315.1); }
        bool dscFreq(double hz) { return std::abs(hz - 156.525e6) < 10e3; }
        bool vdl2Band(double hz) { return inMHz(hz, 136.70, 137.0); }
        bool hf(double hz) { return hz > 1.6e6 && hz < 30e6; }
        // Within 1.5 kHz of an exact multiple of 4.8 MHz (RTL-SDR crystal spurs)
        bool spurFreq(double hz) {
            double r = std::fmod(hz, 4.8e6);
            return hz > 50e6 && (r < 1500.0 || 4.8e6 - r < 1500.0);
        }
        bool nearAny(double hz, std::initializer_list<double> mhz, double tolHz) {
            for (double m : mhz) {
                if (std::abs(hz - m * 1e6) < tolHz) { return true; }
            }
            return false;
        }
        // Amateur calling frequencies (dial, upper sideband); the signal sits up to 3 kHz above
        bool psk31Freq(double hz) { return nearAny(hz - 1500, { 3.580, 7.040, 7.070, 10.142, 14.070, 18.100, 21.070, 28.120 }, 2000); }
        // Signal inside lo..hi Hz of audio above one of these dial frequencies (MHz, upper sideband)
        bool inWindow(double hz, std::initializer_list<double> dials, double lo, double hi) {
            for (double d : dials) {
                double a = hz - d * 1e6;
                if (a >= lo && a <= hi) { return true; }
            }
            return false;
        }
        bool wsprFreq(double hz) {
            return inWindow(hz, { 1.8366, 3.5686, 5.2872, 7.0386, 10.1387, 14.0956, 18.1046, 21.0946, 24.9246, 28.1246, 50.293, 70.091, 144.489 }, 1380, 1620);
        }
        bool ft4Freq(double hz) { return inWindow(hz, { 3.575, 7.0475, 10.140, 14.080, 18.104, 21.140, 24.919, 28.180, 50.318, 144.170 }, 100, 3100); }
        bool ft8Freq(double hz) {
            return inWindow(hz, { 1.840, 3.573, 5.357, 7.074, 10.136, 14.074, 18.100, 21.074, 24.915, 28.074, 50.313, 70.154, 144.174 }, 100, 3100);
        }
        bool navtexFreq(double hz) { return std::abs(hz - 518e3) < 1000 || std::abs(hz - 490e3) < 1000 || std::abs(hz - 4209.5e3) < 1000; }
        // Amateur HF data segments (IARU Region 1, approximately)
        bool hfDataSegment(double hz) {
            return inMHz(hz, 3.570, 3.600) || inMHz(hz, 7.035, 7.060) || inMHz(hz, 7.070, 7.100) || inMHz(hz, 10.130, 10.150) ||
                   inMHz(hz, 14.070, 14.112) || inMHz(hz, 18.095, 18.110) || inMHz(hz, 21.070, 21.120) || inMHz(hz, 24.915, 24.930) ||
                   inMHz(hz, 28.050, 28.150);
        }
        bool sstvFreq(double hz) { return nearAny(hz - 1900, { 3.735, 7.171, 14.230, 14.233, 21.340, 28.680 }, 2500); }
    }

    // An FSK signal with a known symbol rate: name it from the rate (and band)
    static Classification fskByRate(const Features& f, double fHz, const std::string& bwS) {
        const double rs = f.symbolRate;
        const double bw = f.bandwidthHz;
        std::string base = fmtRate(rs) + ", " + bwS;
        // 9600 Bd on the AIS channels is specific enough on its own
        if (near(rs, 9600) && aisFreq(fHz)) { return make("AIS", "GMSK " + base, 0.9f, "ais_decoder"); }
        if (near(rs, 4800) && sondeBand(fHz) && f.fskLevels != 4) { return make("Radiosonde (RS41)", "GFSK " + base, 0.85f, "radiosonde_decoder"); }
        // Other sondes by their rate. Biphase and Manchester codes can measure at the bit rate or twice it.
        if (sondeBand(fHz) && f.fskLevels != 4) {
            if (near(rs, 9600) || near(rs, 19200)) { return make("Radiosonde (M10/M20)", "2FSK " + base, 0.65f, "utility_decoder:m10"); }
            if (near(rs, 2500) || near(rs, 5000)) { return make("Radiosonde (DFM)", "2FSK " + base, 0.65f, "utility_decoder:dfm"); }
            if (near(rs, 1200)) { return make("Radiosonde (iMet)", "1200 Bd AFSK on FM, " + base, 0.6f, "utility_decoder:imet"); }
        }
        if (f.fskLevels == 4) {
            if (near(rs, 4800)) { return make("DMR / P25", "4FSK " + base, 0.75f, "dmr_decoder"); }
            if (near(rs, 2400)) { return make("dPMR / NXDN", "4FSK " + base, 0.65f, "dmr_decoder"); }
            if (near(rs, 1600) && bw < 20000.0) { return make("FLEX pager", "4FSK " + base, 0.55f, "pager_decoder"); }
            return make("4FSK digital", "4FSK " + base, 0.4f);
        }
        // G3RUH packet: 9600 Bd in the amateur 2 m / 70 cm bands; amateur satellites also use 4800 Bd for AX.25 telemetry
        if (f.fskLevels != 4) {
            bool satSub = inMHz(fHz, 145.8, 146.0) || inMHz(fHz, 435.0, 438.0);
            bool ham = inMHz(fHz, 144.0, 146.0) || inMHz(fHz, 430.0, 440.0);
            if (satSub && (near(rs, 9600) || near(rs, 4800) || near(rs, 1200))) {
                return make("Amateur satellite telemetry (AX.25, likely)", "2FSK " + base + "; watch for Doppler", 0.6f, "aprs_decoder");
            }
            if (ham && near(rs, 9600)) { return make("9600 Bd packet (G3RUH)", "2FSK " + base, 0.6f, "aprs_decoder"); }
        }
        if (near(rs, 9600)) { return make("2FSK / GMSK data", base, 0.5f); }
        if ((near(rs, 45.45) || near(rs, 50) || near(rs, 75)) && bw < 2000.0) {
            return make("RTTY", "2FSK " + base, hf(fHz) ? 0.7f : 0.5f, "text_decoder");
        }
        if ((near(rs, 512) || near(rs, 1200) || near(rs, 2400)) && bw < 20000.0) {
            // A POCSAG transmission is at least a 576-bit preamble and one 544-bit batch: 0.47 s even at 2400 Bd.
            // A complete burst shorter than that is something else (telemetry, alarms, data links).
            if (f.burstSeconds > 0.0f && f.burstSeconds < 0.4f) {
                char d[64];
                snprintf(d, sizeof(d), ", %.0f ms bursts (too short for POCSAG)", f.burstSeconds * 1000.0f);
                return make("FSK data bursts (telemetry?)", "2FSK " + base + d, 0.5f);
            }
            return make("POCSAG pager", "2FSK " + base, 0.75f, "pager_decoder");
        }
        if ((near(rs, 1600) || near(rs, 3200)) && bw < 20000.0) {
            return make("FLEX pager", "2FSK " + base, 0.55f, "pager_decoder");
        }
        return make("FSK digital", "2FSK " + base, 0.4f);
    }

    static Classification classifyRules(const Features& f, double fHz) {
        const double bw = f.bandwidthHz;
        const std::string bwS = fmtBw(bw);
        Classification c;

        // Very wide: label from bandwidth and frequency only
        if (bw > 400000.0) {
            if (inMHz(fHz, 1088.0, 1092.0)) { c = make("ADS-B / Mode S", "1090 MHz pulses, " + bwS, 0.7f, "adsb_decoder"); }
            else if (inMHz(fHz, 174.0, 240.0) && bw > 1.2e6 && bw < 1.8e6) {
                c = make("DAB (likely)", "OFDM, " + bwS + "; the Utility Decoder lists its stations", 0.6f, "utility_decoder:dab");
            }
            else if (inMHz(fHz, 1698.0, 1708.0)) { c = make("NOAA HRPT (likely)", "665 kbit/s split-phase PM, " + bwS, 0.55f, "utility_decoder:hrpt"); }
            // UK terrestrial TV: 8 MHz multiplexes in 470-694 MHz. A 2.4 MS/s dongle sees only part of one
            else if (inMHz(fHz, 470.0, 694.0) && bw > 1.8e6) {
                c = make("DVB-T/T2 TV multiplex (likely)", "flat OFDM, " + bwS + "; about 7.6 MHz wide: too wide for an RTL-SDR to decode", 0.5f);
            }
            else if (bw > 4.0e6) { c = make("Wideband (TV/LTE/Wi-Fi?)", bwS, 0.3f); }
            else { c = make("Wideband signal", bwS, 0.3f); }
            return c;
        }
        // TETRA handset (uplink, or direct mode): bursts at whole multiples of the 56.67 ms TDMA frame, each 1 to 3
        // slots of 14.17 ms, or half a slot for a control (access) burst, in a 25 kHz channel. DMR's 2-slot bursts
        // (27.5 ms every 60 ms, 12.5 kHz) are told apart by the period. Every frame: a call or data in progress.
        // Every 2nd to 4th frame, or half-slot bursts: only with TETRA's own modulation seen, as that timing is less
        // particular.
        if (f.burstCount >= 2 && f.burstPeriodSec > 0.0f && bw > 12000.0 && bw < 32000.0) {
            const double FRAME = 0.05667;
            int every = (int)std::lround(f.burstPeriodSec / FRAME);
            bool modOk = f.symbolRate > 0.0 && near(f.symbolRate, 18000, 0.05) && f.pi4Metric < -0.3f;
            bool timing = every >= 1 && every <= 4 && std::abs(f.burstPeriodSec - every * FRAME) < 0.0015 * every && (every == 1 || modOk);
            double slots = f.burstOnSec / 0.014167;
            int k = (int)std::lround(slots);
            bool full = k >= 1 && k <= 3 && std::abs(slots - k) < 0.2;
            // Half-slot bursts are too short for a symbol rate: their exact frame timing has to do
            bool half = !full && slots >= 0.35 && slots <= 0.6 && (modOk || every == 1);
            if (timing && (full || half)) {
                char d[200];
                std::string what;
                if (half) { what = "half-slot control bursts (access requests or short signalling)"; }
                else if (every == 1) { what = k == 1 ? "a burst in every frame: a call or data in progress" : "bursts in every frame: data in progress"; }
                else {
                    char w[96];
                    snprintf(w, sizeof(w), "a burst every %d frames: signalling, not a call", every);
                    what = w;
                }
                if (half) {
                    snprintf(d, sizeof(d), "%s%.1f ms bursts every %.0f ms; %s, %s", modOk ? "pi/4-DQPSK 18 kBd, " : "", f.burstOnSec * 1000.0f,
                             every * FRAME * 1000.0, what.c_str(), bwS.c_str());
                }
                else {
                    snprintf(d, sizeof(d), "%s%.0f ms bursts every %.0f ms (%d slot%s of 4); %s, %s", modOk ? "pi/4-DQPSK 18 kBd, " : "",
                             f.burstOnSec * 1000.0f, every * FRAME * 1000.0, k, k == 1 ? "" : "s", what.c_str(), bwS.c_str());
                }
                std::string det = d;
                // Paired downlink: 10 MHz up in the 380-470 MHz bands, 45 MHz up at 870-876 MHz
                double dl = inMHz(fHz, 380.0, 385.0) || inMHz(fHz, 410.0, 420.0) || inMHz(fHz, 450.0, 460.0) ? fHz + 10e6
                            : inMHz(fHz, 870.0, 876.0)                                                     ? fHz + 45e6
                                                                                                          : 0.0;
                if (dl > 0.0) {
                    char e[64];
                    snprintf(e, sizeof(e), "; its base station is likely at %.4f MHz", dl / 1e6);
                    det += e;
                }
                float conf = modOk ? (tetraBand(fHz) ? 0.95f : 0.85f) : (tetraBand(fHz) ? 0.8f : 0.6f);
                return make("TETRA uplink", det, conf);
            }
        }
        // A digital voice frame sync word names the system outright
        if (!f.syncProtocol.empty()) {
            const std::string& p = f.syncProtocol;
            bool decodable = p == "DMR" || p.rfind("NXDN", 0) == 0 || p == "dPMR" || p.find("YSF") != std::string::npos;
            char d[96];
            const char* mod = p == "D-STAR" ? "GMSK" : (p == "P25 Phase 1" || p.find("YSF") != std::string::npos) ? "C4FM" : "4FSK";
            snprintf(d, sizeof(d), "%s, %d frame sync%s, %s", mod,
                     f.syncHits, f.syncHits == 1 ? "" : "s", bwS.c_str());
            return make(p, d, 0.9f, decodable ? "dmr_decoder" : p == "D-STAR" ? "utility_decoder:dstar" : "");
        }

        // 406.0-406.1 MHz is reserved for distress beacons: 160 ms of carrier, then 400 bit/s phase modulation
        if (beaconBand(fHz) && bw < 20000.0) {
            return make("406 MHz distress beacon", "carrier + 400 bit/s PM burst, " + bwS, 0.75f, "beacon406_decoder");
        }

        // 868 MHz meters and home automation, by channel. Not when the signal is a chirp (LoRa shares the band).
        if (!(f.chirpLinearity > 0.7f) && bw > 20000.0 && bw < 400000.0) {
            if (std::abs(fHz - 868.95e6) < 60e3) {
                return make("Wireless M-Bus meter", "2FSK, modes C/T (100 kchip/s), " + bwS, 0.75f, "utility_decoder:wmbus_ct");
            }
            if (std::abs(fHz - 868.42e6) < 40e3) { return make("Z-Wave", "2FSK, 9.6 or 40 kbit/s, " + bwS, 0.75f, "utility_decoder:zwave"); }
            if (std::abs(fHz - 869.85e6) < 60e3) { return make("Z-Wave (R3)", "2FSK, 100 kbit/s, " + bwS, 0.7f, "utility_decoder:zwave_r3"); }
            if (std::abs(fHz - 868.30e6) < 40e3 && bw < 200000.0) {
                return make("Wireless M-Bus meter (mode S, likely)", "2FSK, 32.768 kchip/s, " + bwS, 0.55f, "utility_decoder:wmbus_s");
            }
        }

        // LoRa: linear chirps covering the whole bandwidth; the sweep rate gives the spreading factor
        if (f.chirpLinearity > 0.7f && f.chirpSpanHz > 0.5 * bw && std::abs(f.chirpRateHzPerS) > 0.0) {
            double span = f.chirpSpanHz / 0.96;   // the 2-98% range of a uniform sweep
            static const double bws[] = { 7812.5, 10417, 15625, 20833, 31250, 41667, 62500, 125000, 250000, 500000 };
            double best = span;   // the nearest standard LoRa bandwidth, if one is within 20%
            for (double b : bws) {
                if (std::abs(b - span) < 0.2 * b && (best == span || std::abs(b - span) < std::abs(best - span))) { best = b; }
            }
            int sf = (int)std::lround(std::log2(best * best / std::abs(f.chirpRateHzPerS)));
            char d[96];
            snprintf(d, sizeof(d), "chirps, SF%d, %s %s", sf, fmtBw(best).c_str(), f.chirpRateHzPerS > 0 ? "(up)" : "(down: inverted or downlink)");
            bool loraBand = inMHz(fHz, 433.05, 434.79) || inMHz(fHz, 863.0, 870.0) || inMHz(fHz, 169.4, 169.475) || inMHz(fHz, 902.0, 928.0);
            const char* dec = std::abs(best - 125000) < 1 ? "utility_decoder:lora_125" : std::abs(best - 250000) < 1 ? "utility_decoder:lora_250"
                              : std::abs(best - 500000) < 1 ? "utility_decoder:lora_500" : "";
            if (sf >= 5 && sf <= 12) { return make(loraBand ? "LoRa" : "LoRa-like chirps", d, loraBand ? 0.85f : 0.55f, sf >= 7 ? dec : ""); }
        }

        // L-band satellites, by band
        if (inMHz(fHz, 1616.0, 1626.5) && bw < 60000.0) {
            return make("Iridium (likely)", "25 kBd QPSK bursts, " + bwS, 0.6f, "utility_decoder:iridium");
        }
        if (inMHz(fHz, 1537.0, 1545.0) && bw < 6000.0) {
            return make("Inmarsat-C (likely)", "1200 Bd BPSK carrier, " + bwS, 0.5f, "utility_decoder:inmarsatc");
        }
        if (std::abs(fHz - 1575.42e6) < 1.2e6) {
            return make("GPS L1 (likely)", "spread spectrum below the noise; the Utility Decoder finds the satellites, " + bwS, 0.5f, "utility_decoder:gps");
        }
        // HFDL: 1800 Bd PSK bursts from aeronautical ground stations on HF
        if (hf(fHz) && f.symbolRate > 0.0 && near(f.symbolRate, 1800) && bw > 2000.0 && bw < 3400.0) {
            return make("HFDL (likely)", "1800 Bd PSK, " + bwS, 0.55f, "utility_decoder:hfdl");
        }

        // Time-slotted amateur weak-signal modes and other narrow data, by where they sit
        if (bw < 3500.0) {
            if (wsprFreq(fHz) && bw < 600.0) { return make("WSPR beacons", "4-FSK, 1.46 Bd, 2-minute slots, " + bwS, 0.75f, "utility_decoder:wspr"); }
            if (ft4Freq(fHz)) { return make("FT4", "4-FSK, 23.4 Bd, 7.5 s slots, " + bwS, 0.75f, "utility_decoder:ft4"); }
            if (ft8Freq(fHz)) { return make("FT8", "8-FSK, 6.25 Bd, 15 s slots, " + bwS, 0.8f, "utility_decoder:ft8"); }
        }
        if (navtexFreq(fHz) && bw < 1500.0) { return make("NAVTEX", "SITOR-B, 100 Bd FSK, " + bwS, 0.85f, "utility_decoder:navtex"); }
        if (std::abs(fHz - 60e3) < 300.0 && bw < 500.0) { return make("MSF time signal (60 kHz)", "on-off keyed carrier, " + bwS, 0.85f, "utility_decoder:msf"); }
        // Multi-tone keyboard modes have symbol rates (15-63 Bd) below what the analysis measures, so go by the
        // bandwidth of a steady signal in an HF data segment, and say it is a guess
        if (hf(fHz) && hfDataSegment(fHz) && f.symbolRate == 0.0 && f.carrierRatio < 0.5f) {
            if (bw >= 850.0 && bw <= 1200.0) {
                return make("Olivia 32/1000 (likely)", "about 1 kHz of tones in an HF data segment, " + bwS, 0.45f, "utility_decoder:olivia_32_1000");
            }
            if (bw >= 420.0 && bw <= 600.0) {
                return make("Olivia / Contestia / MFSK32 (likely)", "about 500 Hz of tones in an HF data segment, " + bwS, 0.4f,
                            "utility_decoder:olivia_16_500");
            }
        }

        // Short-range devices (weather sensors, remotes, TPMS): OOK or FSK bursts in the ISM bands
        if (ismBand(fHz) && !(f.carrierRatio > 0.8f && bw < 800.0)) {
            const char* what = std::abs(fHz - 433.92e6) < 150e3 ? "OOK/FSK bursts: weather sensors, TPMS, " : "OOK/FSK bursts, ";
            return make("ISM device (433/868 MHz)", what + bwS, 0.6f, "ism_decoder");
        }

        // Narrow, unmodulated: on HF most likely Morse or PSK31, which the text decoder reads
        if (bw < 800.0 && f.symbolRate == 0.0) {
            if (hf(fHz) && psk31Freq(fHz)) { return make("PSK31 (likely)", "narrow, amateur PSK31 frequency, " + bwS, 0.5f, "text_decoder"); }
            return make("Carrier / CW", "narrow line, " + bwS, 0.6f, hf(fHz) ? "text_decoder" : "");
        }

        // How much envelope variation there is beyond what noise explains
        float cvExcess = std::sqrt(std::max(0.0f, f.envelopeCv * f.envelopeCv - f.envelopeCvNoise * f.envelopeCvNoise));
        bool constEnv = cvExcess < 0.12f;
        bool amCarrier = f.carrierRatio > 0.3f && cvExcess > 0.05f;

        // Aviation AM by frequency, before the carrier checks: an ILS carries only 90/150 Hz tones (and a Morse
        // ident), so it is narrow and looks almost unmodulated
        if (f.carrierRatio > 0.3f && bw < 25000.0) {
            double mhz = fHz / 1e6;
            int tenth = (int)std::floor(mhz * 10.0 + 1e-6) % 10;
            if (mhz >= 108.095 && mhz <= 111.955 && (tenth % 2) == 1) {
                return make("ILS localiser (AM 90/150 Hz)", "108-112 MHz odd tenths, " + bwS, 0.85f, "utility_decoder:ils_loc");
            }
            if (mhz >= 329.1 && mhz <= 335.05) {
                return make("ILS glideslope (AM 90/150 Hz)", "329-335 MHz, " + bwS, 0.8f, "utility_decoder:ils_gs");
            }
            if (std::abs(fHz - 121.5e6) < 10e3 || std::abs(fHz - 243.0e6) < 10e3) {
                return make("121.5/243 MHz emergency (AM)", "ELT swept tone or voice, " + bwS, 0.7f, "utility_decoder:elt");
            }
        }

        // Nearly all power in one line and a flat envelope: an unmodulated carrier,
        // whatever weak "symbol lines" noise may have produced
        if (f.carrierRatio > 0.8f && cvExcess < 0.05f) {
            return make("Carrier / CW", "unmodulated, " + bwS, 0.6f);
        }

        // Narrow and unmodulated (no symbol rate). The RTL-SDR's 28.8 MHz crystal puts spurs on exact multiples
        // of 4.8 MHz (seen at 120.0, 388.8, 403.2, 417.6, 432.0, 446.4, 456.0 and 460.8 MHz); they arrive at
        // the nominal frequency, whatever the dongle's ppm error, because the tuner shares that crystal.
        bool narrowNoSym = bw < 2000.0 && f.symbolRate == 0.0;
        // (no symbol-rate condition here: on a pure carrier any "symbol line" is noise)
        if (bw < 2000.0 && !f.acarsTones && spurFreq(fHz)) {
            return make("Carrier / CW", "on a multiple of 4.8 MHz: possibly the receiver's own spur (RTL-SDR), " + bwS, 0.6f);
        }

        if (amCarrier) {
            if (f.acarsTones) {
                return make("ACARS", "AM + 2400 bps MSK, " + bwS, airband(fHz) ? 0.95f : 0.8f, "acars_decoder");
            }
            // Voice sidebands need a few kHz. Outside the airband (where a weak plane can show just its
            // carrier) a carrier this narrow is a carrier, not a voice channel.
            if (narrowNoSym && !airband(fHz)) {
                return make("Carrier / CW", "narrow carrier, little modulation, " + bwS, 0.55f);
            }
            if (bw < 15000.0) {
                return make("AM voice", "AM carrier, " + bwS, airband(fHz) ? 0.8f : 0.6f, "radio:AM");
            }
            return make("AM", "AM carrier, " + bwS, 0.5f, "radio:AM");
        }

        if (constEnv) {
            // Marine channel 70 carries nothing but DSC (1200 Bd FSK over FM)
            if (dscFreq(fHz) && bw >= 4000.0 && bw <= 30000.0) {
                return make("Marine DSC (ch 70)", "FM, 1300/2100 Hz FSK, " + bwS, 0.9f, "dsc_decoder");
            }
            if (bw > 80000.0) {
                std::string d = std::string(f.stereoPilot ? "stereo pilot, " : "") + bwS;
                return make(f.stereoPilot ? "WFM broadcast (stereo)" : "WFM broadcast", d, broadcastFm(fHz) ? 0.95f : 0.7f, "radio:WFM");
            }
            // Signalling heard in the audio (before the symbol rate: a pure audio tone shows a "symbol line")
            if (bw >= 4000.0 && bw <= 30000.0 && !f.audioContent.empty()) {
                if (f.audioContent == "dtmf") { return make("NFM + DTMF tones", "keypad tone pair, " + bwS, 0.8f, "utility_decoder:dtmf"); }
                if (f.audioContent == "tone") {
                    char t[96];
                    snprintf(t, sizeof(t), "%.0f Hz tone, ", f.audioToneHz);
                    return make("NFM + selcall / tone", t + bwS, 0.65f, "utility_decoder:selcall");
                }
                if (f.audioContent == "afsk1200") {
                    return make("NFM + 1200 Bd AFSK (MDC1200 / FleetSync)", "1200/1800 Hz tones, " + bwS, 0.7f, "utility_decoder:mdc1200");
                }
            }
            if (f.symbolRate > 0.0) { return fskByRate(f, fHz, bwS); }
            if (aptFreq(fHz) && bw >= 25000.0 && bw <= 60000.0) {
                return make("NOAA APT (likely)", "FM, 2400 Hz subcarrier, " + bwS, 0.75f, "apt_decoder");
            }
            if (std::abs(fHz - 145.800e6) < 10e3 && bw >= 4000.0 && bw <= 30000.0) {
                return make("ISS downlink (SSTV or voice)", "FM, " + bwS, 0.6f, "image_decoder");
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
        // Meteor-M LRPT weather pictures: QPSK at 72 kBd, about 120 kHz wide, on 137.1 or 137.9 MHz. Here, after the
        // AM-carrier and constant-envelope (FM) cases, so only a signal whose envelope varies like linear modulation
        // gets it. Without the 72 kBd symbol line it stays below the default auto-record confidence.
        if ((std::abs(fHz - 137.100e6) < 40e3 || std::abs(fHz - 137.900e6) < 40e3) && bw > 80000.0 && bw < 170000.0) {
            bool rate = f.symbolRate > 0.0 && near(f.symbolRate, 72000, 0.05);
            return make(rate ? "Meteor-M LRPT" : "Meteor-M LRPT (likely)",
                        "QPSK " + (rate ? fmtRate(f.symbolRate) + ", " : std::string("72 kBd not seen, ")) + bwS, rate ? 0.9f : 0.55f,
                        "meteor_demodulator");
        }
        // VDL Mode 2 bursts: D8PSK at 10.5 kBd in the top of the airband
        if (vdl2Band(fHz) && bw >= 6000.0 && bw <= 25000.0) {
            bool rate = f.symbolRate > 0.0 && near(f.symbolRate, 10500, 0.05);
            return make("VDL Mode 2", "D8PSK bursts, " + (rate ? fmtRate(f.symbolRate) + ", " : std::string()) + bwS, rate ? 0.9f : 0.65f, "vdl2_decoder");
        }
        // Weak FSK: at low SNR the envelope can't tell FSK from linear modulation. A symbol line in the FM
        // discriminator (not the envelope), no carrier, and envelope variation no bigger than noise allows
        // for at this SNR: go by the symbol rate as for FSK.
        if (f.symbolRate > 0.0 && !f.symbolLineFromEnvelope && f.carrierRatio < 0.3f && f.envelopeCvNoise > 0.25f && cvExcess < 0.4f) {
            return fskByRate(f, fHz, bwS);
        }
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
            if (hf(fHz) && sstvFreq(fHz)) { return make("SSTV (likely)", "SSB, amateur SSTV frequency, " + bwS, 0.5f, "image_decoder"); }
            return make("SSB voice (likely)", "no carrier, " + bwS, 0.4f, "radio:USB");
        }
        return make("Unknown", "noise-like, " + bwS, 0.2f);
    }
    // Modulation families each rule label is consistent with (empty: no opinion)
    static std::vector<int> ruleFamilies(const std::string& label) {
        auto has = [&](const char* s) { return label.find(s) != std::string::npos; };
        if (has("DSC") || has("ISS")) { return { FAM_NFM }; }
        if (has("VDL") || has("PSK31")) { return {}; }   // D8PSK / BPSK: not among the model's families
        if (has("RTTY")) { return { FAM_FSK2 }; }
        if (has("iMet")) { return { FAM_NFM }; }
        if (has("G3RUH") || has("AX.25")) { return { FAM_FSK2, FAM_GMSK, FAM_NFM }; }
        if (has("M-Bus") || has("Z-Wave")) { return { FAM_FSK2, FAM_GMSK }; }
        if (has("Olivia") || has("MFSK")) { return { FAM_FSK2, FAM_FSK4, FAM_GMSK }; }
        if (has("SSTV")) { return { FAM_SSB }; }
        if (has("ACARS") || has("AM")) { return { FAM_AM }; }
        if (has("Carrier")) { return { FAM_CW }; }
        if (has("WFM")) { return { FAM_WFM }; }
        if (has("AIS") || has("Radiosonde") || has("2FSK / GMSK")) { return { FAM_GMSK, FAM_FSK2 }; }
        if (has("DMR") || has("NXDN") || has("YSF") || has("4FSK") || has("P25") || has("dPMR")) { return { FAM_FSK4 }; }
        if (has("D-STAR")) { return { FAM_GMSK, FAM_FSK2 }; }
        if (has("POCSAG") || has("FLEX") || has("FSK digital") || has("FSK data")) { return { FAM_FSK2, FAM_GMSK }; }
        if (has("APT") || has("APRS") || has("NFM") || label == "FM") { return { FAM_NFM, FAM_WFM }; }
        if (has("TETRA") || has("pi/4")) { return { FAM_PI4DQPSK }; }
        if (has("QPSK") || has("LRPT")) { return { FAM_QPSK }; }
        if (has("Linear digital")) { return { FAM_PI4DQPSK, FAM_QPSK }; }
        if (has("SSB")) { return { FAM_SSB }; }
        if (has("ISM")) { return { FAM_OOK, FAM_FSK2, FAM_GMSK }; }
        return {};
    }

    static Classification fromFamily(int fam, const Features& f, float prob) {
        char rate[32] = "";
        if (f.symbolRate > 0) { snprintf(rate, sizeof(rate), ", %s", fmtRate(f.symbolRate).c_str()); }
        std::string d = std::string("learned classifier") + rate + ", " + fmtBw(f.bandwidthHz);
        float conf = std::min(0.6f, prob * 0.6f);
        switch (fam) {
        case FAM_CW: return make("Carrier / CW", d, conf);
        case FAM_AM: return make("AM", d, conf, "radio:AM");
        case FAM_NFM: return make("NFM voice", d, conf, "radio:NFM");
        case FAM_WFM: return make("WFM", d, conf, "radio:WFM");
        case FAM_FSK2: return make("2FSK digital", d, conf);
        case FAM_FSK4: return make("4FSK digital", d, conf, "dmr_decoder");
        case FAM_GMSK: return make("GMSK digital", d, conf);
        case FAM_PI4DQPSK: return make("pi/4-DQPSK digital", d, conf);
        case FAM_QPSK: return make("QPSK digital", d, conf);
        case FAM_SSB: return make("SSB voice", d, conf, "radio:USB");
        case FAM_OOK: return make("OOK bursts", d, conf, "ism_decoder");
        default: return make("Unknown", d, 0.2f);
        }
    }

    // Model families that differ from the answer, most likely first, and the reasons the answer is uncertain
    static std::string unsureText(const Classification& c, const Features& f, const std::string& rulesLabel) {
        std::vector<std::string> alts, why;
        auto fams = ruleFamilies(c.label);
        if (f.envelopeCvNoise > 0.0f) {
            Prediction p = predictFamily(f);
            if (p.available) {
                std::vector<int> order;
                for (int k = 0; k < FAMILY_COUNT; k++) { order.push_back(k); }
                std::sort(order.begin(), order.end(), [&](int a, int b) { return p.probs[a] > p.probs[b]; });
                for (int k : order) {
                    if (alts.size() >= 2 || p.probs[k] < 0.15f) { break; }
                    if (std::find(fams.begin(), fams.end(), k) != fams.end()) { continue; }
                    Classification m = fromFamily(k, f, p.probs[k]);
                    char b[80];
                    snprintf(b, sizeof(b), "%s (%.0f%%)", m.label.c_str(), p.probs[k] * 100.0f);
                    alts.push_back(b);
                }
                if (!fams.empty() && std::find(fams.begin(), fams.end(), p.family) == fams.end() && p.prob >= 0.5f) {
                    why.push_back("the rules and the learned model disagree");
                }
            }
        }
        else { why.push_back("too wide to analyse: only its width and frequency are known"); }
        if (rulesLabel != c.label) {
            alts.push_back(rulesLabel + " (by the rules)");
            why.push_back("the learned model overruled the rules");
        }
        if (f.snrDb > 0.0f && f.snrDb < 10.0f) {
            char b[48];
            snprintf(b, sizeof(b), "weak (%.0f dB above the noise)", f.snrDb);
            why.push_back(b);
        }
        if (f.burstSeconds > 0.0f && f.burstSeconds < 0.05f) {
            char b[48];
            snprintf(b, sizeof(b), "only a %.0f ms burst seen", f.burstSeconds * 1000.0f);
            why.push_back(b);
        }
        bool digitalGuess = c.label.find("digital") != std::string::npos || c.label.find("FSK") != std::string::npos ||
                            c.label.find("PSK") != std::string::npos;
        if (digitalGuess && f.symbolRate <= 0.0) { why.push_back("no symbol rate found"); }
        if (fams.empty() && f.envelopeCvNoise > 0.0f) { why.push_back("no rule fits it exactly"); }
        std::string s;
        if (!alts.empty()) {
            s = "might be ";
            for (size_t i = 0; i < alts.size(); i++) { s += (i ? (i + 1 == alts.size() ? " or " : ", ") : "") + alts[i]; }
        }
        if (!why.empty()) {
            s += s.empty() ? "unsure: " : "; ";
            for (size_t i = 0; i < why.size(); i++) { s += (i ? ", " : "") + why[i]; }
        }
        return s.empty() ? "nothing points clearly to one type" : s;
    }

    static Classification classifyDecided(Features& f, double fHz, std::string& rulesLabel);

    Classification classify(Features& f, double fHz) {
        std::string rulesLabel;
        Classification c = classifyDecided(f, fHz, rulesLabel);
        // A constant envelope or a model prediction alone cannot distinguish
        // analogue speech from quiet carriers, telemetry or filtered noise.
        if (c.label == "NFM voice") {
            const bool plausible = f.snrDb >= 8 && f.bandwidthHz >= 4000 && f.bandwidthHz <= 30000 &&
                f.envelopeCv < 0.36f && f.fmDeviationHz >= 120 && f.fmDeviationHz <= 5000 &&
                f.voiceBandShare >= 0.50f && f.dominantToneShare < 0.45f && f.audioContent.empty() &&
                f.symbolRate == 0 && f.syncProtocol.empty();
            if (!plausible || inMHz(fHz, 87.5, 108.0)) {
                c = make("Unconfirmed FM", fmtBw(f.bandwidthHz), 0.3f);
                c.unsure = inMHz(fHz, 87.5, 108.0) ?
                    "Possible part of a broadcast station. Check the full station in WFM." :
                    "Insufficient voice-band audio, weak signal or possible data.";
                return c;
            }
            c.details += ", speech-like audio (estimated)";
        }
        if (c.confidence < 0.6f) { c.unsure = unsureText(c, f, rulesLabel); }
        return c;
    }

    static Classification classifyDecided(Features& f, double fHz, std::string& rulesLabel) {
        Classification c = classifyRules(f, fHz);
        rulesLabel = c.label;
        if (f.envelopeCvNoise <= 0.0f) { return c; }   // not analysed (wideband): nothing for the model to look at
        Prediction p = predictFamily(f);
        if (!p.available) { return c; }
        f.learnedFamily = p.family;
        f.learnedProb = p.prob;
        // Decided by structure the model has no family for (chirps) or by a reserved band: the model only comments
        if (c.label.find("LoRa") != std::string::npos || c.label == "406 MHz distress beacon" || !f.syncProtocol.empty() ||
            c.label == "TETRA uplink" || c.label == "FT8" || c.label == "FT4" || c.label == "WSPR beacons" || c.label == "NAVTEX" ||
            c.label.rfind("MSF", 0) == 0 || c.label.find("Iridium") != std::string::npos || c.label.find("Inmarsat") != std::string::npos ||
            c.label.find("GPS") != std::string::npos || c.label.find("HFDL") != std::string::npos || c.label.find("HRPT") != std::string::npos ||
            c.label.find("DVB-T") != std::string::npos || c.label.find("DAB") != std::string::npos) {
            char n2[48];
            snprintf(n2, sizeof(n2), "  [model: %s %.0f%%]", familyName(p.family), p.prob * 100.0f);
            c.details += n2;
            return c;
        }
        auto fams = ruleFamilies(c.label);
        bool agrees = std::find(fams.begin(), fams.end(), p.family) != fams.end();
        char note[48];
        snprintf(note, sizeof(note), "  [model: %s %.0f%%]", familyName(p.family), p.prob * 100.0f);
        if (fams.empty() || (c.confidence < 0.45f && !agrees)) {
            // The rules had no specific answer: use the model's when it is sure enough
            if (p.prob >= 0.7f) {
                Classification m = fromFamily(p.family, f, p.prob);
                m.details += "  (rules: " + c.label + ")";
                return m;
            }
            c.details += note;
            return c;
        }
        if (agrees) { c.confidence = std::min(1.0f, c.confidence + 0.1f * p.prob); }
        else if (p.prob > 0.9f) { c.confidence *= 0.75f; }
        c.details += note;
        return c;
    }
}
