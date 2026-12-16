#include "modes.h"
#include "tones.h"
#include "afsk.h"
#include "nav.h"
#include "ft8.h"
#include "wspr.h"
#include "navtex.h"
#include "olivia.h"
#include "mfsk.h"
#include "hell.h"
#include "wmbus.h"
#include "zwave.h"
#include "sondes.h"
#include "dstar.h"
#include "lora.h"
#include "gps.h"
#include "dab.h"
#include "pskburst.h"
#include "hrpt.h"

namespace util {
    template <class M>
    static std::unique_ptr<Mode> mk() { return std::make_unique<M>(); }
    static std::unique_ptr<Mode> mkLoc() { return std::make_unique<IlsMode>(false); }
    static std::unique_ptr<Mode> mkGs() { return std::make_unique<IlsMode>(true); }
    static std::unique_ptr<Mode> mkFt8() { return std::make_unique<FtxMode>(false); }
    static std::unique_ptr<Mode> mkFt4() { return std::make_unique<FtxMode>(true); }
    // Presets put the VFO 1.5 kHz above the dial frequency (the centre of the USB passband)
    static double dial(double mhz) { return mhz * 1e6 + 1500.0; }

    const std::vector<ModeInfo>& modes() {
        static const std::vector<ModeInfo> m = {
            { "dtmf", "DTMF tones", "PMR signalling", DtmfMode::IQ_RATE, 12500, {},
              "Keypad tones over FM. Runs of 7 or more digits are hidden (likely phone numbers).", mk<DtmfMode> },
            { "selcall", "5-tone selcall (ZVEI, CCIR, EEA)", "PMR signalling", SelcallMode::IQ_RATE, 12500, {},
              "Sequential tone IDs over FM; the system is found from the tones. Also notes 1750 Hz bursts.", mk<SelcallMode> },
            { "mdc1200", "MDC1200 unit IDs", "PMR signalling", MdcMode::IQ_RATE, 12500, {},
              "Motorola 1200 baud signalling over FM: unit ID and kind of message only.", mk<MdcMode> },
            { "fleetsync", "FleetSync II unit IDs", "PMR signalling", FleetSyncMode::IQ_RATE, 12500, {},
              "Kenwood 1200 baud signalling over FM: fleet and unit IDs, kind of message. GPS positions are not shown.", mk<FleetSyncMode> },
            { "elt", "121.5 / 243 MHz ELT swept tone", "Aviation", EltMode::IQ_RATE, 12000,
              { { "121.5 MHz", 121.5e6 }, { "243.0 MHz", 243.0e6 } },
              "Old-style distress beacons: an AM tone sweeping down 2-4 times a second. Tests happen in the first 5 minutes of each hour.", mk<EltMode> },
            { "ils_loc", "ILS localiser", "Aviation", IlsMode::IQ_RATE, 12000,
              { { "109.50 (example)", 109.5e6 }, { "110.30 (example)", 110.3e6 } },
              "108.10-111.95 MHz, odd tenths. Shows which side of the centreline the signal says you are, and the Morse ident.", mkLoc },
            { "ils_gs", "ILS glideslope", "Aviation", IlsMode::IQ_RATE, 12000,
              { { "332.60 (example)", 332.6e6 } },
              "329.15-335.00 MHz, paired with a localiser. Shows above or below the glide path.", mkGs },
            { "ft8", "FT8", "Amateur digital", 2048.0 / 0.160, 3000,
              { { "6 m 50.313", dial(50.313) }, { "4 m 70.154", dial(70.154) }, { "2 m 144.174", dial(144.174) },
                { "40 m 7.074 (HF)", dial(7.074) }, { "20 m 14.074 (HF)", dial(14.074) } },
              "15 s slots on UTC: keep the PC clock right to a second. Callsigns, locators and reports (public amateur traffic).", mkFt8 },
            { "ft4", "FT4", "Amateur digital", 512.0 / 0.048, 3000,
              { { "6 m 50.318", dial(50.318) }, { "2 m 144.170", dial(144.170) }, { "20 m 14.080 (HF)", dial(14.080) } },
              "7.5 s slots on UTC: keep the PC clock right to a second.", mkFt4 },
            { "wspr", "WSPR beacons", "Amateur digital", WsprMode::IQ_RATE, 300,
              { { "6 m 50.293", dial(50.293) }, { "4 m 70.091", dial(70.091) }, { "2 m 144.489", dial(144.489) },
                { "30 m 10.1387 (HF)", dial(10.1387) }, { "20 m 14.0956 (HF)", dial(14.0956) } },
              "2-minute slots from each even minute (UTC). Standard messages only: callsign, 4-character locator, power.", mk<WsprMode> },
            { "navtex", "NAVTEX", "Maritime", NavtexMode::IQ_RATE, 500,
              { { "518 kHz (international)", 518000.0 }, { "490 kHz (national)", 490000.0 } },
              "Safety broadcasts to ships (SITOR-B). Needs HF reception: direct sampling or an upconverter, and a long wire.", mk<NavtexMode> },
            { "msf", "MSF 60 kHz time", "Time signals", MsfMode::IQ_RATE, 100,
              { { "60 kHz (Anthorn)", 60000.0 } },
              "UK time code. Needs direct sampling or an upconverter, and a large loop or long wire.", mk<MsfMode> },
            { "olivia_32_1000", "Olivia 32/1000", "Amateur digital", 2000, 1100, { { "20 m 14.0745 (HF)", dial(14.0745) }, { "40 m 7.0725 (HF)", dial(7.0725) } },
              "Weak-signal keyboard chat; 32 tones across 1 kHz. Tune the signal to the middle of the passband (it finds up to +-62 Hz).",
              []() -> std::unique_ptr<Mode> { return std::make_unique<OliviaMode>(false, 32, 1000); } },
            { "olivia_8_500", "Olivia 8/500", "Amateur digital", 1000, 600, {}, "8 tones across 500 Hz.",
              []() -> std::unique_ptr<Mode> { return std::make_unique<OliviaMode>(false, 8, 500); } },
            { "olivia_16_500", "Olivia 16/500", "Amateur digital", 1000, 600, {}, "16 tones across 500 Hz.",
              []() -> std::unique_ptr<Mode> { return std::make_unique<OliviaMode>(false, 16, 500); } },
            { "olivia_8_250", "Olivia 8/250", "Amateur digital", 500, 300, {}, "8 tones across 250 Hz.",
              []() -> std::unique_ptr<Mode> { return std::make_unique<OliviaMode>(false, 8, 250); } },
            { "contestia_8_250", "Contestia 8/250", "Amateur digital", 500, 300, {}, "Olivia's faster cousin: upper case only.",
              []() -> std::unique_ptr<Mode> { return std::make_unique<OliviaMode>(true, 8, 250); } },
            { "contestia_16_500", "Contestia 16/500", "Amateur digital", 1000, 600, {}, "16 tones across 500 Hz, upper case only.",
              []() -> std::unique_ptr<Mode> { return std::make_unique<OliviaMode>(true, 16, 500); } },
            { "mfsk16", "MFSK16", "Amateur digital", 500, 300, {}, "16 tones 15.6 Hz apart. Tune the signal to the middle (it finds up to +-31 Hz).",
              []() -> std::unique_ptr<Mode> { return std::make_unique<MfskMode>(15.625); } },
            { "mfsk32", "MFSK32", "Amateur digital", 1000, 600, {}, "16 tones 31.25 Hz apart.",
              []() -> std::unique_ptr<Mode> { return std::make_unique<MfskMode>(31.25); } },
            { "hell", "Feld Hell", "Amateur digital", HellMode::IQ_RATE, 300, {},
              "Text sent as a picture. Each stretch is saved as utility/hell_*.png to read by eye.", mk<HellMode> },
            { "wmbus_ct", "Wireless M-Bus (modes C, T)", "Meters and sensors", 800000, 200000, { { "868.95 MHz", 868.95e6 } },
              "Water, heat and gas meters. Shows the maker, the meter type and its version only: not its ID or readings.",
              []() -> std::unique_ptr<Mode> { return std::make_unique<WmbusMode>(false); } },
            { "wmbus_s", "Wireless M-Bus (mode S)", "Meters and sensors", 327680, 120000, { { "868.30 MHz", 868.30e6 } },
              "Mode S meters (32.768 kchip/s Manchester). Maker, type and version only.",
              []() -> std::unique_ptr<Mode> { return std::make_unique<WmbusMode>(true); } },
            { "zwave", "Z-Wave (R1, R2)", "Meters and sensors", 400000, 120000, { { "868.42 MHz (Europe)", 868.42e6 } },
              "Home automation. Shows which node talks to which and the command class; the network ID is shortened.",
              []() -> std::unique_ptr<Mode> { return std::make_unique<ZwaveMode>(false); } },
            { "zwave_r3", "Z-Wave (R3, 100 kbit/s)", "Meters and sensors", 800000, 200000, { { "869.85 MHz (Europe)", 869.85e6 } },
              "Z-Wave at 100 kbit/s.", []() -> std::unique_ptr<Mode> { return std::make_unique<ZwaveMode>(true); } },
            { "m10", "Radiosonde M10", "Radiosondes", 96000, 40000, { { "403.00 MHz", 403.0e6 }, { "404.80 MHz", 404.8e6 } },
              "Meteomodem M10 (9600 Bd). Shows the serial number and position; RS41 sondes go to the Radiosonde Decoder.",
              []() -> std::unique_ptr<Mode> { return std::make_unique<MxxMode>(false); } },
            { "m20", "Radiosonde M20", "Radiosondes", 96000, 40000, { { "403.00 MHz", 403.0e6 }, { "404.80 MHz", 404.8e6 } },
              "Meteomodem M20 (9600 Bd).", []() -> std::unique_ptr<Mode> { return std::make_unique<MxxMode>(true); } },
            { "dfm", "Radiosonde DFM", "Radiosondes", 50000, 15000, { { "402.50 MHz", 402.5e6 }, { "403.50 MHz", 403.5e6 } },
              "Graw DFM-06/09/17 (2500 Bd Manchester, Hamming coded).", []() -> std::unique_ptr<Mode> { return std::make_unique<DfmMode>(); } },
            { "imet", "Radiosonde iMet", "Radiosondes", 48000, 20000, { { "403.00 MHz", 403.0e6 } },
              "InterMet iMet-1/iMet-4 (1200 Bd Bell 202 tones over FM).", []() -> std::unique_ptr<Mode> { return std::make_unique<ImetMode>(); } },
            { "dstar", "D-STAR headers", "Amateur digital", 48000, 7000, { { "145.6125 MHz", 145.6125e6 }, { "438.4875 MHz", 438.4875e6 } },
              "Callsigns from each transmission's header (MY, UR, repeaters). Voice is not decoded.",
              []() -> std::unique_ptr<Mode> { return std::make_unique<DstarMode>(); } },
            { "lora_125", "LoRa, 125 kHz", "Meters and sensors", 125000, 125000,
              { { "868.10 MHz (LoRaWAN)", 868.1e6 }, { "868.30 MHz (LoRaWAN)", 868.3e6 }, { "868.50 MHz (LoRaWAN)", 868.5e6 }, { "433.175 MHz", 433.175e6 } },
              "LoRa packets: spreading factor, sync word (LoRaWAN, Meshtastic or private), length and airtime. Contents are not decoded.",
              []() -> std::unique_ptr<Mode> { return std::make_unique<LoraMode>(125000.0); } },
            { "lora_250", "LoRa, 250 kHz (Meshtastic)", "Meters and sensors", 250000, 250000, { { "869.525 MHz (Meshtastic EU)", 869.525e6 } },
              "Meshtastic's default (LongFast) uses SF11 at 250 kHz.", []() -> std::unique_ptr<Mode> { return std::make_unique<LoraMode>(250000.0); } },
            { "lora_500", "LoRa, 500 kHz", "Meters and sensors", 500000, 500000, { { "869.525 MHz", 869.525e6 } },
              "LoRa at 500 kHz bandwidth.", []() -> std::unique_ptr<Mode> { return std::make_unique<LoraMode>(500000.0); } },
            { "gps", "GPS L1 satellites", "Satellites", 2048000, 2000000, { { "1575.42 MHz", 1575.42e6 } },
              "Which GPS satellites are heard and how strongly. Needs an active GPS antenna (turn on the bias-tee) and 2.048 MS/s or more.",
              []() -> std::unique_ptr<Mode> { return std::make_unique<GpsMode>(); } },
            { "dab", "DAB ensemble and stations", "Broadcast", 2048000, 1600000,
              { { "11D 222.064 MHz", 222.064e6 }, { "12B 225.648 MHz", 225.648e6 }, { "12C 227.360 MHz", 227.360e6 }, { "11B 218.640 MHz", 218.640e6 } },
              "Names of the multiplex and its stations, from the Fast Information Channel. Audio is not decoded.",
              []() -> std::unique_ptr<Mode> { return std::make_unique<DabMode>(); } },
            { "iridium", "Iridium bursts", "Satellites", 250000, 250000, { { "1626.27 MHz (ring alert / simplex)", 1626.27e6 } },
              "Measures Iridium's 25 kBd QPSK bursts (length, rate, offset). Contents are not decoded. Needs an L-band antenna.",
              []() -> std::unique_ptr<Mode> { return std::make_unique<PskBurstMode>("Iridium", 250000.0, 25000.0, false, 4); } },
            { "inmarsatc", "Inmarsat-C carrier", "Satellites", 9600, 5000, { { "1537.70 MHz", 1537.70e6 } },
              "Checks an Inmarsat-C land-station carrier: 1200 Bd BPSK, its offset and strength. Messages (SafetyNET) are not decoded. Needs an L-band patch.",
              []() -> std::unique_ptr<Mode> { return std::make_unique<PskBurstMode>("Inmarsat-C", 9600.0, 1200.0, true, 2); } },
            { "hfdl", "HFDL bursts", "Aviation", 12000, 3000, { { "8.942 MHz", 8.942e6 } },
              "Measures HFDL's 1800 Bd PSK bursts. Tune the VFO onto the signal (1440 Hz above the USB dial). Needs HF reception.",
              []() -> std::unique_ptr<Mode> { return std::make_unique<PskBurstMode>("HFDL", 12000.0, 1800.0, false, 0); } },
            { "hrpt", "NOAA HRPT", "Satellites", 2400000, 2400000, { { "1698.0 MHz (NOAA-19)", 1698.0e6 }, { "1707.0 MHz", 1707.0e6 } },
              "High-resolution NOAA pictures (AVHRR channel 2), saved as utility/hrpt_*.png. Needs a dish or helix that tracks the satellite.",
              []() -> std::unique_ptr<Mode> { return std::make_unique<HrptMode>(); } },
        };
        return m;
    }

    int modeIndex(const std::string& id) {
        const auto& m = modes();
        for (int i = 0; i < (int)m.size(); i++) {
            if (id == m[i].id) { return i; }
        }
        return -1;
    }
}
