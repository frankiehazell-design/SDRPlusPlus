#include "modes.h"
#include "tones.h"
#include "afsk.h"
#include "nav.h"

namespace util {
    template <class M>
    static std::unique_ptr<Mode> mk() { return std::make_unique<M>(); }
    static std::unique_ptr<Mode> mkLoc() { return std::make_unique<IlsMode>(false); }
    static std::unique_ptr<Mode> mkGs() { return std::make_unique<IlsMode>(true); }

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
