# Signal identification and digital decoders: design

This fork adds two features to SDR++:

1. **Signal Identifier**: finds active signals in the spectrum and labels what they probably are (TETRA, ACARS, DMR, POCSAG, AIS, NFM voice, AM voice, WFM broadcast, and so on).
2. **Digital decoders**: new decoder modules (ACARS first, then TETRA) next to the analog demodulators SDR++ already has.

## What already exists

The stock `radio` module already demodulates **WFM, NFM, AM, USB, LSB, DSB, CW and RAW**. The stock decoder modules cover pager (POCSAG/FLEX), M17, Meteor, weather satellites, DAB, ATV and VOR. New work should be digital decoders and the identifier, not analog demodulation.

SDR++ is plugin based. Each feature below is a separate module under `decoder_modules/` or `misc_modules/`, built with `sdrpp_module.cmake`, with its own `OPT_BUILD_*` switch in the root `CMakeLists.txt`.

## 1. `signal_identifier` (misc module)

### Pipeline

```
HackRF IQ --> FFT (shared with waterfall) --> channel detector --> per-channel VFO --> feature extractor --> classifier --> UI list + waterfall labels
```

1. **Channel detection.** Average the FFT frames, estimate the noise floor (median per bin), and flag bins that are more than N dB above it. Merge neighbouring bins into a candidate signal with a centre frequency, an occupied bandwidth (-20 dB points) and an SNR.
2. **Channelise.** For each candidate, open a temporary VFO (`sigpath::vfoManager`) at roughly 2x its bandwidth to get its own IQ stream. Limit the number of VFOs open at once to save CPU.
3. **Feature extraction** (per channel, about 100 to 500 ms of IQ):
   - occupied bandwidth and spectral shape (flat-top or peaked)
   - envelope variance: about 0 for constant-envelope signals (FM, FSK, MSK), high for AM and linear PSK
   - instantaneous-frequency histogram: 2 peaks means 2-FSK, 4 peaks means 4-FSK (DMR, P25, dPMR)
   - phase-difference histogram: peaks at ±45° and ±135° mean π/4-DQPSK (TETRA)
   - symbol rate, from the spectral line of `|x|^2` or the squared frequency discriminator
   - burst and timing structure (TDMA slots: TETRA 14.17 ms, DMR 30 ms)
   - an AM-demodulated subcarrier check for ACARS (MSK tones at 1200 and 2400 Hz)
4. **Classifier.**
   - **Phase 1, rule based.** The rules are easy to explain and need no training data.
   - **Phase 2, machine learning.** A small CNN takes the IQ or a spectrogram, runs through ONNX Runtime, and is trained on recordings made with the IQ recorder plus public datasets. The rules then become a fallback or a sanity check.
   - **Frequency prior.** Adjust the confidence using a band plan for the user's region (for example, aviation VHF 118 to 137 MHz makes ACARS and AM voice more likely).

### Starter rules

| Type | Bandwidth | Modulation and features | Rate | Where it's usually found |
|---|---|---|---|---|
| TETRA | 25 kHz | π/4-DQPSK, linear envelope, TDMA | 18 ksym/s | 380–400 MHz (emergency), 410–430 and 450–470 MHz (commercial) |
| ACARS | ~8 kHz (AM) | AM carrier carrying 2400 bps MSK (1200/2400 Hz) | 2400 bps | 129–137 MHz, e.g. 131.525, 131.725, 131.550 |
| DMR | 12.5 kHz | 4-FSK, constant envelope, 2-slot TDMA | 4800 sym/s | 136–174, 400–470 MHz |
| P25 phase 1 | 12.5 kHz | C4FM 4-FSK, continuous | 4800 sym/s | VHF and UHF |
| POCSAG | 12.5 kHz | 2-FSK ±4.5 kHz | 512/1200/2400 bps | 138–175, 450–470 MHz |
| AIS | 25 kHz | GMSK | 9600 bps | 161.975, 162.025 MHz |
| ADS-B | ~2 MHz | PPM pulses | 1 Mbps | 1090 MHz |
| NFM voice | 12.5 or 25 kHz | FM, no symbol-rate line | n/a | various |
| AM voice | 8.33 or 25 kHz | AM, speech-shaped envelope | n/a | 118–137 MHz |
| WFM broadcast | ~200 kHz | FM with stereo pilot at 19 kHz | n/a | 87.5–108 MHz |

### User interface

- A sidebar panel listing the detected signals: frequency, bandwidth, SNR, best guess and confidence. Clicking a row tunes the VFO to it.
- Labels drawn on the waterfall.
- **"Open decoder"** on a row creates the matching decoder module (ACARS, TETRA, POCSAG and so on) already tuned to that signal.

## 2. Decoder modules

### `acars_decoder` (first, because it's the simplest)

- VFO about 10 kHz wide, AM demodulation, MSK demodulation at 2400 bps (non-coherent tone detection), bit sync, then frame on the SYN SYN SOH preamble
- Parse fields: mode, aircraft registration, ack, label, block id, flight number and text, with CRC-16 checked
- Show the messages in a scrolling table, with an option to log them to a file (JSON lines)
- Reference implementations: acarsdec, and libacars for message bodies. Check each one's licence before copying code; GPL-2.0-or-later and MIT are compatible with this project's GPL-3.0.

### `tetra_decoder` (built)

- VFO 25 kHz wide at 72 kHz (4 samples per symbol). π/4-DQPSK demodulation: RRC matched filter (α=0.35), Gardner timing recovery with cubic interpolation, differential detection, carrier-offset removal from the fourth power of the phase steps, soft bits.
- Burst sync: search for the 38-bit synchronisation training sequence and confirm with the SYNC block's CRC; then follow every 510-bit slot, allowing ±2 symbols of slip and dropping lock after 20 slots without a training sequence.
- Lower MAC: descrambling, block deinterleaving, rate-2/3 depuncturing, soft Viterbi (K=5 rate-1/4 mother code), CRC-16; AACH via maximum-likelihood decoding of the (30,14) Reed-Muller code.
- **Decoded:** SYNC (MCC, MNC, colour code, TDMA time), SYSINFO (main carrier, band, duplex spacing and uplink, location area, BS service details, power limits), AACH timeslot usage (control, traffic, idle), and the encryption-mode flag of MAC-RESOURCE headers, counted as a share.
- **Deliberately not decoded:** addresses (SSIs), call set-up, short data, voice. **No decryption** of any kind. Traffic slots are skipped.
- Constants (training sequences, scrambler, interleaver, puncturing, Reed-Muller matrix, PDU layouts) follow EN 300 392-2; osmo-tetra was used as a cross-check, and no code was copied from it.
- Tests (`test/tetra_test.cpp`) build a synthetic downlink. Cell decoded reliably down to about 7–8 dB Es/N0 (about 6 dB C/N in 25 kHz); no false cells from noise. `tetra_test --wav <folder>` writes a 20 s test recording for File Source. Not yet checked against a real base station.

### `adsb_decoder` (built)

- VFO 2.5 MHz wide at 4 MHz (4 samples per µs). Magnitude, median noise floor, Mode S preamble test (pulses at 0, 1, 3.5 and 4.5 µs), then 56 or 112 PPM bits.
- CRC-24 checking: DF17/18 must pass or be fixed by a single-bit correction (only for aircraft already seen); DF11 may carry an interrogator code; DF0/4/5/16/20/21 are accepted when their address/parity matches an aircraft seen recently.
- **Decoded:** identification and callsign, airborne position (global CPR from an even/odd pair, then local), barometric altitude (12- and 13-bit, Gillham as well), ground speed, track, airspeed/heading, vertical rate, squawk, emergency status. The ICAO address gives the country of registration.
- **UI:** sortable aircraft table (emergency squawks 7500/7600/7700 highlighted in red) and a radar view with range rings, track-rotated symbols and trails. Set your receiver location in the menu for distance and bearing; positions over 600 km from it are rejected.
- Tests (`test/adsb_test.cpp`) check the published examples from *The 1090 MHz Riddle* (KLM1023, a CPR pair giving 52.2572 N 3.9194 E at 38,000 ft, and a velocity of 159 kt / 182.9° / −832 ft/min), single-bit correction, a four-aircraft synthetic scene and noise. About 96% of frames decoded at 12 dB pulse SNR and 79% at 10 dB; no aircraft from noise. `adsb_test --wav <folder>` writes an 8 s test recording at 1090 MHz. Not yet checked against real aircraft.

![ADS-B decoder](adsb-decoder-screenshot.png)

### `ais_decoder` (built)

- One VFO, 60 kHz wide at 96 kHz, centred on 162.000 MHz; both channels decoded at once (A, 161.975 MHz, at −25 kHz; B, 162.025 MHz, at +25 kHz).
- Per channel: frequency shift, 10 kHz low-pass, decimate to 48 kHz (5 samples per bit), FM discriminator, frequency-offset removal measured from the start of each burst (copes with a few kHz of HackRF error), one-bit post-detection filter, then five decoders, one per sample phase. NRZI, HDLC flags, bit de-stuffing and CRC-16 (X.25); duplicates across phases are dropped.
- **Decoded:** message types 1–3 (class A position), 4/11 (base station), 5 (static and voyage: name, callsign, IMO, type, size, draught, destination, ETA), 9 (SAR aircraft), 18/19 (class B), 21 (aids to navigation), 24 (class B static) and 27 (long range). Flag state from the MMSI. AIS-SART, MOB and EPIRB devices are highlighted.
- **UI:** sortable vessel table, a map with headings and trails, and a message log with the NMEA sentences. **NMEA output over UDP** (default 127.0.0.1:10110) for OpenCPN and other chart programs.
- Tests (`test/ais_test.cpp`) check two published sentences (a type 1 report for MMSI 371798000 and the type 5 report of EVER DIADEM), NMEA armouring and checksums, synthetic GMSK bursts on both channels with ships' own frequency errors, ±3 kHz receiver error and noise. All bursts decoded at 15 dB SNR (in 25 kHz), 84% at 12 dB; nothing decoded from noise. `ais_test --wav <folder>` writes a 20 s recording at 162 MHz. Not yet checked against real ships.

![AIS decoder](ais-decoder-screenshot.png)

### `aprs_decoder` (built)

- VFO 12.5 kHz wide (adjustable 8–20 kHz) at 48 kHz, FM discriminator, then sliding one-bit correlators for the 1200 Hz mark and 2200 Hz space tones. Three slicers with different mark/space balance (flat, pre-emphasised, de-emphasised audio), each with its own bit-clock PLL; NRZI, HDLC and CRC-16; duplicates dropped.
- **AX.25:** addresses with SSIDs, digipeater path with "has been repeated" marks, TNC2 monitor format.
- **APRS:** uncompressed and compressed positions (with and without timestamps), course/speed and altitude extensions, Mic-E (latitude from the destination, speed, course, altitude, radio-type markers removed), messages with IDs, objects and items (including killed ones), status, weather reports (wind, gust, temperature, rain, humidity, pressure), telemetry passed through.
- **UI:** quick-tune buttons for 144.800 (Europe/UK), 144.390 (North America) and 145.825 MHz (ISS); packet log with the raw TNC2 line on hover; stations table with distance and weather; map with trails.
- Receive only: nothing is gated to APRS-IS or transmitted.
- Tests (`test/aprs_test.cpp`) check examples from the APRS 1.0.1 specification (uncompressed, compressed, Mic-E, message, object, item, weather, status), a hand-encoded UK Mic-E packet, AX.25 round trips, and synthetic AFSK over FM: everything decoded with ±6 dB tone twist and a +300 ppm transmitter clock; 59/60 at 10 dB SNR (in 12.5 kHz), 18/60 at 8 dB; nothing decoded from noise. `aprs_test --wav <folder>` writes a 30 s recording at 144.800 MHz. Not yet checked against real APRS traffic.

![APRS decoder](aprs-decoder-screenshot.png)

### `radiosonde_decoder` (built: Vaisala RS41)

- VFO 12 kHz at 48 kHz, 6.5 kHz channel filter, FM discriminator with slow frequency-offset removal, half-bit smoothing, bit-clock PLL at 4800 Bd. The 64-bit frame header is searched with up to 4 bit errors, in either FM polarity.
- Frames are descrambled with the 64-byte RS41 mask, read as 320 or 518 bytes (from the frame-type byte), then repaired with **Reed–Solomon RS(255,231)** (two interleaved codewords, up to 12 byte errors each). A repaired frame is only used if the block CRCs pass; otherwise the raw frame is checked block by block.
- **Decoded:** serial number, frame counter, battery voltage, GPS week and time (shown in UTC), ECEF position and velocity converted to latitude, longitude, altitude, climb rate, ground speed and heading; satellite count. Burst is detected when the sonde falls well below its highest point.
- **Not decoded yet:** temperature, humidity and pressure, which need the calibration data spread over 51 sub-frames; ozone and other extra sensors (XDATA).
- **UI:** the latest sonde's details, distance, azimuth and elevation from your location, an altitude plot, and a map of the flight path coloured by altitude.
- Frame constants (scrambling mask, header, block layout, CRC) were checked against rs1729's open-source RS41 decoder; no code was copied. Reed–Solomon parameters (GF(2^8) with 0x11D, first root α^0) are the commonly documented ones; if they were wrong, frames would still be decoded through the block CRCs, just without repair.
- Tests (`test/sonde_test.cpp`) check Reed–Solomon (all codewords with up to 12 errors corrected; nothing miscorrected beyond that), ECEF conversion, GPS time, and synthetic GFSK frames: position within 1 cm and velocity within 1 cm/s, both FM polarities, a 1.5 kHz offset, 12 bit errors per frame repaired, every frame decoded down to 8 dB SNR (in 12 kHz), and nothing from noise. `sonde_test --wav <folder>` writes a 30 s recording at 403.000 MHz. Not yet checked against a real sonde.

![Radiosonde decoder](radiosonde-decoder-screenshot.png)

### `dmr_decoder` (built: DMR, dPMR, NXDN metadata)

- **Metadata only.** It shows who is calling whom and when. It never decodes voice: AMBE+2 is patent-encumbered and is not in this fork. It never decrypts: encrypted calls are only marked "encrypted".
- **Your responsibility.** The menu shows a notice, and nothing is decoded until you tick "I understand and accept". In the UK, the Wireless Telegraphy Act 2006 makes it an offence to use or pass on the content of messages you are not authorised to receive.
- **Signal chain:**
  - VFO: 12.5 kHz wide, sampled at 48 kHz.
  - Two FM discriminators, each with a root-raised-cosine matched filter: one at 4800 symbols/s (DMR, NXDN96) and one at 2400 symbols/s (dPMR, NXDN48).
  - Sync search: normalised correlation against the known sync words. Gain and offset are estimated from the sync itself.
- **DMR, Tier I/II:**
  - **Sync words:** base station, mobile and direct-mode (TS1/TS2).
  - **Timeslot:** from the CACH TC bit on repeaters, or from the direct-mode sync word.
  - **Coding used:** slot type with Golay(20,8); BPTC(196,96) with iterative Hamming correction; full link control checked with RS(12,9) (header and terminator masks); CSBK and data headers checked with CRC-CCITT and their masks.
  - **Decoded:**
    - colour code
    - group (talkgroup) and private calls, with source and destination IDs, from the voice header, the terminator, or the embedded LC when you join mid-call (late entry)
    - emergency flag
    - encryption, from the privacy bit, the PI header or the EMB PI bit
    - CSBK names (preamble, aloha, call alert, …)
    - data headers (type, source and destination)
  - **Not decoded:** voice, Tier III trunking details, data payloads.
- **dPMR:**
  - FS1 and FS2 frame sync.
  - The control channel (CCH): descrambled, deinterleaved, CRC-7 checked. The called and own IDs are rebuilt from the frame pair and shown in 7-digit dialling form.
  - Scrambled calls (version 3) are flagged.
- **NXDN48 and NXDN96:**
  - Frame sync word.
  - LICH: descrambled with the PN9 sequence, parity checked. It gives the channel type (control, traffic, direct), function and direction.
  - Two consistent frames are needed before NXDN is reported.
  - Unit and group IDs are not decoded yet: they need the convolutional decoder for SACCH/FACCH.
- **Rejecting noise:**
  - A DMR data burst counts only if its BPTC block is consistent and its RS or CRC check passes.
  - A voice sync counts only when the next superframe's sync arrives 360 ms later.
- **UI:**
  - "On air now": active call per timeslot.
  - "Heard": radios and talkgroups, with call counts and an encrypted flag.
  - Event log: time, protocol, slot, colour code, event, from, to, details.
- **Sources and checks:**
  - Coding facts came from ETSI TS 102 361 as documented in the open-source dmr_utils3 and DSD-FME projects. No code was copied.
  - Golay(20,8) matches the published value for 0x01.
  - The RS(12,9) codeword is checked to vanish at α, α², α³.
  - For the dmr_utils3 test vector we compute masked parity `DA D4 5A`. That file's comment says `DA 4D 5A`, which looks like a swapped nibble.
  - The dPMR CCH layout (scrambler, interleaver, Hamming data positions) is the least certain part. The decoder tries both common conventions and relies on CRC-7.
- **Tests** (`test/dmr_test.cpp`):
  - Coding round trips and error correction.
  - A repeater with a TS1 group call and TS2 CSBK/data header.
  - Late entry into an encrypted private call.
  - A direct-mode emergency call.
  - NXDN48/96 and dPMR calls.
  - 20 s of noise with no detections.
  - DMR call header decoded 10/10 at 9 dB SNR (in 12.5 kHz) and 9/10 at 6 dB.
  - `dmr_test --wav <folder>` writes a recording at 439.000 MHz.
  - Not yet checked against real DMR, dPMR or NXDN transmissions.

![DMR decoder](dmr-decoder-screenshot.png)

### `ism_decoder` (built: 433/868 MHz OOK sensors and remotes)

- **VFO:** 200 kHz wide at 250 kHz. Every device inside it is heard, and its frequency is measured from the carrier phase.
- **Quick-tune:** 433.92 MHz, 868.3 MHz and 315 MHz.
- **Pulse detector:**
  - Power is averaged over 64 µs and compared with a tracked noise floor. A pulse starts 6 dB above the floor (adjustable).
  - Inside a packet, both edges are timed at half the pulse power, so pulse and gap widths come out true.
  - A 12 ms silence ends a packet.
- **Pulse analyser** (like rtl_433's `-A`):
  - Clusters the pulse and gap widths and decides the coding: **PWM**, **PPM** or **Manchester**.
  - Splits the packet into rows at sync gaps.
  - Shows each row as bits in hex. Unknown devices are therefore still useful to look at.
- **Devices decoded** (a message must repeat at least twice to count):
  - **Nexus-TH** and compatible weather sensors: ID, channel, temperature, humidity, battery.
  - **Prologue** sensors.
  - **EV1527 / PT2262**-style remotes, doorbells, and PIR or door sensors: 20-bit device code and 4 data bits.
  - The formats follow public descriptions of these devices. No rtl_433 code was used.
- **Not yet:** FSK sensors (many 868 MHz devices) and more device formats.
- **UI:**
  - Devices table: model, ID, channel, temperature, humidity, battery, frequency, times seen.
  - Packet log with coding, timings and rows of bits.
- **Tests** (`test/ism_test.cpp`):
  - Each format decodes, including a Manchester message that starts with 0 and ends with 1.
  - Frequency offset is measured to within 2 Hz.
  - Two devices in quick succession are both decoded.
  - 20 s of noise gives no packets.
  - Nexus decodes 20/20 at every SNR tried, down to 6 dB in 250 kHz, with no wrong readings.
  - `ism_test --wav <folder>` writes a 1 MHz recording at 433.92 MHz with four devices.
  - Not yet checked against real devices.

![ISM decoder](ism-decoder-screenshot.png)

### `apt_decoder` (built: NOAA APT images)

- **Signal chain:**
  - VFO: 40 kHz wide at 48 kHz.
  - FM discriminator.
  - The 2400 Hz subcarrier is mixed to 0 Hz and low-passed at 2.1 kHz. Its envelope is resampled to 4160 pixels/s.
- **Line sync:**
  - Sync A (7 cycles at 1040 Hz) is found by correlation.
  - Each line is measured between successive syncs and stretched to exactly 2080 pixels, which absorbs Doppler shift and clock error.
  - A new lock counts only when sync A repeats one line later and sync B sits half a line after it. Noise therefore never draws lines.
  - Once locked, it carries on through up to 8 noisy lines.
- **NOAA ended APT in 2025.** For that reason the decoder also reads **FM-demodulated audio WAVs** (16-bit, any sample rate, mono or stereo). Most archived NOAA passes are in this form, typically 11025 Hz. The WAV is decoded on a background thread into the same image.
- **UI:**
  - Tune buttons for NOAA 15, 18 and 19.
  - The image is shown as both channels, channel A (visible) or channel B (infrared).
  - Black and white levels are set automatically from the 0.5% and 99.5% points.
  - "Rotate 180" for northbound passes.
  - "Save PNG" writes to `<root>/apt/`.
- **Not done:** calibration from the telemetry wedges, colour or false-colour enhancement, map overlays.
- **Tests** (`test/apt_test.cpp`):
  - Synthetic APT with the real line layout (syncs, minute markers, wedges, two channels), AM then FM.
  - Every line matches the source scene (correlation above 0.98) at 25, 14 and 10 dB, and at ±500 ppm clock/Doppler error, with sync B aligned in every line.
  - An 11025 Hz audio WAV decodes the same way.
  - 20 s of noise draws no lines.
  - PNG output checked.
  - `apt_test --wav <folder>` writes a 3-minute recording at 137.100 MHz.
  - Not yet checked against a real recording.

![APT decoder](apt-decoder-screenshot.png)

### Gap-filling update (December 2026)

- **NXDN call IDs.** `dmr_decoder/src/dmr/nxdn.cpp` adds the NXDN channel coding: PN9 descrambling, the K=5 rate-1/2 convolutional code (generators 0x19/0x17, four tail bits) with a hard-decision Viterbi, the SACCH (12/10 puncture, 5x12 interleave, CRC-6) and FACCH1 (4/3 puncture, 9x16 interleave, CRC-12) paths, and the layer-3 VCALL/TX_REL messages. Traffic-channel frames now report source and destination unit IDs, group or private, emergency and cipher type (scrambler/DES/AES flagged, never decrypted). A call heard only in the SACCH superframe (late entry) is believed once two superframes agree, because CRC-6 alone passes about 1 random segment in 64. Interleaver tables, polynomials and CRC registers follow the open DSD-FME decoder; they are checked only against our own encoder so far, not a real NXDN radio.
- **Tyre-pressure sensors (TPMS).** `ism_decoder/src/ism/tpms.cpp` tries FSK bursts that no weather-sensor format claims: Citroen/Peugeot, Hyundai/Kia (VDO), Renault, Ford, Toyota, BMW/Audi and Kia, from rtl_433's layouts and checks. The sensor ID is shortened to its last 3 hex digits; it shows the make and the pressure. Tests use generated frames for each make, plus a corrupted one that must be dropped.
- **FSK sensors.** `ism_decoder/src/ism/fsk.cpp` runs beside the OOK detector: power-gated bursts, FM discriminator, tone slicing at the 10/90% points, bit period from the shortest common run, then the `AA..2DD4` sync. Formats: Fine Offset WH31E/WH31B (CRC-8 0x31 + sum; checked against a published message), LaCrosse TX29/TX35 IT+ (layout from memory: unverified), Bresser 5-in-1 (inverted copy) and 6-in-1 (LFSR-16 digest + sum). Tests: 20/20 WH31E at 9 dB, 10/20 at 6 dB, no readings from noise or OOK carriers.
- **RS41 weather data.** `radiosonde_decoder/src/sonde/ptu.cpp` collects the 51 calibration fragments (CRC-checked), then turns the PTU counts into temperature (reference-resistor ratio and calibration polynomial), humidity (capacitance, pressure and sensor-temperature corrections, Hyland-Wexler saturation ratio) and pressure (RS41-SGP sensor, otherwise the standard atmosphere at the GPS altitude, labelled as estimated). Formulas follow the open rs1729 decoder; the test uses synthetic calibration, so real-sonde accuracy is still to be confirmed.
- **APT calibration and false colour.** The decoder finds the 128-line telemetry frame (wedges 1-9 correlated against the staircase), maps each channel through the wedge staircase (piecewise linear, removes detector non-linearity), names the AVHRR channel from wedge 16, and offers a "False colour (A + B)" view and colour PNG. Test: calibration error 0.0005 directly and 0.004 through the radio path.

### Band scanner and band map (`signal_identifier`)

- **What it does:** steps the receiver across a range (for example 87.5–108 MHz, or 25–1700 MHz for everything), runs the identifier at each step, and builds a **Band Map** of every signal it has seen: frequency, width, best SNR, label, how often it was heard and when.
- **Steps:** each window uses the middle 80% of the sample rate. Odd sweeps are shifted half a step, so a signal that sat on a window centre (the DC spike) is seen clear of it next time. Signals within 3 kHz of the centre are ignored, as is the spike itself.
- **Merging:** detections within max(3 kHz, half the signal's width) are the same signal. The most confident label is kept, and a label a decoder backs up wins ties.
- **Band Map window:**
  - An overview strip of bars sized by SNR and coloured by group (decoder, voice, digital, carrier, unknown); click a bar to tune.
  - A filter box and a "hide carriers and unsure" option.
  - A sortable table with Go / Listen / Decode buttons per signal.
  - Export to `<root>/bandmaps/bandmap_*.csv`.
- **Presets:** FM broadcast, airband, VHF 2 m and marine, UHF 380–470, ISM 433, everything.
- **Test:** a synthetic 386–394 MHz scan with TETRA, DMR, NFM and POCSAG (one sitting on a window centre) plus DC spikes. Every signal gives exactly one entry with the right label, with no spike or phantom entries, and the CSV export works.

### `text_decoder` (built: CW, RTTY, PSK31)

- **Front end:** a 3 kHz VFO at 8 kHz. A tone finder locks onto the strongest tone, and decoding runs only while locked, so noise never prints. On lock, the buffered audio is replayed so the first characters aren't lost.
- **CW:**
  - Envelope from an 80-sample boxcar at 1 kHz.
  - On/off thresholds from the 25th and 90th percentiles of the last 2 s.
  - Adaptive speed (15–200 ms dots). A silent pass first learns the speed, so the first character is right.
- **RTTY:**
  - Mark and space correlators, with start-bit timing.
  - ITA2 letters and US-TTY figures.
  - Baud rates 45.45, 50, 75 and 100; shifts 170, 425, 450 and 850 Hz; a reverse option.
- **PSK31:** differential BPSK detection, symbol timing from 32 energy bins, fine frequency tracking, and Varicode (table checked against the published list).
- **Tests:**
  - CW at 12, 20 and 30 WPM, and a 15→28 WPM speed change.
  - RTTY in four configurations.
  - PSK31 off-centre.
  - Character errors at 6 dB SNR (3 kHz): 0% for all three. At 3 dB: CW 30%, RTTY 11–20%, PSK31 15%.
  - Noise prints nothing.
  - `text_test --wav` writes a 14.080 MHz recording.
- **Receivers:** HF needs a receiver that covers it (HackRF, or RTL-SDR in direct sampling or with an upconverter).

### `image_decoder` (built: SSTV and weather fax)

- **Front end:** 48 kHz IQ, USB (HF) or FM (VHF, for example the ISS on 145.800 MHz). The audio is followed as an instantaneous frequency (1500 Hz = black, 2300 Hz = white).
- **SSTV:**
  - VIS code detection (even parity).
  - Modes: Martin 1/2, Scottie 1/2/DX, Robot 36, PD 50/90/120/160/180/240.
  - Line syncs are found on their falling edge. A least-squares fit through the syncs measures the slant (transmitter clock error, in ppm) and straightens the picture.
  - "Start now" decodes without a VIS code.
- **Weather fax (HF fax):**
  - Start tone (300 Hz) and stop tone (450 Hz).
  - Phasing lines set the left edge; 60/90/120/240 LPM; manual slant correction.
- **Output:** pictures are saved as PNG to `<root>/sstv` or `<root>/wefax`.
- **Tests:**
  - Every SSTV mode family, with clock errors up to ±120 ppm (the measured slant is within 1–2 ppm). Typical pixel error is 5–19/255 at 12–20 dB.
  - Fax at 20 dB and at 10 dB with +50 ppm.
  - No false starts from noise.
  - `image_test --wav` writes ISS-style SSTV and HF fax recordings.

### `dsc_decoder` (built: marine VHF DSC, channel 70)

- **Standard:** written from ITU-R M.493-16 (Annex 1).
  - FM carrying 1200 bit/s FSK: 2100 Hz is B (0) and 1300 Hz is Y (1).
  - 10-bit characters: 7 information bits sent least significant first, then 3 check bits giving the count of B bits.
  - Each character is sent twice (DX and RX, four characters apart). Phasing is DX 125 against RX 111…104.
  - Even-parity error-check character.
- **Receiver:**
  - The FM discriminator feeds two one-bit tone correlators.
  - Bit timing is steered only by clean tones, so a noise burst can't slip it.
  - Character sync comes from phasing patterns (DX-RX-DX or RX-DX-RX).
  - A character that fails its check bits is taken from its repeat. A call with a character lost in both copies is shown with "ECC BAD".
- **Decodes:**
  - Calls: distress (nature, position, UTC time); distress acknowledgements and relays (the ship in distress); all-ships, individual, group and geographic-area calls (category, telecommands, proposed channel).
  - MMSI numbers with their country (from the first three digits), coast stations and groups.
- **UI:**
  - Tune button for 156.525 MHz.
  - Calls table, newest first; red for distress, orange for urgency, yellow for safety.
  - Log to `<root>/dsc/dsc_log.csv`.
- **Tests:**
  - The code table matches ITU Table A1-1.
  - Five call types decode.
  - +100 ppm clock error.
  - A 25 ms noise burst is repaired from the repeats.
  - 20/20 calls at 9 dB CNR (16 kHz), 7/20 at 6 dB, never a wrong call with a good ECC.
  - 60 s of noise gives nothing.
  - `dsc_test --wav` writes a 156.525 MHz recording.
- **Not done:** MF/HF DSC (100 Bd), and checking against a real recording.

### `vdl2_decoder` (built: VDL Mode 2 aircraft datalink)

- **Layers:** D8PSK at 10 500 symbols/s, then scrambler, header FEC, Reed-Solomon RS(255,249) with block interleaving, HDLC, and AVLC frames. ACARS inside AVLC (`FF FF 01` prefix) is parsed and CRC-checked with the ACARS decoder's own block parser.
- **Sources:** the parameters (sync sequence, Gray mapping, header parity matrix, scrambler seed and polynomial, RS field 0x187 with first root 120, short-block parity counts, address packing) follow the open-source dumpvdl2 decoder. The ICAO text itself was not available, so they have only been checked against our own encoder.
- **Receiver:**
  - A 10 kHz low-pass at 105 kS/s.
  - A 15-symbol differential correlator on the synchronisation sequence. It needs signal across the whole window, so burst edges can't fake a match, and it waits a symbol and a half for the true peak.
  - The frequency offset comes from the correlator phase.
  - Per symbol: differential detection with frequency tracking, and Gardner timing.
- **UI:**
  - Channel list (136.975 common; 136.875, 136.775, 136.725 and 136.825 regional).
  - Message table: aircraft ICAO address, up/down direction, registration and flight, ACARS label and meaning, text and level.
  - Counts of aircraft and ground stations; "ACARS only" filter.
  - Log to `<root>/vdl2/vdl2_log.csv`.
- **Tests:**
  - RS corrects 3 errors, and erasures plus errors in shortened blocks.
  - Every single-bit header error is fixed.
  - The AVLC FCS rejects corruption.
  - A 3-frame, 2-block burst at ±2500 Hz and ±100 ppm.
  - Es/N0 24/22 dB: 100% of frames; 20 dB: 97%; 18 dB: 11%. That is the limit of differential 8PSK, and real reception needs a good outdoor antenna.
  - 20 s of noise gives no frames.
  - `vdl2_test --wav` writes a 136.975 MHz recording.

### Learned classifier

`signal_identifier/src/sigid/learned.cpp` is a small neural network (19 measurements, 32 tanh hidden units, 11 outputs) that names the modulation family: CW, AM, NFM, WFM, 2FSK, 4FSK, GMSK, pi/4-DQPSK, QPSK, SSB, OOK. Three measurements were added for it (envelope kurtosis, frequency kurtosis, spectral flatness). `test/sigid_train.cpp` generates randomised signals of each family (baud rate, deviation, filter roll-off, level, offset), runs them through the real Analyzer and writes `model_weights.h`. Retrain with:

```
sigid_train 400 src\sigid\model_weights.h
```

Held-out accuracy is 99.9% and 97.4% on weaker signals with an unseen seed, but all of it is synthetic: expect lower figures on real signals until it is retrained with recordings. The rules still choose the protocol (frequency, symbol rate); the model adds "[model: 4FSK 97%]" to the details, raises confidence when it agrees, lowers it when it strongly disagrees, and labels signals the rules could not (for example "QPSK digital", "SSB voice", "OOK bursts").

### Real-signal testing (December 2026, RTL-SDR in the UK)

Each decoder's code was fed IQ recorded off air, channelised the way an SDR++ VFO does it:

- TETRA: 4 carriers locked, about 1,200–1,400 good blocks each and at most 1 failure. Cell information is consistent across carriers (a secondary carrier names the main carrier of the same cell).
- DMR: 95 events in 30 s from a beacon (185 ms bursts every 1.9 s), metadata only.
- ADS-B: 49 CRC-checked extended squitters from 2 aircraft in 30 s.
- ISM 433: a few unknown FSK and OOK bursts, no known sensors nearby.
- VDL2, ACARS and AIS: nothing strong enough to decode at this site. Airband bursts stayed under 9 dB even at full gain. No false messages came out of the noise.

The band survey found three identifier mistakes, now fixed and covered by tests:

- **RTL-SDR spurs**: the dongle's 28.8 MHz crystal puts carriers on exact multiples of 4.8 MHz (120.0, 388.8, 403.2, 417.6, 432.0, 446.4, 456.0, 460.8 MHz). They were labelled "AM voice"; narrow carriers there are now "Carrier / CW, possibly the receiver's own spur". Narrow AM-like carriers outside the airband are carriers, not voice.
- **Bursty signals**: a DMR beacon on for only part of the analysis window looked amplitude-modulated (envelope measured across the gaps), so it came out as "pi/4-DQPSK". Features are now measured over the longest stretch where the signal is on, when it is on for less than 80% of the window.
- **Wide-shift FSK pagers**: a weak 1600 Bd ±4.8 kHz pager appeared as two narrow "AM" signals, one per tone. Pairs of narrow signals 2.5–12.5 kHz apart are now also tried as one channel, and kept merged only if that classifies as FSK. At low SNR, a discriminator symbol line with no carrier now goes to the FSK rate rules (FLEX at 1600 Bd).

Both of the questions left open here were answered later: the scanner now waits for bursts (see "Scanner: waiting for bursts"), and the 382–385 MHz cluster turned out to be broadband interference, not transmitters (see "Second real-signal round").

### FLEX pager decoding (`pager_decoder`, FLEX protocol)

`pager_decoder/src/flex/flex.cpp` is a FLEX receiver that decodes metadata only: frame headers (cycle, frame, speed) and, for each page, capcode, message type and length in words. Message text is never decoded.

- It handles all four speeds: 1600/3200 bps at 2 levels and 3200/6400 bps at 4 levels.
- Each frame header and data word is checked with BCH(31,21) plus parity, with soft-decision retries on the least reliable bits.
- For 2-level frames, the tone frequencies are measured from each frame's own sync.
- The Signal Identifier opens it with FLEX selected (a new module interface, `PAGER_IFACE_CMD_SET_PROTOCOL`).

Checked on air (UK, 153.025 MHz, 1600 bps 2-level, about 6 dB SNR):
- The bit order, polarity, frame header and block layout all match: the frame numbers count up by one every 1.875 s, and the cycle matches the clock time.
- The network only sent idle frames in the recorded minute. In those the transmitter is on for about 300 ms (sync, header and the first 160 ms data block), then off.
- The decoder reads 25 of the 31 frame headers in the recording, and in SDR++ it shows the same frames.

Test (`test/flex_test.cpp`):
- 2000 words: 1 and 2 errors are always corrected, and 3 errors are always detected.
- All four speeds decode every page's capcode, type and length.
- A simulated network at 3.2 kHz deviation whose transmitter switches off after block 0 gives every page with no false pages down to 5 dB.
- 60 s of noise gives nothing.

A later 15-minute recording (same network, about 6 dB) gave 202 frame headers and **7 real pages**: 5 alphanumeric (12–46 words), 1 numeric (2 words) and 1 with a failed vector check, so the address, vector and length decoding now has an on-air check too. Header success was lower than in the first recording (202 of about 480 frames) because the signal was weaker that day.

Not verified on air: the faster speeds and long addresses.

### POCSAG (`pager_decoder`, rebuilt)

The original POCSAG code had no error correction, its speed selector did nothing, and it wrote message text to the log. `pager_decoder/src/pocsag/pocsag.cpp` replaces it:

- It searches 512, 1200 and 2400 baud at once and shows which speed it found.
- Codewords get BCH(31,21) correction (the same code as FLEX, so it reuses the FLEX coder) with soft-decision retries.
- A sync is only accepted after a real preamble, which keeps noise from producing junk batches.
- Its tone frequencies are measured from the sync, and it follows timing drift from batch to batch.
- It shows metadata only: capcode, function, message length in codewords and speed. Message text is never decoded or logged.

Test (`test/pocsag_test.cpp`):
- The standard sync and idle words are valid codewords.
- 1 and 2 bit errors are corrected.
- All three speeds decode every page, including with inverted tones.
- All 20 pages come through, with none wrong, down to 5 dB.
- 120 s of noise gives no pages.
- A batch of random words between two good sync words (heavy fading) gives no junk pages; without the batch gate below it gave 22 from 10 such batches.

**Checked on air (December 2026):** a POCSAG network at 153.350 MHz. In 5 minutes: 9 transmissions at both 1200 and 2400 Bd, 18 batches, 222 of 288 codewords readable, 112 pages, almost all tone-only alerts (a network that mostly calls pagers without a message). Some batches had 12 codewords needing no correction at all, which noise practically never produces.

That recording also showed a weakness. Correcting up to 2 errors accepts about a quarter of all random 32-bit words, and half of those look like addresses. So the weak last batch of a fading transmission (5 or 7 of 16 words readable) turned its noise into "tone only" pages. Now a batch needs at least 10 of its 16 codewords readable before any pages are taken from it; the 3 such batches in the recording are skipped and counted.

### Scanner: waiting for bursts, and watch mode

A fixed short dwell misses signals that send every few seconds (pagers, DMR beacons, data bursts).
- The scanner still takes its base passes at each step.
- It then stays for up to "Wait for bursts" extra passes (default 8) if signals came or went in the last pass, or if a signal seen at that step on an earlier sweep hasn't shown up yet on this visit.
- In a simulation (a 0.3 s burst every 2 s, a 0.25 s pass, a visit every 15 s), visits catch the pager 42% of the time with the fixed dwell and 100% when waiting for bursts.
- On air (four sweeps of 144-163 MHz), the 153.025 MHz FLEX network was mapped in 2 of 4 sweeps with the fixed dwell and 3 of 4 when waiting for bursts. The first sweep can't know to wait.

"Watch here" stays on the current view and adds everything that transmits to the band map, for as long as it runs.

### Classifier retrained with real signals

`test/real_features.csv` holds Analyzer measurements of known signals recorded off air:
- 4 TETRA carriers;
- a DMR beacon (during its bursts);
- the FLEX network.

`sigid_train 400 src\sigid\model_weights.h test\real_features.csv` adds the first 70% of each recording to the training set (weighted 5 times) and tests on the rest.

| Held-out real signal | Old model | New model |
|---|---|---|
| DMR 4FSK | 4/10 | 9/10 |
| FLEX 2FSK | 13/14 | 14/14 |
| TETRA | 92/92 | 92/92 |

Synthetic held-out accuracy is 99.8%, against 99.9% before.

### `beacon406_decoder` (new: COSPAS-SARSAT 406 MHz distress beacons)

First-generation 406 MHz beacons (EPIRBs on ships, ELTs on aircraft, PLBs carried by people) send a 0.44 s or 0.52 s burst about every 50 s: 160 ms of plain carrier, then 400 bit/s biphase-L phase modulation (±1.1 rad). The layout and codes follow the public specification C/S T.001 (Issue 4 Rev. 7).

- **Receiver** (`src/beacon/beacon.cpp`):
  - The VFO covers the whole 406.0–406.1 MHz band at 128 kS/s, so every beacon in it is heard.
  - 16 ms FFT frames find a carrier that appears out of quiet and stays steady for 48 ms (10 dB above the noise in one 62.5 Hz bin).
  - The carrier frequency is measured from the unmodulated lead-in. The phase reference is the signal averaged over 8 whole bits: biphase-L averages to the residual carrier, so slow drift is followed.
  - Bit timing and polarity come from the 24 known bits at the start (15 ones, then the frame sync); the self-test frame sync is recognised too.
  - BCH(82,61) corrects up to 3 errors in the first protected field and BCH(38,26) up to 2 in the second. A correction is only believed if every bit it changes was among the least certain third of the block, which stops noise being "corrected" into a message.
- **Decoded:**
  - The 15-hex beacon ID, with the position bits at their defaults as the specification requires, so it does not change as the beacon moves.
  - Country (ITU MID), protocol, beacon type (EPIRB, ELT, PLB, ship security, RLS, ELT(DT)), and the identity where it is a number (MMSI, 24-bit aircraft address, type-approval and serial numbers).
  - Position from the standard (to 4 seconds of arc), national (4 seconds), user-location (4 minutes), RLS and ELT(DT) (30 minutes, coarse) protocols, with the source (internal or external GNSS) and whether a 121.5 MHz homing transmitter is fitted.
  - Self-test bursts and test-coded beacons are marked as such; anything else is shown in red as a possible alert.
- **UI:** a tune button, carrier and message counts, a table (time UTC, kind, 15-hex ID, country, protocol and identity, position, frequency, bits corrected), and a CSV log in `beacon406/beacon_log.csv`. A note reminds that real alerts are already being handled by the rescue services.
- **Tests** (`test/beacon_test.cpp`):
  - The specification's worked examples: the BCH-1 code of its sample message, the BCH-2 code of its sample position, and its 15-hex ID `ADCD0 08004 40401`.
  - 1–3 errors in the first field and 1–2 in the second always corrected.
  - Standard location position decoded to within 4 seconds of arc; the 15-hex ID is the same wherever the beacon is.
  - Short and long bursts at different frequencies, two beacons overlapping in time, and an inverted spectrum all decode.
  - 20 bursts per level: all 20 down to 10 dB Eb/N0, 17/20 at 7 dB, never a wrong message.
  - 60 s of noise with a steady carrier and a keyed carrier: nothing.
  - In SDR++ (File source playing `beacon_test --wav`): every burst decoded as it looped, with the right kind, ID, country, position and frequency.
- **Not yet checked on a real beacon**: none was heard during testing, which is normal. Second-generation beacons (spread spectrum, from 2022) are not decoded.

![406 MHz beacon decoder](beacon406-decoder-screenshot.png)

### LoRa identification (`signal_identifier`)

LoRa sweeps its frequency linearly across its bandwidth BW in 2^SF/BW seconds and wraps from the top back to the bottom.
- The feature extractor smooths the instantaneous frequency and takes steps of 1/16 of the shortest symbol (SF7). For a chirp nearly every step rises (or falls) by the same amount, which FSK, FM voice and noise never do.
- The sweep rate and the range swept give the bandwidth (snapped to the standard LoRa values) and the spreading factor: SF = log2(BW² / rate).
- Labelled "LoRa" in the 169, 433, 868 and 915 MHz bands, "LoRa-like chirps" elsewhere, with e.g. "chirps, SF9, 125 kHz (up)". Down-chirps (inverted IQ, downlinks) are recognised too.
- Tests: SF7, SF8 (250 kHz, down) and SF9 found and labelled, SF7 and SF10 read correctly, and none of the other test scenes (voice, FM broadcast, data) is mistaken for LoRa.
- Not yet seen on air: the 868 MHz band was empty here during a 3-minute recording.

### CTCSS tones (`radio`, NFM)

The NFM demodulator now passes its audio through a small block that measures the CTCSS sub-tone, shown under the demodulator's options as "CTCSS tone: 88.5 Hz" (or "none").
- The audio is low-passed at 300 Hz (4th-order Butterworth) and averaged down to 2 kS/s, so speech and audio tones cannot fold down into the tone band; the last 1.5 s are compared with the 50 standard tones every 0.25 s.
- A tone is reported when it is at least 8 times stronger than any tone two or more places away, holds a quarter of the 60–260 Hz power, and wins twice running.
- Tests (`radio/test/subtone_test.cpp`): all 50 tones identified exactly under speech and noise, no tone from speech or noise alone, no tone from loud 750–2250 Hz audio tones (a 1750 Hz repeater access burst once showed as 250.3 Hz), 88.5 Hz still found under a 1750 Hz tone, and the tone clears when it stops.
- **DCS** (digital coded squelch) is decoded too: the 23-bit word (9 code bits, `001`, 11 Golay parity bits, sent least significant bit first at 134.4 bit/s) is read from the same 2 kS/s audio with a simple bit clock, and a code is reported once the identical word has come round three times, 23 bits apart. The panel shows e.g. "DCS: D023N (same as D047I)": every code received upside down is another code's normal word, and the two are the same signal. The word format follows common handheld radio firmware; as a check, the inverted pairs it gives are the well-known ones (023/047, 025/244, 026/464, 031/627).
- **1750 Hz tone bursts** (the UK repeater access tone) are spotted in 20 ms blocks: at least 150 ms with most of the audio power at 1750 Hz. The panel shows the burst while it lasts, then the count and how long ago the last one was.
- Tests: all 104 DCS codes read in 2 s with speech, normal and inverted; no DCS from speech, noise or CTCSS; no CTCSS reported while DCS is present (its bits have power at 67 Hz); no two codes' words are rotations of each other; 0.25 and 0.5 s bursts counted, an 80 ms blip and speech not.
- In SDR++ (File source playing a synthetic NFM recording with DCS 023 and a 1750 Hz burst every 10 s):

![NFM panel showing DCS and 1750 Hz bursts](nfm-dcs-screenshot.png)


**Real-signal check (December 2026):** 5-minute recordings of 145.7 MHz (2 m repeaters), 433.2 MHz (70 cm) and 446.1 MHz (PMR446) had no voice traffic, so CTCSS, DCS and the 1750 Hz burst detector are so far checked only on synthetic audio, including inside SDR++.

### Digital voice named by its frame sync (`signal_identifier`)

DMR, P25 Phase 1, System Fusion and NXDN96 all send 4800 symbols/s, and dPMR and NXDN48 2400, so the symbol rate alone could only say "DMR / P25". The identifier now looks for each system's frame sync word in the FM discriminator: symbols averaged over the middle half of each symbol, at 8 timing phases, scaled to the outer level and hard-decided to ±1/±3, in either polarity.
- Words: DMR (all 8), NXDN `CDF59` and dPMR (`57FF5F75D577`, `5FF77D`) as in `dmr_decoder`; P25 `5575F5FF77FF`; Fusion `D471C9634D`; D-STAR's voice sync `0x55 0x2D 0x16` (least significant bit first, 2-level, sign only).
- Guards against chance matches: words of 20 or more symbols may have one wrong symbol, shorter ones none and must be seen twice; the 4-level words are only searched in signals whose symbols are 30–70% inner levels (a 2FSK signal is all outer levels, which most of these words are made of); D-STAR needs an exact 24-bit match, and no other system's word contains its pattern.
- A sync label wins over the rules and the model (the model only comments), and DMR, NXDN and dPMR link to `dmr_decoder`. The old "YSF at 3600 Bd" rule was wrong (Fusion is 4800) and is gone.
- Tests: each system's word at its real frame spacing is named correctly (DMR, P25, Fusion, NXDN48, dPMR, D-STAR); 60 passes of random 4FSK and GMSK without a sync word give no sync label.
- On the real DMR recording (457 MHz) every pass that saw the signal now says "DMR", from its sync word, instead of "DMR / P25". The others are not yet seen on air.

### Boxes on the waterfall (`signal_identifier`)

The identifier used to label signals only on the spectrum above the waterfall. Now it also draws a box over the waterfall wherever each identified signal appeared, coloured by what can be done with it: orange has a decoder, green can be listened to, blue is other digital, grey is unsure. Each box carries a tag with the signal's type.

![Boxes on the waterfall](waterfall-boxes-screenshot.png)

- **Click a tag** to open the matching decoder, or to tune the Radio module with the right mode and bandwidth when there is no decoder. **Right click** for a menu: decode, listen, copy frequency. Hovering a tag shows its frequency, bandwidth, SNR and details. The tags on the spectrum work the same way. A click on a tag does not also move the VFO; clicks anywhere else on the waterfall tune as before.
- **Where the boxes go:** the waterfall widget now counts the lines it adds (`waterfallLinesPushed`; one line is one pixel row). The identifier notes that count at the start and end of each capture, so a box covers the rows the capture came from, not the later moment the result arrived. A signal seen in consecutive passes gets one box from its first capture to its last. Each box also remembers the centre frequency, so rows drawn before a retune keep their boxes in the right place.
- A new waterfall event, `onWaterfallRedraw`, fires after the waterfall image is drawn. `onFFTRedraw` fires before it, so anything drawn there would be covered.
- Menu option: **Boxes on waterfall** (on by default).
- Tests (`sigid_test`, "Waterfall boxes"): consecutive passes give one box, a gap starts a new one, a retune starts a new one, and boxes that have scrolled off are dropped. Checked in SDR++ with a test recording (`sigid_test --wav-tetra <folder>`) that has a TETRA base station all the time, a handset for 4.5 s and NFM voice for 3.5 s. The screenshot above is from that recording. Clicking the tags has not yet been tried by hand.

### TETRA uplinks (`signal_identifier`)

A TETRA base station (the downlink) transmits all the time. A handset (the uplink) transmits only in its own timeslot: one burst of 231 symbols (12.8 ms) in every 56.67 ms frame of 4 slots, or 2–3 slots back to back when sending data. The identifier now times every burst in the capture: how many there are, their median length and the median spacing between their starts (`burstCount`, `burstOnSec`, `burstPeriodSec`). Bursts that repeat every 56.7 ms (±1.5 ms), last 1–3 slots and sit in a 12–32 kHz channel are labelled **TETRA uplink**:

- 95% when the burst is also π/4-DQPSK at 18 kBd in a TETRA band; less when only the timing matches.
- The details give the burst length, how many slots it fills, and where the handset's base station probably is. Downlinks are 10 MHz up in the 380–470 MHz bands (UK Airwave: uplink 380–385, downlink 390–395 MHz), and 45 MHz up at 870–876 MHz.
- DMR's TDMA bursts (27.5 ms every 60 ms) are told apart by their spacing. A handset in direct mode (DMO, talking handset to handset) uses the same timing, so it is labelled the same.
- No decoder is offered: `tetra_decoder` decodes downlinks.
- Not yet seen on air: 5 minutes at 379–381 MHz (the uplinks paired with the local base stations at 389.5–390.5 MHz) had no handset transmissions at all.

Tests: 1-slot and 2-slot uplinks next to a continuous downlink, three times over, all labelled correctly. DMR-timed 4FSK bursts and π/4-DQPSK bursts every 60 ms gave no uplink labels in 6 passes. The real downlink recording at 390 MHz still gives TETRA for all its base stations, with no uplinks.

### Automatic recording (`signal_identifier`)

The identifier can record a signal by itself when a chosen type shows up. Turn on **Record automatically** in its menu and list the types to watch, separated by commas (default: `TETRA uplink, NFM voice, DMR, POCSAG, Radiosonde`). A type matches any label that contains it, ignoring case, so `TETRA` also catches `TETRA uplink`.

- Each recording keeps only that signal's channel. The recorder shifts the signal to 0 Hz, filters it to its own bandwidth and cuts the sample rate down to about twice the bandwidth, with at least 25 kS/s. It writes a 16-bit IQ WAV, so the File Source can play it back, and the frequency is in the name: `sigid_20261215_181200Z_TETRA_uplink_380512500Hz.wav`.
- It also keeps 2 s from before the signal was spotted, and goes on for 4 s (adjustable) after the signal was last seen. It stops after 5 minutes (adjustable) and allows 4 recordings at once. At the folder limit (2000 MB, adjustable), recordings in progress count too: they are stopped, and no new ones start. The folder is measured again every minute, so deleting files frees space.
- The WAV header is rewritten every time data is written, so a recording is still readable if SDR++ crashes or the power goes.
- Nothing starts while the band scanner is moving the radio. Recordings stop if the centre frequency or sample rate changes. After auto record or the module is turned off, the pre-roll starts empty again, so a new recording never begins with old audio. If two recordings would get the same name (same type and frequency in the same second), the second gets `-2` before the frequency.
- Files go in `recordings/signal_identifier` under the SDR++ root. `autorecord_log.csv` there lists every recording: start (UTC), length, frequency, bandwidth, type, confidence and file name. The menu shows the latest six; the one still recording is red.
- Voice and pager recordings hold other people's communications. In the UK (and many other places), keeping or passing on what you were not meant to receive is an offence, even when receiving it is not. Record types such as radiosondes, satellites and beacons freely; record voice only where you are allowed to.

Tests: a 4-second scene with NFM voice at 390.9 MHz from 1 to 3 s next to a steady carrier. Exactly one recording of 3.5 s, at 25 kS/s, with the voice 33 dB above the quiet pre-roll and centred within 8 Hz. The log line and file name are correct, and a recording that was never closed still has a header that matches its data. In SDR++, a TETRA test scene played through the File Source gave 9 recordings. Each uplink recording was identified again as **TETRA uplink** when played back.

### Meteor-M weather pictures (`meteor_demodulator` + `signal_identifier`)

The NOAA satellites that sent APT pictures were switched off in 2025. The Russian Meteor-M N2-3 and N2-4 send digital pictures (LRPT) on 137.900 and 137.100 MHz: 72 kBd, about 120 kHz wide. They use OQPSK (Q half a symbol behind I), and differentially code the bits before the convolutional code (NRZ-M). The older Meteor-M2 used plain QPSK.

- The identifier labels a 80–170 kHz signal within 40 kHz of either frequency **Meteor-M LRPT** if its envelope varies like linear modulation (FM and AM-carrier signals are ruled out first). With a 72 kBd symbol rate it is 90% sure. Without one it says **Meteor-M LRPT (likely)** at 55%, below the default auto-record confidence. It offers the Meteor demodulator.
- The Meteor demodulator can now make pictures itself, not just record soft symbols for another program. Under **LRPT images** in its menu: **Decode live** (on by default), **Show image**, the frame-sync state, frame and packet counts, the share of good frames, and the lines received per channel. **Save images** writes each channel as a grey PNG, plus the usual "2-2-1" colour picture: channel 2 as red and green, channel 1 as blue. **Clear** saves anything not yet saved and starts again. A picture taller than the graphics card allows shows its newest part (the saved files are complete). A `.s` file recorded earlier can be decoded from its path.
- The picture window shows the colour picture or any single channel, and follows the newest lines. If a pass has no channels 1 and 2 (night passes send infrared ones), the colour view shows the first channel there is and says so. Clear is greyed out while a file is being decoded. Unsaved pictures are saved when the module is turned off (in the background) or closed.

How it decodes: it finds the frame sync in the coded symbols for all 8 ways a QPSK picture can be rotated or mirrored. Then it runs a Viterbi decoder (rate 1/2, k=7) and removes the scrambling. Reed–Solomon (255,223) fixes up to 16 bad bytes in each of the 4 interleaved codewords. It then reassembles the image packets and decodes the JPEG-like blocks: 8×8, with Meteor's quality table. Each strip of 8 lines is placed from the scan time in the packet, one step at a time from the strip before, so an uneven satellite clock doesn't make it drift. A jump of more than 5 minutes (the next pass, if you don't press Clear) starts a new section 2 blank strips below the last. If a satellite sends no usable times, the packet counts place it (through fades of any length up to about 5 minutes), and as a last resort the block numbers. So a fade costs only the strips it hit, and the rest of the picture stays lined up across channels.

Tests (`decoder_modules/meteor_demodulator/test/lrpt_test.cpp`, all synthetic):
- The scrambler sequence matches CCSDS.
- Viterbi leaves no errors from 4.3% raw symbol errors.
- Reed–Solomon fixes 16 bad bytes in a codeword and reports 17 as uncorrectable.
- The block coder gives 52 dB PSNR at quality 80.
- Whole passes decode at 49 dB for three different rotation/mirror cases.
- Dropping a symbol mid-pass loses one frame, not the lock.
- A fade wiping out 1.5 frames leaves every other block in place, with and without scan times.
- A looping recording overlays itself instead of stacking.
- Two passes 100 minutes apart stack with a 2-strip gap, not 4500 strips of black.
- With strip steps alternating between 1333 and 1433 ms, all 40 strips land in the right place.
- After the signal goes, 60 frames of noise end the lock, so the decoder searches again.
- A fade of 30 frames (about 10 strips) in a pass without scan times: the decoder finds the signal again, and every block lands in place.
- 400 000 symbols of pure noise give no frames.
- In SDR++: a modulated test pass played through the File Source at 137.9 MHz locked and drew the picture in the right place.
- **Not yet tried on a real satellite pass.**

### Meteor-M2-3 and M2-4: the right modulation, and one picture per pass (`meteor_demodulator`)

Before this fix, an overnight watch (15–16 December 2026) decoded nothing, although Meteor-M2-4 passed three times, the highest at 48°. The demodulator was set for the old Meteor-M2: plain QPSK, no differential coding. Two fixes:
- **OQPSK is now on by default.** The checkbox's tooltip says which satellites need it.
- **Differential coding is found by itself.** The frame-sync search looks for the sync word both plain and NRZ-M coded, at all 8 rotations. When it is coded, the decoder XORs each bit after Viterbi with the one before it. Each frame's sync word can arrive inverted, as the last bit before it was sent, so tracking accepts it either way up.
- **Fewer false locks.** The search now needs the sync word in three frames in a row (it was two), with a stricter threshold. With two frames, noise alone locked several times a minute.
- **Save each pass, then start afresh** (on by default). A minute after the last good frame, the pass's pictures are saved and cleared for the next one. Needed for unattended runs, because SDR++ does not save module state when it exits. File names include the instance name, so two Meteor decoders never write the same file.

Tests:
- Differentially coded passes at three rotations decode fully: 100 of 100 codewords, 49 dB.
- Two minutes of noise give no false locks.
- In SDR++, a synthetic M2-3-style pass (OQPSK, NRZ-M) through the real demodulator with default settings saved its pictures when the signal went.
- **Not yet confirmed on a real satellite.**

### TETRA: what a handset is doing, and which cell (`signal_identifier` + `tetra_decoder`)

A **TETRA uplink** now says what the handset is doing, from its burst timing alone:
- **A burst in every frame** (every 56.7 ms): a call or data in progress.
- **A burst every 2nd to 4th frame**: signalling, not a call. Only counted when TETRA's own modulation (π/4-DQPSK at 18 kBd) is also seen.
- **Half-slot bursts** (about 6 ms): control bursts, such as access requests.

A handset that sends only every 3rd or 4th frame needs a longer capture to show two bursts. Set **Capture** in the identifier's menu to 300–500 ms.

The TETRA decoder now remembers every cell it decodes in the session and shares them with the identifier. A TETRA downlink, or an uplink whose cell has been decoded, then shows its cell under the details (in the tag tooltip, the right-click menu and the signal list). For example: *Cell MCC 234 (United Kingdom) MNC 14, location area 1001, colour code 5, downlink 390.5125 MHz (decoded 2 min ago)*.
- An uplink is matched by the uplink frequency the cell broadcasts in SYSINFO if it gives one. Otherwise it is matched by the usual spacing: the downlink is 10 MHz up in the 380–470 MHz bands, 45 MHz up at 870–876 MHz.
- Where no cell is known yet, the note says to decode its base station with the TETRA decoder.

All of this is what base stations broadcast to every radio, plus timing. No handset identities, addresses, messages or voice are decoded.

Tests:
- A burst every frame, every 2nd frame, and half-slot bursts are each described correctly in all or all but one of 4 passes.
- DMR-timed bursts still give no uplink labels.
- Cell matching passes for a downlink, an uplink 10 MHz below, an uplink given by SYSINFO, an uplink 45 MHz below at 873 MHz, and an uplink with no decoded cell.
- Checked in SDR++ with a real 392 MHz recording (RTL-SDR, UK). The TETRA decoder locked onto 391.9125 MHz: MCC 234, MNC 78, location area 9756, colour code 15. The identifier then showed that cell under the 391.914 MHz signal. The other carriers said to open the TETRA decoder on them.

### Unsure answers explained (`signal_identifier`)

When the identifier is less than 60% sure, it says what else the signal might be and why it isn't sure. Its waterfall tag and its label in the signal list get a **?**. The tooltip, the right-click menu and the label's tooltip in the list show a line like this:

*Unsure: might be QPSK digital (40%) or Linear digital (by the rules); weak (8 dB above the noise), no symbol rate found*

- The other candidates come from the learned model's next most likely types (15% or more), and from the rules' answer when the model overruled them.
- The reasons are: weak signal, only a short burst seen, no symbol rate found for a digital guess, no rule fits exactly, the rules and model disagree, or the signal is too wide to analyse.

### FM broadcast: why the band looked empty

At full gain the dongle clipped 5–10% of its samples at 89–107 MHz, yet only two weak stations showed (90.9 and 93.1 MHz). The noise is impulsive and repeats at 100 Hz, twice the mains frequency, and falls away with frequency:

| Frequency | Impulses/s | Kurtosis (3 = clean noise) |
|---|---|---|
| 99 MHz | 74 | 11.6 |
| 145 MHz | 21 | 11.0 |
| 153 MHz | 4 | 9.8 |
| 435 MHz | 0 | 2.5 |

That pattern is local mains-powered electronics (switch-mode power supplies, LED lights, dimmers and the like), together with an antenna that is weak at VHF. It needs the source found rather than a software fix: `C:\dev\rfwork\noisehunt.py` prints the impulse rate live, so things can be switched off one at a time while it runs.

### Identifier fixes from the second real-signal round

- **Telemetry is not POCSAG.** The UK uses 458.5–459 MHz for low-power telemetry. There, 2400 Bd FSK bursts of 165 ms had been labelled "POCSAG pager" from the symbol rate alone. A POCSAG transmission lasts at least 0.47 s (a 576-bit preamble and one batch), so a burst that starts and ends inside the analysis window and is shorter than 0.4 s now makes the signal "FSK data bursts (telemetry?)". Most passes see such a burst cut by the window edge, so whole short bursts are counted for that signal, against the passes in which it was on for the whole window. It becomes telemetry only when the short bursts outnumber those, so a pager transmission that fades for a moment stays POCSAG.
- **Broadband impulses are left out.** Interference pulses a few ms long lift a quarter or more of the band at once; each one used to leave dozens of short-lived narrow "signals" (the 382–385 MHz "cluster"). The detector now leaves out FFT segments in which more than 1/12 of the bins jump to 6 times their usual level (noise alone does that to about 1.6% of bins), and the segments either side. Real impulses raise only 1–2 segments in a row (about 3 ms), so a run of raised segments lasting 12 ms or more is kept as a real signal: the shortest bursts that matter (a 14 ms TETRA slot) and wide ones such as LoRa packets are not thrown away. It keeps everything if most segments are hit (a real wideband burst), and is turned off when 1090 MHz is in view, because ADS-B replies are broadband pulses too.
- Tests: 165 ms bursts at 2400 Bd come out as telemetry, not POCSAG; a continuous 2400 Bd signal with two fades in one pass stays POCSAG; an 80 ms LoRa packet 250 kHz wide in a 2 MHz span is kept and labelled LoRa; 5 ms impulses leave the NFM signal found and no other signal reported twice; a 406 MHz burst is labelled as a distress beacon.

### Second real-signal round (December 2026)

- **FLEX:** 7 real pages in 15 minutes (see above).
- **POCSAG:** the rebuilt decoder found no POCSAG at 458.55 or 458.85 MHz. Those turned out to be telemetry bursts (see above), not pagers. A later recording found a real POCSAG network at 153.350 MHz (see the POCSAG section).
- **382–385 MHz:** not transmitters.
  - Two steady carriers at 384.000 MHz (a multiple of 4.8 MHz: the dongle's own spur) and 384.016 MHz.
  - Broadband impulses on a 5 ms grid, flat across the whole 2.4 MHz at two different tunings, with a rate that changed from 40 to 2 a second within minutes. They also appeared at 153 MHz but not at 400 or 458 MHz on the same day. This is most likely local electrical interference.
  - No 14 ms TDMA bursts (as the Airwave uplink in this band would send) were found.
  - With the impulse fix, the replay of that recording went from about 250 short-lived "signals" to 33 brief ones (each seen in at most 5 of 240 passes) and the spur.
- **Radiosondes:** a 400–406 MHz search at 12:45 UTC found no sonde in the air, only a carrier at 400.0 MHz and the 403.2 MHz spur, so the RS41 decoder is still not checked on a real sonde.
- **868 MHz:** nothing transmitted in 3 minutes, so LoRa and the FSK sensor decoders are not checked on air.
- **FM broadcast:** no stations were visible at 97–99 MHz with this antenna (most likely an FM filter or an antenna that doesn't cover the band), so no FM training data.
- **Classifier retrained** with the telemetry bursts and the 15-minute FLEX recording added (807 real training rows weighted 5 times, 389 held out):

  | Held-out real signal | Old model | New model |
  |---|---|---|
  | 2FSK (FLEX, telemetry) | 257/287 | 287/287 |
  | 4FSK (DMR) | 4/10 | 9/10 |
  | pi/4-DQPSK (TETRA) | 92/92 | 92/92 |

  Synthetic held-out accuracy stays at 99.8%.

### `utility_decoder` (new: one module, many small decoders)

One module with a mode list. Pick a mode and the module tunes a VFO at that mode's sample rate. Results appear in a
table and can be logged to `utility/utility_log.csv`. Pictures (Feld Hell) are saved in `utility/`. When the
identifier names one of these signals, "Open decoder" opens the module in the right mode (`utility_decoder:<mode>`).
All modes have tests in `decoder_modules/utility_decoder/test/util_test.cpp`, using generated signals with noise.

| Mode | What it shows | Notes |
|---|---|---|
| DTMF | keypad digits | runs of 7 or more digits are hidden (likely phone numbers) |
| 5-tone selcall | ZVEI / CCIR / EEA sequences, 1750 Hz bursts | system found from the tones |
| MDC1200, FleetSync II | unit IDs and message type | no GPS positions or message text |
| ELT 121.5/243 | swept-tone distress beacons | alerts; tests happen in the first 5 minutes of the hour |
| ILS localiser / glideslope | left/right or above/below, Morse ident | |
| FT8, FT4 | messages per slot | ft8_lib (MIT) vendored in `src/ft8lib`; needs the PC clock right to a second |
| WSPR | callsign, locator, power | type 1 messages; Fano decoder written here, encoder as in JTEncode |
| NAVTEX | station, subject, number, text | 490/518 kHz and 4209.5 kHz: HF reception needed |
| MSF 60 kHz | date and time | needs direct sampling or an upconverter, and a big aerial |
| Olivia, Contestia | text | 32/1000, 16/500, 8/500, 8/250; finds up to +-2 tones of mistuning |
| MFSK16, MFSK32 | text | follows the timing and offset with the best Viterbi fit |
| Feld Hell | a picture of the text | read by eye; saved as `utility/hell_*.png` |
| Wireless M-Bus (C/T, S) | maker, meter type, version | no meter ID or readings; 868.95 / 868.30 MHz; CRC-checked |
| Z-Wave (R1/R2, R3) | which node sends to which, command class | network ID cut to 2 hex digits; no values; 868.42 / 869.85 MHz |
| Radiosondes M10, M20 | serial number, position, height | 9600 Bd biphase; checksum from rs1729's decoder |
| Radiosonde DFM | position, height, time | 2500 Bd Manchester, Hamming (8,4) corrects one bit per word |
| Radiosonde iMet | position, height, satellites, time | 1200 Bd Bell 202 tones over FM, CRC-16 |
| D-STAR headers | MY/suffix, UR, RPT1/RPT2, data and emergency flags | 4800 bit/s GMSK; descrambled, de-interleaved, Viterbi, CRC; voice not decoded |
| LoRa (125/250/500 kHz) | network (LoRaWAN, Meshtastic and its preset, private), SF, length, airtime | from the chirps and sync word only; payloads not decoded |
| GPS L1 | satellites heard, C/N0, Doppler | 4 ms snapshot every 5 s, FFT search; no position. Needs an active antenna and bias-tee |
| DAB ensemble and stations | multiplex name and station names | FIC only (FIG 1/0, 1/1); audio not decoded |
| Iridium, Inmarsat-C, HFDL | burst length, symbol rate, PSK order, offset | measures the signal; messages not decoded |
| NOAA HRPT | AVHRR channel 2 picture, `utility/hrpt_*.png` | needs a tracking dish or helix |

The identifier names these by place and shape:
- FT8, FT4 and WSPR come from the standard dial frequencies (signal 0.1-3.1 kHz above the dial).
- NAVTEX and MSF come from their frequencies.
- Olivia comes from about 1 kHz or 500 Hz of steady tones in an HF data segment (a guess, under 0.5 confidence).
- In FM audio, it looks for DTMF pairs, selcall tones and 1200 Bd AFSK.
- ILS, glideslope and 121.5/243 MHz go by frequency.
- Wireless M-Bus and Z-Wave go by their 868 MHz channels.
- In 400-406 MHz, sondes go by symbol rate: 4800 Bd RS41 (Radiosonde Decoder), 9600 Bd M10/M20, 2500 Bd DFM, 1200 Bd iMet.
- Around 433.92 MHz, bursts go to the ISM Decoder, which now also reads tyre-pressure sensors (below).

Other modules gained modes in the same batch:
- **ADS-B decoder: Mode S Comm-B (DF20/21).** When a radar asks an aircraft for its Enhanced Surveillance registers, the
  reply carries one of BDS 2,0 (callsign), 4,0 (autopilot selected altitude), 5,0 (roll, track, ground speed, true
  airspeed) or 6,0 (magnetic heading, IAS, Mach). Replies don't say which register they hold, so each is checked for
  plausibility (status bits, reserved bits, ranges, IAS against Mach); one that fits both 5,0 and 6,0 is ignored. The
  radar view's tooltip shows the extra fields. Tested against pyModeS's example messages.
- **DMR decoder: Yaesu System Fusion (YSF).** Finds the frame sync and decodes the FICH (Golay(24,12), K=5
  convolutional code, interleaving and CRC as in MMDVMHost): header, voice or terminator, call mode, data type and
  digital squelch code. A change is reported, not every frame. Callsigns are not decoded.
- **APRS decoder: 9600 and 4800 Bd G3RUH packet.** Runs beside the 1200 Bd AFSK demodulator: FM discriminator, 6 kHz
  low-pass, bit clock from zero crossings, the x^17 + x^12 + 1 descrambler, then the same HDLC and AX.25. 4800 Bd is
  for satellites that use it for AX.25 telemetry. Set the bandwidth to 20 kHz for 9600 Bd. Tests: 20/20 at 15 dB,
  18/20 at 12 dB, 7/20 at 9 dB (SNR in 20 kHz).
- The identifier sends D-STAR (found by its frame sync) to the Utility Decoder and YSF to the DMR decoder. 9600 Bd in
  the 2 m / 70 cm bands is **9600 Bd packet (G3RUH)**. 1200, 4800 or 9600 Bd in the satellite sub-bands (145.8–146.0,
  435–438 MHz) is **Amateur satellite telemetry (AX.25, likely)**. Both go to the APRS decoder.

Batch 5 notes:
- **LoRa.** Per spreading factor (7-12) the VFO's samples are dechirped in blocks of 2^SF. A preamble is the same
  FFT bin over several blocks. The SFD's down-chirps give the timing and frequency offset (up bin = tau + offset,
  down bin = offset - tau). That leaves tau or tau + N/2, settled by which alignment makes the SFD and the two
  sync-word symbols clean tones. Sync word 0x34 is LoRaWAN, 0x2B Meshtastic (with the preset from SF and bandwidth),
  0x12 private. Tested down to -15 dB SNR at SF12.
- **GPS.** C/A codes checked against IS-GPS-200 (first ten chips of PRN 1-4). 32 satellites x 26 Doppler cells
  of 500 Hz x 4 ms; the work is spread over later blocks so the DSP thread never waits.
- **DAB.** Null-symbol timing, cyclic-prefix fine frequency, whole-carrier offset from where the carriers sit
  (confirmed by the FIB CRCs), D-QPSK with the per-symbol turn that a whole-carrier offset causes taken out, frequency
  de-interleaving, depuncturing, K=7 rate-1/4 Viterbi, energy dispersal, CRC. Tested at about 9 dB SNR with a 1.7 kHz
  offset. Not yet tried on a real multiplex.
- **DVB-T** is only named (UK TV band, more than 1.8 MHz wide): a multiplex is about 7.6 MHz wide, more than an
  RTL-SDR's 2.4-3.2 MS/s.
- **HRPT.** Coarse carrier from an FFT, then a PLL; split-phase bits from the two halves of each bit, with the clock
  kept by the mid-bit level change; sync on the 60-bit word; channel 2 saved every 10 s.
- The identifier names DAB, HRPT, DVB-T, Iridium, Inmarsat-C, GPS L1 and HFDL (1800 Bd on HF) by band and sends
  each to its mode.

Hell and MFSK16 have no automatic rule: their rates are below what the analysis can measure. Choose them by hand.

## Legal note

Spotting and labelling signal types is generally fine. Decoding the **contents** of some services (TETRA in particular, and in some countries ACARS too) can be illegal to listen to, record or pass on without authorisation, depending on the country. Check the rules where you live before using the decoders on live traffic. Pager decoding here is metadata only and never shows message text. 406 MHz beacon alerts are for the rescue services: the decoder is for interest and for checking your own beacon's self-test.

## Build order

1. Get the stock HackRF build working on Windows (done in this fork: see the `SDRPP_WIN_DEPS_DIR` and `SDRPP_WIN_RTAUDIO_DIR` CMake variables).
2. `acars_decoder` module, tested against an IQ recording from 131.725 MHz.
3. `signal_identifier` with channel detection, the feature panel and the rule-based classifier.
4. Connect the identifier to the decoders ("Open decoder").
5. `tetra_decoder`: demodulation and burst sync first, then broadcast information (done; real-signal check pending).
6. A machine-learning classifier to replace or supplement the rules.
