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

## Legal note

Spotting and labelling signal types is generally fine. Decoding the **contents** of some services (TETRA in particular, and in some countries ACARS too) can be illegal to listen to, record or pass on without authorisation, depending on the country. Check the rules where you live before using the decoders on live traffic.

## Build order

1. Get the stock HackRF build working on Windows (done in this fork: see the `SDRPP_WIN_DEPS_DIR` and `SDRPP_WIN_RTAUDIO_DIR` CMake variables).
2. `acars_decoder` module, tested against an IQ recording from 131.725 MHz.
3. `signal_identifier` with channel detection, the feature panel and the rule-based classifier.
4. Connect the identifier to the decoders ("Open decoder").
5. `tetra_decoder`: demodulation and burst sync first, then broadcast information (done; real-signal check pending).
6. A machine-learning classifier to replace or supplement the rules.
