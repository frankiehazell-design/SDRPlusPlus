#include "text.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace text {
    static const double PI = 3.14159265358979323846;

    const char* modeName(int m) {
        switch (m) {
        case MODE_CW: return "CW (Morse)";
        case MODE_RTTY: return "RTTY";
        case MODE_PSK31: return "PSK31";
        default: return "?";
        }
    }

    // ---- Morse --------------------------------------------------------------------------------------
    static const struct { char c; const char* code; } MORSE[] = {
        { 'A', ".-" }, { 'B', "-..." }, { 'C', "-.-." }, { 'D', "-.." }, { 'E', "." }, { 'F', "..-." }, { 'G', "--." },
        { 'H', "...." }, { 'I', ".." }, { 'J', ".---" }, { 'K', "-.-" }, { 'L', ".-.." }, { 'M', "--" }, { 'N', "-." },
        { 'O', "---" }, { 'P', ".--." }, { 'Q', "--.-" }, { 'R', ".-." }, { 'S', "..." }, { 'T', "-" }, { 'U', "..-" },
        { 'V', "...-" }, { 'W', ".--" }, { 'X', "-..-" }, { 'Y', "-.--" }, { 'Z', "--.." },
        { '0', "-----" }, { '1', ".----" }, { '2', "..---" }, { '3', "...--" }, { '4', "....-" }, { '5', "....." },
        { '6', "-...." }, { '7', "--..." }, { '8', "---.." }, { '9', "----." },
        { '.', ".-.-.-" }, { ',', "--..--" }, { '?', "..--.." }, { '/', "-..-." }, { '=', "-...-" }, { '+', ".-.-." },
        { '-', "-....-" }, { '(', "-.--." }, { ')', "-.--.-" }, { ':', "---..." }, { '\'', ".----." }, { '@', ".--.-." },
        { '"', ".-..-." }, { '!', "-.-.--" }, { '&', ".-..." }, { ';', "-.-.-." },
    };

    char morseChar(const std::string& code) {
        for (const auto& m : MORSE) {
            if (code == m.code) { return m.c; }
        }
        return 0;
    }

    std::string morseCode(char c) {
        c = (char)toupper((unsigned char)c);
        for (const auto& m : MORSE) {
            if (m.c == c) { return m.code; }
        }
        return "";
    }

    // ---- Baudot (ITA2 letters, US-TTY figures as used by most amateur RTTY software) --------------------
    static const char LTRS[32] = { 0, 'E', '\n', 'A', ' ', 'S', 'I', 'U', '\r', 'D', 'R', 'J', 'N', 'F', 'C', 'K',
                                   'T', 'Z', 'L', 'W', 'H', 'Y', 'P', 'Q', 'O', 'B', 'G', 0, 'M', 'X', 'V', 0 };
    static const char FIGS[32] = { 0, '3', '\n', '-', ' ', '\'', '8', '7', '\r', '$', '4', '\a', ',', '!', ':', '(',
                                   '5', '"', ')', '2', '#', '6', '0', '1', '9', '?', '&', 0, '.', '/', ';', 0 };
    static const int CODE_FIGS = 27, CODE_LTRS = 31;

    char baudotChar(int code, bool figures) {
        if (code < 0 || code > 31) { return 0; }
        return figures ? FIGS[code] : LTRS[code];
    }

    int baudotCode(char c, bool& figures) {
        c = (char)toupper((unsigned char)c);
        for (int i = 0; i < 32; i++) {
            if (LTRS[i] == c && c) {
                // space, CR and LF exist in both shifts
                if (c != ' ' && c != '\r' && c != '\n') { figures = false; }
                return i;
            }
        }
        for (int i = 0; i < 32; i++) {
            if (FIGS[i] == c && c) {
                figures = true;
                return i;
            }
        }
        return -1;
    }

    // ---- Varicode (PSK31) ---------------------------------------------------------------------------
    static const char* VARICODE[128] = {
        "1010101011", "1011011011", "1011101101", "1101110111", "1011101011", "1101011111", "1011101111", "1011111101",
        "1011111111", "11101111", "11101", "1101101111", "1011011101", "11111", "1101110101", "1110101011",
        "1011110111", "1011110101", "1110101101", "1110101111", "1101011011", "1101101011", "1101101101", "1101010111",
        "1101111011", "1101111101", "1110110111", "1101010101", "1101011101", "1110111011", "1011111011", "1101111111",
        "1", "111111111", "101011111", "111110101", "111011011", "1011010101", "1010111011", "101111111",
        "11111011", "11110111", "101101111", "111011111", "1110101", "110101", "1010111", "110101111",
        "10110111", "10111101", "11101101", "11111111", "101110111", "101011011", "101101011", "110101101",
        "110101011", "110110111", "11110101", "110111101", "111101101", "1010101", "111010111", "1010101111",
        "1010111101", "1111101", "11101011", "10101101", "10110101", "1110111", "11011011", "11111101",
        "101010101", "1111111", "111111101", "101111101", "11010111", "10111011", "11011101", "10101011",
        "11010101", "111011101", "10101111", "1101111", "1101101", "101010111", "110110101", "101011101",
        "101110101", "101111011", "1010101101", "111110111", "111101111", "111111011", "1010111111", "101101101",
        "1011011111", "1011", "1011111", "101111", "101101", "11", "111101", "1011011",
        "101011", "1101", "111101011", "10111111", "11011", "111011", "1111", "111",
        "111111", "110111111", "10101", "10111", "101", "110111", "1111011", "1101011",
        "11011111", "1011101", "111010101", "1010110111", "110111011", "1010110101", "1011010111", "1110110101",
    };

    const char* varicode(int ascii) { return (ascii >= 0 && ascii < 128) ? VARICODE[ascii] : nullptr; }

    int varicodeChar(const std::string& bits) {
        for (int i = 0; i < 128; i++) {
            if (bits == VARICODE[i]) { return i; }
        }
        return -1;
    }

    // ---- FFT ----------------------------------------------------------------------------------------
    static void fft(std::vector<std::complex<double>>& a) {
        size_t n = a.size();
        for (size_t i = 1, j = 0; i < n; i++) {
            size_t bit = n >> 1;
            for (; j & bit; bit >>= 1) { j ^= bit; }
            j ^= bit;
            if (i < j) { std::swap(a[i], a[j]); }
        }
        for (size_t len = 2; len <= n; len <<= 1) {
            double ang = -2 * PI / (double)len;
            std::complex<double> wl(cos(ang), sin(ang));
            for (size_t i = 0; i < n; i += len) {
                std::complex<double> w(1, 0);
                for (size_t k = 0; k < len / 2; k++) {
                    auto u = a[i + k], v = a[i + k + len / 2] * w;
                    a[i + k] = u + v;
                    a[i + k + len / 2] = u - v;
                    w *= wl;
                }
            }
        }
    }

    // ---- Tone finder --------------------------------------------------------------------------------
    static const size_t FIND_N = 8192;

    void ToneFinder::push(const cf* x, int n) {
        buf.insert(buf.end(), x, x + n);
        if (buf.size() > FIND_N) { buf.erase(buf.begin(), buf.begin() + (buf.size() - FIND_N)); }
    }

    bool ToneFinder::find(int mode, double shiftHz, double& freqHz, double& snrDb, double searchHz) {
        if (buf.size() < FIND_N) { return false; }
        std::vector<std::complex<double>> a(FIND_N);
        for (size_t i = 0; i < FIND_N; i++) {
            double w = 0.5 - 0.5 * cos(2 * PI * i / (FIND_N - 1));
            a[i] = std::complex<double>(buf[i].real(), buf[i].imag()) * w;
        }
        fft(a);
        const int N = (int)FIND_N;
        double binHz = FS / FIND_N;
        int kmax = (int)(searchHz / binHz);
        // Power smoothed over the signal's own width: averaging many bins makes noise peaks small, so a weak
        // signal stands out (CW about +-8 Hz, PSK31's sidebands +-20 Hz, each RTTY tone +-3 Hz)
        int half = mode == MODE_PSK31 ? 20 : (mode == MODE_CW ? 8 : 3);
        int lo = -kmax - (int)(shiftHz / binHz) - half - 2, hi = -lo;
        std::vector<double> sm(hi - lo + 1);
        double run = 0;
        auto P = [&](int k) { return std::norm(a[(size_t)(((k % N) + N) % N)]); };
        for (int k = lo - half; k <= lo + half; k++) { run += P(k); }
        for (int k = lo; k <= hi; k++) {
            sm[k - lo] = run;
            run += P(k + half + 1) - P(k - half);
        }
        auto S = [&](int k) { return (k < lo || k > hi) ? 0.0 : sm[k - lo]; };
        int sh = (int)std::lround(shiftHz / 2.0 / binHz);
        double best = -1;
        int bk = 0;
        std::vector<double> all;
        for (int k = -kmax; k <= kmax; k++) {
            double v = mode == MODE_RTTY ? std::min(S(k - sh), S(k + sh)) : S(k);
            all.push_back(v);
            if (v > best) {
                best = v;
                bk = k;
            }
        }
        if (all.empty() || best <= 0) { return false; }
        std::nth_element(all.begin(), all.begin() + all.size() / 2, all.end());
        double noise = std::max(all[all.size() / 2], 1e-30);
        snrDb = 10 * log10(best / noise);
        double frac = 0;
        if (mode == MODE_CW) {
            // Sub-bin position from the raw spectrum around the peak
            int pk = bk;
            for (int k = bk - half; k <= bk + half; k++) {
                if (P(k) > P(pk)) { pk = k; }
            }
            double l = P(pk - 1), c = P(pk), r = P(pk + 1), den = l - 2 * c + r;
            if (den < 0) { frac = std::clamp(0.5 * (l - r) / den, -0.5, 0.5); }
            bk = pk;
        }
        else if (mode == MODE_PSK31) {
            double l = S(bk - 1), c = S(bk), r = S(bk + 1), den = l - 2 * c + r;
            if (den < 0) { frac = std::clamp(0.5 * (l - r) / den, -0.5, 0.5); }
        }
        freqHz = (bk + frac) * binHz;
        double need = mode == MODE_RTTY ? 10.0 : (mode == MODE_CW ? 6.0 : 4.0);
        return snrDb > need;
    }
    // ---- CW ------------------------------------------------------------------------------------------
    static const int CW_BOX = 80;     // 10 ms boxcar, twice: about 50 Hz wide, fine up to 40 WPM
    static const int CW_DECIM = 8;    // 1 kS/s envelope: 1 ms timing steps

    void CwDecoder::reset() {
        phase = 0;
        box1.assign(CW_BOX, 0);
        box2.assign(CW_BOX, 0);
        bi1 = bi2 = 0;
        sum1 = sum2 = 0;
        peak = floor = 0;
        env.assign(2000, 0);
        envIdx = envFill = 0;
        sinceLevels = 0;
        down = false;
        runMs = 0;
        dotMs = 60;
        sym.clear();
        wordSent = true;
        decim = 0;
    }

    void CwDecoder::restart() {
        float d = dotMs, p = peak, f = floor;
        auto e = env;
        size_t ei = envIdx, ef = envFill;
        reset();
        dotMs = d;
        peak = p;
        floor = f;
        env = e;
        envIdx = ei;
        envFill = ef;
    }

    void CwDecoder::flushChar() {
        if (sym.empty()) { return; }
        char c = morseChar(sym);
        emit(c ? std::string(1, c) : std::string("_"));
        sym.clear();
        wordSent = false;
    }

    void CwDecoder::process(const cf* x, int n, double toneHz) {
        if (box1.size() != CW_BOX) { reset(); }
        double w = 2 * PI * toneHz / FS;
        for (int i = 0; i < n; i++) {
            cf y = x[i] * cf((float)cos(-phase), (float)sin(-phase));
            phase += w;
            if (phase > PI) { phase -= 2 * PI; }
            if (phase < -PI) { phase += 2 * PI; }
            sum1 += y - box1[bi1];
            box1[bi1] = y;
            bi1 = (bi1 + 1) % CW_BOX;
            sum2 += sum1 - box2[bi2];
            box2[bi2] = sum1;
            bi2 = (bi2 + 1) % CW_BOX;
            if (++decim < CW_DECIM) { continue; }
            decim = 0;

            // Key threshold from the last 2 s of envelope: between the quiet (25th percentile) and
            // keyed (90th percentile) levels, with hysteresis
            float mag = std::abs(sum2) / (CW_BOX * CW_BOX);
            env[envIdx] = mag;
            envIdx = (envIdx + 1) % env.size();
            envFill = std::min(envFill + 1, env.size());
            if (++sinceLevels >= 100 && envFill >= 300) {
                sinceLevels = 0;
                std::vector<float> v(env.begin(), env.begin() + envFill);
                std::nth_element(v.begin(), v.begin() + v.size() / 4, v.end());
                floor = v[v.size() / 4];
                std::nth_element(v.begin(), v.begin() + v.size() * 9 / 10, v.end());
                peak = v[v.size() * 9 / 10];
            }
            bool enough = peak > floor * 2.5f;
            float on = floor + 0.5f * (peak - floor), off = floor + 0.35f * (peak - floor);
            bool now = enough && (down ? (mag > off) : (mag > on));
            runMs += 1000.0 * CW_DECIM / FS;
            if (now != down) {
                if (down) {
                    // End of a mark: dot or dash? Marks under a third of a dot are glitches.
                    if (runMs >= std::max(8.0, dotMs * 0.3)) {
                        bool dash = runMs > 2.0 * dotMs;
                        sym += dash ? '-' : '.';
                        float est = (float)(dash ? runMs / 3.0 : runMs);
                        dotMs = std::clamp(dotMs + (est - dotMs) * 0.25f, 15.0f, 200.0f);
                        if (sym.size() > 8) { sym.clear(); }
                    }
                }
                down = now;
                runMs = 0;
            }
            else if (!down) {
                if (!sym.empty() && runMs > 2.0 * dotMs) { flushChar(); }
                if (!wordSent && runMs > 5.0 * dotMs) {
                    emit(" ");
                    wordSent = true;
                }
            }
        }
    }

    // ---- RTTY ----------------------------------------------------------------------------------------
    void RttyDecoder::reset() {
        phM = phS = 0;
        int L = std::max(4, (int)std::lround(FS / baud));
        bm.assign(L, 0);
        bs.assign(L, 0);
        bi = 0;
        sm = ss = 0;
        prev = 0;
        state = 0;
        t = 0;
        bits = nbits = 0;
        figs = false;
    }

    void RttyDecoder::process(const cf* x, int n, double centreHz) {
        size_t L = (size_t)std::max(4, (int)std::lround(FS / baud));
        if (bm.size() != L) { reset(); }
        double fm = centreHz + (reverse ? -shiftHz / 2 : shiftHz / 2);
        double fsp = centreHz + (reverse ? shiftHz / 2 : -shiftHz / 2);
        double wm = 2 * PI * fm / FS, ws = 2 * PI * fsp / FS;
        double bitLen = FS / baud;
        for (int i = 0; i < n; i++) {
            cf a = x[i] * cf((float)cos(-phM), (float)sin(-phM));
            cf b = x[i] * cf((float)cos(-phS), (float)sin(-phS));
            phM = std::remainder(phM + wm, 2 * PI);
            phS = std::remainder(phS + ws, 2 * PI);
            sm += a - bm[bi];
            ss += b - bs[bi];
            bm[bi] = a;
            bs[bi] = b;
            bi = (bi + 1) % L;
            float am = std::abs(sm), as = std::abs(ss);
            float d = (am - as) / (am + as + 1e-12f);   // +1 mark, -1 space

            if (state == 0) {
                // Mark-to-space edge: the boxcar crosses zero half a bit after the real start-bit edge
                if (prev > 0 && d <= 0) {
                    state = 1;
                    t = 0;
                    bits = 0;
                    nbits = 0;
                }
            }
            else {
                t += 1;
                // Sample each bit when the one-bit window lies wholly inside it: start bit at 0.5 bit after
                // the crossing, data bits one bit apart after that, stop bit 6 bits after the start sample
                double next = bitLen * 0.5 + nbits * bitLen;
                if (t >= next) {
                    if (nbits == 0) {
                        if (d > 0) { state = 0; }   // the start bit was a glitch
                    }
                    else if (nbits <= 5) {
                        if (d > 0) { bits |= 1 << (nbits - 1); }
                    }
                    else {
                        frames++;
                        if (d > 0) {
                            if (bits == CODE_LTRS) { figs = false; }
                            else if (bits == CODE_FIGS) { figs = true; }
                            else {
                                char c = baudotChar(bits, figs);
                                if (c == ' ' && unshiftOnSpace) { figs = false; }
                                if (c && c != '\r' && c != '\a' && onText) { onText(std::string(1, c)); }
                            }
                        }
                        else { framingErrors++; }
                        state = 0;
                    }
                    nbits++;
                }
            }
            prev = d;
        }
    }

    // ---- PSK31 ---------------------------------------------------------------------------------------
    static const int PSK_SPS = 256;    // 8000 / 31.25
    static const int PSK_BINS = 32;

    void PskDecoder::reset() {
        phase = 0;
        box.assign(PSK_SPS, 0);
        bi = 0;
        sum = 0;
        energy.assign(PSK_BINS, 0);
        n0 = 0;
        prevSym = 0;
        havePrev = false;
        bits.clear();
        q = 0;
        fineHz = 0;
        zeros = 0;
        countdown = PSK_SPS;
    }

    void PskDecoder::process(const cf* x, int n, double carrierHz) {
        if (box.size() != PSK_SPS) { reset(); }
        for (int i = 0; i < n; i++) {
            double w = 2 * PI * (carrierHz + fineHz) / FS;
            cf y = x[i] * cf((float)cos(-phase), (float)sin(-phase));
            phase = std::remainder(phase + w, 2 * PI);
            sum += y - box[bi];
            box[bi] = y;
            bi = (bi + 1) % PSK_SPS;

            // Energy against the position inside the symbol: the matched filter peaks once per symbol
            int pos = (int)(n0 % PSK_SPS);
            int bin = pos / (PSK_SPS / PSK_BINS);
            energy[bin] = energy[bin] * 0.9995f + std::norm(sum);
            n0++;

            if (--countdown > 0) { continue; }
            int best = (int)(std::max_element(energy.begin(), energy.end()) - energy.begin());
            int target = best * (PSK_SPS / PSK_BINS) + PSK_SPS / PSK_BINS / 2;
            int diff = target - pos;
            if (diff > PSK_SPS / 2) { diff -= PSK_SPS; }
            if (diff < -PSK_SPS / 2) { diff += PSK_SPS; }
            countdown = PSK_SPS + (diff / 4 != 0 ? diff / 4 : (diff > 0) - (diff < 0));

            cf z = sum;
            if (!havePrev) {
                prevSym = z;
                havePrev = true;
                continue;
            }
            cf d = z * std::conj(prevSym);
            prevSym = z;
            float mag = std::abs(d);
            if (mag <= 0) { continue; }
            cf d2 = d * d;
            float c = d2.real() / (mag * mag);
            q = q * 0.9f + 0.1f * std::max(c, 0.0f);
            // Residual frequency: the symbol-to-symbol phase step, with the 180 degree flips removed
            double err = std::arg(d2) / 2.0 * (FS / PSK_SPS) / (2 * PI);
            fineHz = std::clamp(fineHz + 0.05 * err, -15.0, 15.0);

            int bit = d.real() > 0 ? 1 : 0;   // no phase change = 1
            if (bit) {
                if (zeros >= 2) { bits = "1"; }
                else { bits += std::string(zeros, '0') + "1"; }
                zeros = 0;
                if (bits.size() > 12) { bits.clear(); }
            }
            else {
                zeros++;
                if (zeros == 2 && !bits.empty()) {
                    int ch = varicodeChar(bits);
                    if (ch >= 0 && q > 0.45f && onText && ch != '\r' && (ch >= 32 || ch == '\n')) { onText(std::string(1, (char)ch)); }
                    bits.clear();
                }
            }
        }
    }

    // ---- Receiver ------------------------------------------------------------------------------------
    Receiver::Receiver() {
        cw.onText = [this](const std::string& s) { if (onText) { onText(s); } };
        rtty.onText = [this](const std::string& s) { if (onText) { onText(s); } };
        psk.onText = [this](const std::string& s) { if (onText) { onText(s); } };
        reset();
    }

    void Receiver::reset() {
        cw.reset();
        rtty.reset();
        psk.reset();
        finder.clear();
        sinceFind = 0;
        locked = false;
        misses = 0;
        undecoded = 0;
        snrDb = 0;
    }

    void Receiver::setMode(int m) {
        if (m == md) { return; }
        md = m;
        reset();
    }

    void Receiver::decode(const cf* x, int n) {
        switch (md) {
        case MODE_CW: cw.process(x, n, toneHz); break;
        case MODE_RTTY: rtty.process(x, n, toneHz); break;
        case MODE_PSK31: psk.process(x, n, toneHz); break;
        }
    }

    // Decoders only run while a signal is locked (noise would print junk). Samples that arrive while
    // searching are kept by the tone finder, and replayed once it locks, so the first characters aren't lost.
    void Receiver::process(const cf* x, int n) {
        finder.push(x, n);
        sinceFind += n;
        bool wasLocked = locked;
        if (sinceFind >= (int)(FS / 4)) {
            sinceFind = 0;
            double f, snr;
            bool ok = finder.find(md, rtty.shiftHz, f, snr);
            snrDb = snr;
            if (ok) {
                misses = 0;
                // PSK31's fine loop tracks small errors itself: only re-centre on a real jump
                double tol = md == MODE_PSK31 ? 15.0 : (md == MODE_RTTY ? 25.0 : 30.0);
                double now = toneHz + (md == MODE_PSK31 ? psk.freqError() : 0.0);
                if (afc && (!locked || std::abs(f - now) > tol)) {
                    if (md == MODE_PSK31 && locked) { psk.reset(); }
                    toneHz = f;
                }
                locked = true;
            }
            else if (++misses >= 8) {   // 2 s without a signal
                locked = false;
            }
        }
        if (!locked) {
            undecoded = std::min(undecoded + (size_t)n, finder.samples().size());
            return;
        }
        if (!wasLocked) {
            // Just locked: decode what came in while searching, this block included
            const auto& b = finder.samples();
            size_t k = std::min(undecoded + (size_t)n, b.size());
            if (md == MODE_PSK31) { psk.reset(); }
            if (md == MODE_RTTY) { rtty.reset(); }
            if (md == MODE_CW) {
                // Learn the speed and levels from this audio first, so its first letters decode right too
                TextSink keep = cw.onText;
                cw.onText = nullptr;
                cw.process(b.data() + (b.size() - k), (int)k, toneHz);
                cw.onText = keep;
                cw.restart();
            }
            decode(b.data() + (b.size() - k), (int)k);
            undecoded = 0;
            return;
        }
        decode(x, n);
    }
    // ---- Generators -----------------------------------------------------------------------------------
    static void tone(std::vector<cf>& out, double& ph, double f, double amp, size_t n) {
        double w = 2 * PI * f / FS;
        for (size_t i = 0; i < n; i++) {
            out.push_back(cf((float)(amp * cos(ph)), (float)(amp * sin(ph))));
            ph += w;
        }
    }

    std::vector<cf> makeCw(const std::string& msg, double wpm, double toneHz, double amp) {
        std::vector<cf> out;
        double dot = 1.2 / wpm;   // seconds
        size_t nd = (size_t)(dot * FS);
        double ph = 0;
        auto key = [&](size_t len, bool on) {
            size_t ramp = (size_t)(0.004 * FS);
            double w = 2 * PI * toneHz / FS;
            for (size_t i = 0; i < len; i++) {
                double a = 0;
                if (on) {
                    a = amp;
                    if (i < ramp) { a *= 0.5 - 0.5 * cos(PI * i / ramp); }
                    if (len - i < ramp) { a *= 0.5 - 0.5 * cos(PI * (len - i) / ramp); }
                }
                out.push_back(cf((float)(a * cos(ph)), (float)(a * sin(ph))));
                ph += w;
            }
        };
        key((size_t)(0.5 * FS), false);
        for (char c : msg) {
            if (c == ' ') {
                key(nd * 4, false);   // 3 already sent after the last character + 4 = 7
                continue;
            }
            std::string code = morseCode(c);
            for (size_t k = 0; k < code.size(); k++) {
                key(code[k] == '-' ? nd * 3 : nd, true);
                key(nd, false);
            }
            key(nd * 2, false);
        }
        key((size_t)(0.5 * FS), false);
        return out;
    }

    std::vector<cf> makeRtty(const std::string& msg, double baud, double shiftHz, double centreHz, double amp, bool reverse) {
        std::vector<cf> out;
        double ph = 0;
        double fm = centreHz + (reverse ? -shiftHz / 2 : shiftHz / 2);
        double fsp = centreHz + (reverse ? shiftHz / 2 : -shiftHz / 2);
        double bitLen = FS / baud, tpos = 0;
        auto bit = [&](bool mark, double len) {
            double end = tpos + len * bitLen;
            size_t n = (size_t)std::lround(end) - (size_t)std::lround(tpos);
            tone(out, ph, mark ? fm : fsp, amp, n);
            tpos = end;
        };
        auto send = [&](int code) {
            bit(false, 1);
            for (int k = 0; k < 5; k++) { bit((code >> k) & 1, 1); }
            bit(true, 1.5);
        };
        bit(true, 40);   // idle mark
        bool figs = false;
        send(CODE_LTRS);
        for (char c : msg) {
            bool want = figs;
            int code = baudotCode(c, want);
            if (code < 0) { continue; }
            if (want != figs) {
                send(want ? CODE_FIGS : CODE_LTRS);
                figs = want;
            }
            send(code);
            // Receivers that unshift on space expect the sender to re-send FIGS after a space
            if (c == ' ') { figs = false; }
        }
        bit(true, 40);
        return out;
    }

    std::vector<cf> makePsk31(const std::string& msg, double carrierHz, double amp) {
        std::string bits(32, '0');   // preamble: phase reversals
        for (char c : msg) {
            const char* v = varicode((unsigned char)c & 127);
            if (v) { bits += std::string(v) + "00"; }
        }
        bits += std::string(32, '1');   // postamble: steady carrier
        std::vector<cf> out;
        double ph = 0, w = 2 * PI * carrierHz / FS;
        float prev = 1, cur = 1;
        for (char b : bits) {
            cur = b == '0' ? -prev : prev;
            for (int i = 0; i < PSK_SPS; i++) {
                double s = 0.5 + 0.5 * cos(PI * i / PSK_SPS);   // from the previous symbol to this one
                double a = amp * (prev * s + cur * (1 - s));
                out.push_back(cf((float)(a * cos(ph)), (float)(a * sin(ph))));
                ph += w;
            }
            prev = cur;
        }
        for (int i = 0; i < 4000; i++) {
            out.push_back(cf((float)(amp * prev * cos(ph)), (float)(amp * prev * sin(ph))));
            ph += w;
        }
        return out;
    }
}
