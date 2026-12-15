// Synthetic signal generators shared by the signal identifier test and the classifier trainer.
#pragma once
#include "sigid/learned.h"
#include "sigid/sigid.h"
#include <string>
#include <functional>
#include <random>
#include <vector>

using namespace sigid;
static std::mt19937 rng(12345);

static double gauss() {
    static std::normal_distribution<double> g(0.0, 1.0);
    return g(rng);
}
static int randInt(int n) { return std::uniform_int_distribution<int>(0, n - 1)(rng); }

// Linear interpolation of a low-rate real sequence at time t (seconds)
static double sampleAt(const std::vector<double>& v, double rate, double t) {
    double p = t * rate;
    size_t i = (size_t)p;
    if (i + 1 >= v.size()) { return v.back(); }
    double fr = p - i;
    return v[i] * (1 - fr) + v[i + 1] * fr;
}

// Band-limited noise "speech" with a syllable-like envelope, RMS ~0.35.
// Made at 96 kHz so linear interpolation up to the scene rate leaves no
// artefacts inside the channel (interpolation kinks repeat at the audio rate).
static const double AUDIO_RATE = 96000.0;
static std::vector<double> speechAudio(double dur) {
    double fa = AUDIO_RATE;
    size_t n = (size_t)(dur * fa) + 2;
    std::vector<double> a(n);
    double lp = 0.0, lp2 = 0.0, hp = 0.0, prev = 0.0;
    double aLp = 1.0 - std::exp(-2 * PI * 3000.0 / fa);
    double aHp = std::exp(-2 * PI * 300.0 / fa);
    for (size_t i = 0; i < n; i++) {
        double w = gauss();
        lp += aLp * (w - lp);          // ~3 kHz low-pass (2 poles)
        lp2 += aLp * (lp - lp2);
        hp = aHp * (hp + lp2 - prev);  // ~300 Hz high-pass
        prev = lp2;
        double env = 0.6 + 0.4 * std::sin(2 * PI * 4.0 * i / fa);
        a[i] = hp * env;
    }
    double s2 = 0;
    for (double v : a) { s2 += v * v; }
    double k = 0.35 / std::sqrt(s2 / n);
    for (double& v : a) { v *= k; }
    return a;
}

// Root-raised-cosine taps
static std::vector<double> rrc(int sps, double beta, int spanSym) {
    int n = sps * spanSym + 1;
    std::vector<double> h(n);
    double sum = 0;
    for (int i = 0; i < n; i++) {
        double t = (i - (n - 1) / 2.0) / sps;
        double v;
        if (std::abs(t) < 1e-9) { v = 1 - beta + 4 * beta / PI; }
        else if (std::abs(std::abs(4 * beta * t) - 1) < 1e-9) {
            v = beta / std::sqrt(2) * ((1 + 2 / PI) * std::sin(PI / (4 * beta)) + (1 - 2 / PI) * std::cos(PI / (4 * beta)));
        }
        else {
            v = (std::sin(PI * t * (1 - beta)) + 4 * beta * t * std::cos(PI * t * (1 + beta))) / (PI * t * (1 - 16 * beta * beta * t * t));
        }
        h[i] = v;
        sum += v * v;
    }
    for (double& v : h) { v /= std::sqrt(sum); }
    return h;
}

struct Scene {
    double fs = 2e6;
    double center;
    double dur = 0.15;
    std::vector<cf> x;
    Scene(double center, double duration = 0.15) : center(center), dur(duration) { x.assign((size_t)(fs * dur), cf(0, 0)); }

    // Add a complex baseband generator g(t) -> cf at absolute frequency f
    void add(double f, const std::function<cf(double)>& g) {
        double off = f - center;
        for (size_t i = 0; i < x.size(); i++) {
            double t = i / fs;
            double ph = 2 * PI * off * t;
            x[i] += g(t) * cf((float)std::cos(ph), (float)std::sin(ph));
        }
    }

    void noise(double sigma) {
        for (auto& s : x) { s += cf((float)(sigma * gauss()), (float)(sigma * gauss())); }
    }
};

// FM from an instantaneous-frequency function (Hz), integrated at the scene rate
static void addFm(Scene& s, double f, double amp, const std::function<double(double)>& freqHz) {
    double phase = 0.0;
    double off = f - s.center;
    double p0 = 2 * PI * (rng() % 1000) / 1000.0;
    for (size_t i = 0; i < s.x.size(); i++) {
        double t = i / s.fs;
        phase += 2 * PI * (off + freqHz(t)) / s.fs;
        s.x[i] += cf((float)(amp * std::cos(phase + p0)), (float)(amp * std::sin(phase + p0)));
    }
}

static void addAmVoice(Scene& s, double f, double amp) {
    auto a = speechAudio(s.dur);
    s.add(f, [&](double t) { return cf((float)(amp * (1.0 + 0.8 * sampleAt(a, AUDIO_RATE, t))), 0.0f); });
}

static void addNfmVoice(Scene& s, double f, double amp) {
    auto a = speechAudio(s.dur);
    addFm(s, f, amp, [&](double t) { return 2500.0 / 0.35 * 0.5 * sampleAt(a, AUDIO_RATE, t); });
}

static void addCarrier(Scene& s, double f, double amp) {
    s.add(f, [&](double) { return cf((float)amp, 0.0f); });
}

static void addAcars(Scene& s, double f, double amp) {
    // MSK audio: 1800 Hz subcarrier, phase steps +-90 deg per 2400 bps bit
    size_t nbits = (size_t)(s.dur * 2400) + 2;
    std::vector<double> theta(nbits + 1, 0.0);
    for (size_t k = 0; k < nbits; k++) { theta[k + 1] = theta[k] + (randInt(2) ? PI / 2 : -PI / 2); }
    s.add(f, [&](double t) {
        double bt = t * 2400.0;
        size_t k = (size_t)bt;
        double th = theta[k] + (bt - k) * (theta[k + 1] - theta[k]);
        double audio = std::cos(2 * PI * 1800.0 * t + th);
        return cf((float)(amp * (1.0 + 0.6 * audio)), 0.0f);
    });
}

static void addTetra(Scene& s, double f, double amp) {
    // pi/4-DQPSK, 18 ksym/s, RRC 0.35, built at 8 samples/symbol then interpolated
    int sps = 8;
    double rate = 18000.0 * sps;
    size_t nsym = (size_t)(s.dur * 18000) + 20;
    auto h = rrc(sps, 0.35, 8);
    std::vector<cf> up(nsym * sps, cf(0, 0));
    double ph = 0.0;
    const double steps[4] = { PI / 4, 3 * PI / 4, -PI / 4, -3 * PI / 4 };
    for (size_t k = 0; k < nsym; k++) {
        ph += steps[randInt(4)];
        up[k * sps] = cf((float)std::cos(ph), (float)std::sin(ph));
    }
    std::vector<double> re(up.size()), im(up.size());
    for (size_t i = 0; i < up.size(); i++) {
        cf acc(0, 0);
        for (size_t j = 0; j < h.size() && j <= i; j++) { acc += (float)h[j] * up[i - j]; }
        re[i] = acc.real() * sps;
        im[i] = acc.imag() * sps;
    }
    s.add(f, [&](double t) { return cf((float)(amp * sampleAt(re, rate, t)), (float)(amp * sampleAt(im, rate, t))); });
}

// Smoothed NRZ frequency for FSK: each symbol's deviation, low-pass filtered
static std::vector<double> fskFreqs(double baud, int sps, size_t nsym, const std::function<double()>& pick, double smoothSym) {
    std::vector<double> v(nsym * sps);
    for (size_t k = 0; k < nsym; k++) {
        double d = pick();
        for (int i = 0; i < sps; i++) { v[k * sps + i] = d; }
    }
    // Gaussian-ish smoothing with repeated one-pole passes
    double a = 1.0 / (smoothSym * sps);
    for (int pass = 0; pass < 3; pass++) {
        double y = v[0];
        for (auto& s : v) { y += a * (s - y); s = y; }
    }
    return v;
}

static void addDmr(Scene& s, double f, double amp) {
    const double dev[4] = { -1944, -648, 648, 1944 };
    int sps = 10;
    auto v = fskFreqs(4800, sps, (size_t)(s.dur * 4800) + 4, [&]() { return dev[randInt(4)]; }, 0.15);
    addFm(s, f, amp, [&](double t) { return sampleAt(v, 4800.0 * sps, t); });
}

// Digital voice: random 4FSK symbols with a frame sync word (hex dibits: 01 +3, 00 +1, 10 -1, 11 -3) every
// `frame` symbols, starting at a random point of the frame
static void addVoice4fsk(Scene& s, double f, double amp, double rate, const char* syncHex, int frame, double outerDev) {
    std::vector<int> sync;
    for (const char* p = syncHex; *p; p++) {
        int v = (*p >= '0' && *p <= '9') ? *p - '0' : (*p & ~0x20) - 'A' + 10;
        static const int lv[4] = { 1, 3, -1, -3 };
        sync.push_back(lv[(v >> 2) & 3]);
        sync.push_back(lv[v & 3]);
    }
    int sps = (int)std::lround(48000.0 / rate);
    size_t k = (size_t)randInt(frame);
    auto v = fskFreqs(rate, sps, (size_t)(s.dur * rate) + 4, [&]() {
        size_t pos = k++ % (size_t)frame;
        int lvl = pos < sync.size() ? sync[pos] : (randInt(4) * 2 - 3);
        return lvl * outerDev / 3.0;
    }, 0.15);
    addFm(s, f, amp, [&](double t) { return sampleAt(v, rate * sps, t); });
}

// D-STAR: GMSK 4800 bit/s, +-1.2 kHz, with the 24-bit voice sync every 2016 bits (420 ms)
static void addDstar(Scene& s, double f, double amp) {
    static const char* SYNC = "101010101011010001101000";
    int sps = 10;
    size_t k = (size_t)randInt(2016);
    auto v = fskFreqs(4800, sps, (size_t)(s.dur * 4800) + 4, [&]() {
        size_t pos = k++ % 2016;
        int b = pos < 24 ? SYNC[pos] == '1' : randInt(2);
        return b ? 1200.0 : -1200.0;
    }, 0.25);
    addFm(s, f, amp, [&](double t) { return sampleAt(v, 4800.0 * sps, t); });
}

static void addPocsag(Scene& s, double f, double amp) {
    int sps = 20;
    auto v = fskFreqs(1200, sps, (size_t)(s.dur * 1200) + 4, [&]() { return randInt(2) ? 4500.0 : -4500.0; }, 0.1);
    addFm(s, f, amp, [&](double t) { return sampleAt(v, 1200.0 * sps, t); });
}

// LoRa: each symbol is an up-chirp across bw in 2^sf / bw seconds, cyclically shifted by its value
static void addLora(Scene& s, double f, double amp, int sf, double bw, bool down = false) {
    const double T = std::pow(2.0, sf) / bw;
    std::vector<double> shift((size_t)(s.dur / T) + 2);
    for (auto& v : shift) { v = randInt(1 << sf) / std::pow(2.0, sf); }
    addFm(s, f, amp, [&, T](double t) {
        double u = t / T;
        size_t k = (size_t)u;
        double frac = u - k + shift[k];
        frac -= std::floor(frac);
        double v = -bw / 2 + frac * bw;
        return down ? -v : v;
    });
}

static void addAis(Scene& s, double f, double amp) {
    // GMSK, BT = 0.4, h = 0.5 (+-2400 Hz): NRZ through a Gaussian filter
    int sps = 16;
    size_t nsym = (size_t)(s.dur * 9600) + 8;
    std::vector<double> nrz(nsym * sps);
    for (size_t k = 0; k < nsym; k++) {
        double d = randInt(2) ? 2400.0 : -2400.0;
        for (int i = 0; i < sps; i++) { nrz[k * sps + i] = d; }
    }
    double sigma = std::sqrt(std::log(2.0)) / (2 * PI * 0.4) * sps; // in samples
    int half = (int)std::ceil(3 * sigma);
    std::vector<double> g(2 * half + 1);
    double gs = 0;
    for (int i = -half; i <= half; i++) { g[i + half] = std::exp(-0.5 * i * i / (sigma * sigma)); gs += g[i + half]; }
    std::vector<double> v(nrz.size(), 0.0);
    for (size_t i = 0; i < nrz.size(); i++) {
        double acc = 0;
        for (int j = -half; j <= half; j++) {
            long k = (long)i + j;
            if (k >= 0 && k < (long)nrz.size()) { acc += g[j + half] * nrz[k]; }
        }
        v[i] = acc / gs;
    }
    addFm(s, f, amp, [&](double t) { return sampleAt(v, 9600.0 * sps, t); });
}

static void addWfmStereo(Scene& s, double f, double amp) {
    auto l = speechAudio(s.dur), r = speechAudio(s.dur);
    addFm(s, f, amp, [&](double t) {
        double L = sampleAt(l, AUDIO_RATE, t), R = sampleAt(r, AUDIO_RATE, t);
        double comp = 0.45 * (L + R) + 0.1 * std::cos(2 * PI * 19000 * t) + 0.45 * (L - R) * std::cos(2 * PI * 38000 * t);
        return 75000.0 * comp;
    });
}


// ---- Parametric generators for training the learned classifier ----

// FSK with levels (2 or 4) frequencies spread over +-devHz, smoothing in symbols (0.1 = sharp, 0.4 = soft)
static void addFskParam(Scene& s, double f, double amp, double baud, double devHz, int levels, double smoothSym) {
    int sps = std::max(4, (int)(48000.0 / baud));
    auto v = fskFreqs(baud, sps, (size_t)(s.dur * baud) + 4, [&]() {
        int k = randInt(levels);
        return levels == 2 ? (k ? devHz : -devHz) : devHz * (2.0 * k - 3.0) / 3.0;
    }, smoothSym);
    addFm(s, f, amp, [&](double t) { return sampleAt(v, baud * sps, t); });
}

// GMSK (modulation index 0.5) with Gaussian filter BT
static void addGmskParam(Scene& s, double f, double amp, double baud, double bt) {
    int sps = 16;
    size_t nsym = (size_t)(s.dur * baud) + 8;
    double dev = baud / 4.0;
    std::vector<double> nrz(nsym * sps);
    for (size_t k = 0; k < nsym; k++) {
        double d = randInt(2) ? dev : -dev;
        for (int i = 0; i < sps; i++) { nrz[k * sps + i] = d; }
    }
    double sigma = std::sqrt(std::log(2.0)) / (2 * PI * bt) * sps;
    int half = (int)std::ceil(3 * sigma);
    std::vector<double> g(2 * half + 1);
    double gs = 0;
    for (int i = -half; i <= half; i++) { g[i + half] = std::exp(-0.5 * i * i / (sigma * sigma)); gs += g[i + half]; }
    std::vector<double> v(nrz.size(), 0.0);
    for (size_t i = 0; i < nrz.size(); i++) {
        double acc = 0;
        for (int j = -half; j <= half; j++) {
            long k = (long)i + j;
            if (k >= 0 && k < (long)nrz.size()) { acc += g[j + half] * nrz[k]; }
        }
        v[i] = acc / gs;
    }
    addFm(s, f, amp, [&](double t) { return sampleAt(v, baud * sps, t); });
}

// Linear PSK through an RRC filter: pi/4-DQPSK (pi4 = true) or plain QPSK
static void addPskParam(Scene& s, double f, double amp, double baud, bool pi4, double beta) {
    int sps = 8;
    double rate = baud * sps;
    size_t nsym = (size_t)(s.dur * baud) + 20;
    auto h = rrc(sps, beta, 8);
    std::vector<cf> up(nsym * sps, cf(0, 0));
    double ph = 0.0;
    const double steps[4] = { PI / 4, 3 * PI / 4, -PI / 4, -3 * PI / 4 };
    for (size_t k = 0; k < nsym; k++) {
        if (pi4) { ph += steps[randInt(4)]; }
        else { ph = PI / 4 + PI / 2 * randInt(4); }
        up[k * sps] = cf((float)std::cos(ph), (float)std::sin(ph));
    }
    std::vector<double> re(up.size()), im(up.size());
    for (size_t i = 0; i < up.size(); i++) {
        cf acc(0, 0);
        for (size_t j = 0; j < h.size() && j <= i; j++) { acc += (float)h[j] * up[i - j]; }
        re[i] = acc.real() * sps;
        im[i] = acc.imag() * sps;
    }
    s.add(f, [&](double t) { return cf((float)(amp * sampleAt(re, rate, t)), (float)(amp * sampleAt(im, rate, t))); });
}

// Upper sideband voice: the analytic signal of speech (Hilbert transform by FFT)
static void addSsb(Scene& s, double f, double amp) {
    auto a = speechAudio(s.dur);
    size_t n = nextPow2(a.size());
    std::vector<cf> X(n, cf(0, 0));
    for (size_t i = 0; i < a.size(); i++) { X[i] = cf((float)a[i], 0); }
    FFT fft(n);
    fft.forward(X.data());
    for (size_t k = 1; k < n / 2; k++) { X[k] *= 2.0f; }
    for (size_t k = n / 2 + 1; k < n; k++) { X[k] = 0; }
    // inverse via conjugation
    for (auto& v : X) { v = std::conj(v); }
    fft.forward(X.data());
    std::vector<double> re(a.size()), im(a.size());
    for (size_t i = 0; i < a.size(); i++) {
        cf v = std::conj(X[i]) / (float)n;
        re[i] = v.real() * 2.0;
        im[i] = v.imag() * 2.0;
    }
    s.add(f, [&](double t) { return cf((float)(amp * sampleAt(re, AUDIO_RATE, t)), (float)(amp * sampleAt(im, AUDIO_RATE, t))); });
}

// On-off keying: pulses of widthUs at random gaps (a short-range device or remote)
static void addOok(Scene& s, double f, double amp, double widthUs) {
    std::vector<double> env((size_t)(s.dur * 1e6 / 4) + 2, 0.0);   // 4 us steps
    double t = 200.0 * randInt(10);
    while (t < s.dur * 1e6) {
        double w = widthUs * (randInt(2) ? 1 : 3);
        for (double u = t; u < t + w && u / 4 < env.size(); u += 4) { env[(size_t)(u / 4)] = 1.0; }
        t += w + widthUs * (randInt(2) ? 1 : 3);
    }
    s.add(f, [&](double tt) { return cf((float)(amp * sampleAt(env, 250000.0, tt)), 0.0f); });
}

// Wideband FM, optionally with the stereo pilot and multiplex
static void addWfm(Scene& s, double f, double amp, bool stereo, double devHz) {
    auto l = speechAudio(s.dur), r = speechAudio(s.dur);
    addFm(s, f, amp, [&](double t) {
        double L = sampleAt(l, AUDIO_RATE, t), R = sampleAt(r, AUDIO_RATE, t);
        double comp = stereo ? 0.45 * (L + R) + 0.1 * std::cos(2 * PI * 19000 * t) + 0.45 * (L - R) * std::cos(2 * PI * 38000 * t) : L;
        return devHz * comp;
    });
}

static void addNfmParam(Scene& s, double f, double amp, double devHz) {
    auto a = speechAudio(s.dur);
    addFm(s, f, amp, [&](double t) { return devHz / 0.35 * 0.5 * sampleAt(a, AUDIO_RATE, t); });
}

static void addAmParam(Scene& s, double f, double amp, double depth) {
    auto a = speechAudio(s.dur);
    s.add(f, [&](double t) { return cf((float)(amp * (1.0 + depth * sampleAt(a, AUDIO_RATE, t))), 0.0f); });
}
// ---- One random signal of a modulation family through the full analyzer (training and evaluation) ----

static double urand(double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); }
static double logRand(double a, double b) { return std::exp(urand(std::log(a), std::log(b))); }

// One random signal of the family; returns false if the analyzer found nothing at the right place
static bool sample(int fam, std::vector<float>& feat, std::string& desc, double ampLo = 0.004, double ampHi = 0.08, int* predicted = nullptr) {
    double center = 300e6;
    Scene s(center);
    double off = urand(-500e3, 500e3);
    double f = center + off;
    double amp = logRand(ampLo, ampHi);
    char b[96];
    switch (fam) {
    case FAM_CW:
        addCarrier(s, f, amp * 0.5);
        snprintf(b, sizeof(b), "carrier");
        break;
    case FAM_AM: {
        double d = urand(0.3, 0.95);
        addAmParam(s, f, amp, d);
        snprintf(b, sizeof(b), "AM depth %.2f", d);
        break;
    }
    case FAM_NFM: {
        double dev = urand(1500, 5000);
        addNfmParam(s, f, amp, dev);
        snprintf(b, sizeof(b), "NFM dev %.0f", dev);
        break;
    }
    case FAM_WFM: {
        bool st = randInt(2);
        double dev = urand(40e3, 75e3);
        addWfm(s, f, std::max(amp, ampLo * 5), st, dev);
        snprintf(b, sizeof(b), "WFM %s dev %.0f", st ? "stereo" : "mono", dev);
        break;
    }
    case FAM_FSK2: {
        double baud = logRand(300, 10000), h = urand(0.7, 2.5), sm = urand(0.08, 0.3);
        addFskParam(s, f, amp, baud, std::max(300.0, h * baud / 2), 2, sm);
        snprintf(b, sizeof(b), "2FSK %.0f Bd h %.2f", baud, h);
        break;
    }
    case FAM_FSK4: {
        double baud = logRand(1200, 6000), k = urand(0.3, 0.6), sm = urand(0.1, 0.2);
        addFskParam(s, f, amp, baud, k * baud, 4, sm);
        snprintf(b, sizeof(b), "4FSK %.0f Bd dev %.0f", baud, k * baud);
        break;
    }
    case FAM_GMSK: {
        double baud = logRand(2400, 20000), bt = urand(0.25, 0.5);
        addGmskParam(s, f, amp, baud, bt);
        snprintf(b, sizeof(b), "GMSK %.0f Bd BT %.2f", baud, bt);
        break;
    }
    case FAM_PI4DQPSK:
    case FAM_QPSK: {
        double baud = logRand(2400, 36000), beta = urand(0.2, 0.5);
        addPskParam(s, f, amp, baud, fam == FAM_PI4DQPSK, beta);
        snprintf(b, sizeof(b), "%s %.0f Bd beta %.2f", fam == FAM_PI4DQPSK ? "pi/4" : "QPSK", baud, beta);
        break;
    }
    case FAM_SSB:
        addSsb(s, f, amp);
        snprintf(b, sizeof(b), "USB voice");
        break;
    case FAM_OOK: {
        double w = logRand(100, 1000);
        addOok(s, f, amp, w);
        snprintf(b, sizeof(b), "OOK %.0f us", w);
        break;
    }
    }
    desc = b;
    s.noise(0.01);
    Analyzer an;
    an.analyze(s.x.data(), s.x.size(), s.fs, s.center);
    const TrackedSignal* best = nullptr;
    for (const auto& t : an.signals()) {
        double tol = std::max(5000.0, t.bandwidthHz / 2);
        if (std::abs(t.freqHz - f) < tol && (!best || t.snrDb > best->snrDb)) { best = &t; }
    }
    if (!best || best->feat.envelopeCvNoise <= 0) { return false; }
    feat = featureVector(best->feat);
    if (predicted) { *predicted = best->feat.learnedFamily; }
    return true;
}


// Whatever `make` adds, switched on for onSec out of every periodSec (from a random phase), with 0.3 ms power
// ramps: a TDMA handset's bursts
static void addGated(Scene& s, double onSec, double periodSec, const std::function<void(Scene&)>& make) {
    Scene t(s.center, s.dur);
    make(t);
    double phase = urand(0.0, periodSec);
    const double ramp = 0.0003;
    for (size_t i = 0; i < s.x.size(); i++) {
        double u = std::fmod(i / s.fs + phase, periodSec);
        double g = 0.0;
        if (u < onSec) {
            g = 1.0;
            if (u < ramp) { g = 0.5 - 0.5 * std::cos(PI * u / ramp); }
            else if (onSec - u < ramp) { g = 0.5 - 0.5 * std::cos(PI * (onSec - u) / ramp); }
        }
        s.x[i] += t.x[i] * (float)g;
    }
}
