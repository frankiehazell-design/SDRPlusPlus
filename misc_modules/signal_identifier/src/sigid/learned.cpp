#include "learned.h"
#include <cmath>

#if __has_include("model_weights.h")
#include "model_weights.h"
#define SIGID_HAVE_MODEL 1
#else
#define SIGID_HAVE_MODEL 0
#endif

namespace sigid {
    const char* familyName(int fam) {
        static const char* n[FAMILY_COUNT] = { "CW", "AM", "NFM", "WFM", "2FSK", "4FSK", "GMSK", "pi/4-DQPSK", "QPSK", "SSB", "OOK" };
        return (fam >= 0 && fam < FAMILY_COUNT) ? n[fam] : "?";
    }

    std::vector<float> featureVector(const Features& f) {
        double bw = std::max(f.bandwidthHz, 100.0);
        float cvExcess = std::sqrt(std::max(0.0f, f.envelopeCv * f.envelopeCv - f.envelopeCvNoise * f.envelopeCvNoise));
        std::vector<float> v = {
            (float)std::log10(bw),
            f.snrDb / 30.0f,
            cvExcess,
            f.envelopeCv,
            f.carrierRatio,
            f.symbolRate > 0 ? f.symbolLineDb / 20.0f : 0.0f,
            f.symbolRate > 0 && f.symbolLineFromEnvelope ? 1.0f : 0.0f,
            f.fskLevels == 2 ? 1.0f : 0.0f,
            f.fskLevels == 4 ? 1.0f : 0.0f,
            f.pi4Metric,
            f.stereoPilot ? 1.0f : 0.0f,
            (float)std::log10(f.fmDeviationHz + 1.0),
            (float)std::log10(f.symbolRate + 1.0),
            (float)std::min(2.0, f.fmDeviationHz / bw),
            (float)std::min(2.0, f.symbolRate / bw),
            (float)std::log(std::max(1e-3f, f.envKurtosis)),
            (float)std::log(std::max(1e-3f, f.freqKurtosis)),
            f.spectralFlatness,
            f.acarsTones ? 1.0f : 0.0f,
        };
        return v;
    }

    Prediction predictFamily(const Features& f) {
        Prediction p;
#if SIGID_HAVE_MODEL
        static_assert(model::IN == FEATURE_COUNT && model::OUT == FAMILY_COUNT, "model_weights.h does not match the feature set");
        auto x = featureVector(f);
        float h[model::HID];
        for (int j = 0; j < model::HID; j++) {
            float a = model::B1[j];
            for (int i = 0; i < model::IN; i++) { a += model::W1[j][i] * ((x[i] - model::MEAN[i]) / model::STD[i]); }
            h[j] = std::tanh(a);
        }
        float z[model::OUT], mx = -1e30f;
        for (int k = 0; k < model::OUT; k++) {
            float a = model::B2[k];
            for (int j = 0; j < model::HID; j++) { a += model::W2[k][j] * h[j]; }
            z[k] = a;
            mx = std::max(mx, a);
        }
        float sum = 0;
        for (int k = 0; k < model::OUT; k++) {
            p.probs[k] = std::exp(z[k] - mx);
            sum += p.probs[k];
        }
        for (int k = 0; k < model::OUT; k++) {
            p.probs[k] /= sum;
            if (p.probs[k] > p.prob) {
                p.prob = p.probs[k];
                p.family = k;
            }
        }
        p.available = true;
#else
        (void)f;
#endif
        return p;
    }
}
