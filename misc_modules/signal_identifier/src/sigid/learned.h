#pragma once
#include "sigid.h"
#include <vector>

// Learned modulation classifier: a small neural network (one hidden layer) trained offline on synthetic signals
// (test/sigid_train.cpp writes model_weights.h). It names the modulation family; the hand-written rules in
// classifier.cpp still decide the protocol from symbol rate, bandwidth and frequency.
namespace sigid {
    enum Family { FAM_CW, FAM_AM, FAM_NFM, FAM_WFM, FAM_FSK2, FAM_FSK4, FAM_GMSK, FAM_PI4DQPSK, FAM_QPSK, FAM_SSB, FAM_OOK, FAMILY_COUNT };
    const char* familyName(int fam);

    const int FEATURE_COUNT = 19;
    std::vector<float> featureVector(const Features& f);

    struct Prediction {
        bool available = false;   // false when no trained model is built in
        int family = -1;
        float prob = 0.0f;
        float probs[FAMILY_COUNT] = {};
    };
    Prediction predictFamily(const Features& f);
}
