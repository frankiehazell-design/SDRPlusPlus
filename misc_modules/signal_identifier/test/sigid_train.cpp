// Trains the learned modulation classifier and writes src/sigid/model_weights.h.
//   sigid_train <samples per family> <output header> [real_features.csv]
// real_features.csv (optional): measurements of real, known signals (lines "family,split,oldPrediction,f1..f19",
// written by a tool that runs the Analyzer over recordings). "train" rows are added to the training set, weighted
// up; "test" rows (later in each recording) are only used to report real-signal accuracy, old model and new.
// Each sample is a 2 MS/s scene with one randomly parametrised signal plus noise, analysed by the same Analyzer the
// module uses, so the network learns from exactly the measurements it will see.
#include "sigid/learned.h"
#include "synth.h"
#include <algorithm>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>

struct Net {
    static const int IN = FEATURE_COUNT, HID = 32, OUT = FAMILY_COUNT;
    float W1[HID][IN], B1[HID], W2[OUT][HID], B2[OUT];
    float mean[IN], sd[IN];
};

static void forward(const Net& n, const float* x, float* h, float* p) {
    for (int j = 0; j < Net::HID; j++) {
        float a = n.B1[j];
        for (int i = 0; i < Net::IN; i++) { a += n.W1[j][i] * x[i]; }
        h[j] = std::tanh(a);
    }
    float mx = -1e30f;
    for (int k = 0; k < Net::OUT; k++) {
        float a = n.B2[k];
        for (int j = 0; j < Net::HID; j++) { a += n.W2[k][j] * h[j]; }
        p[k] = a;
        mx = std::max(mx, a);
    }
    float s = 0;
    for (int k = 0; k < Net::OUT; k++) {
        p[k] = std::exp(p[k] - mx);
        s += p[k];
    }
    for (int k = 0; k < Net::OUT; k++) { p[k] /= s; }
}

int main(int argc, char** argv) {
    int perFamily = argc > 1 ? atoi(argv[1]) : 150;
    std::string outPath = argc > 2 ? argv[2] : "model_weights.h";
    std::string realPath = argc > 3 ? argv[3] : "";
    const int REAL_WEIGHT = 5;   // each real training row counts this many times
    std::vector<std::vector<float>> X;
    std::vector<int> Y;
    for (int fam = 0; fam < FAMILY_COUNT; fam++) {
        int got = 0, tries = 0;
        while (got < perFamily && tries < perFamily * 3) {
            tries++;
            std::vector<float> v;
            std::string d;
            if (!sample(fam, v, d)) { continue; }
            X.push_back(v);
            Y.push_back(fam);
            got++;
        }
        printf("%-11s %d samples (%d tries)\n", familyName(fam), got, tries);
        fflush(stdout);
    }

    // Shuffle, 80/20 split
    std::vector<size_t> idx(X.size());
    for (size_t i = 0; i < idx.size(); i++) { idx[i] = i; }
    std::shuffle(idx.begin(), idx.end(), rng);
    size_t nTrain = idx.size() * 4 / 5;

    // Real measurements: training rows join the training part; test rows are kept apart
    std::vector<std::vector<float>> RX;
    std::vector<int> RY, ROld;
    int realTrain = 0;
    if (!realPath.empty()) {
        std::ifstream in(realPath);
        std::string line;
        std::vector<size_t> extra;
        while (std::getline(in, line)) {
            std::stringstream ss(line);
            std::string tok;
            std::vector<std::string> t;
            while (std::getline(ss, tok, ',')) { t.push_back(tok); }
            if ((int)t.size() != 3 + FEATURE_COUNT) { continue; }
            std::vector<float> v;
            for (int i = 0; i < FEATURE_COUNT; i++) { v.push_back(std::stof(t[3 + i])); }
            int fam = std::stoi(t[0]);
            if (t[1] == "train") {
                for (int k = 0; k < REAL_WEIGHT; k++) {
                    X.push_back(v);
                    Y.push_back(fam);
                    extra.push_back(X.size() - 1);
                }
                realTrain++;
            }
            else {
                RX.push_back(v);
                RY.push_back(fam);
                ROld.push_back(std::stoi(t[2]));
            }
        }
        idx.insert(idx.begin() + nTrain, extra.begin(), extra.end());
        nTrain += extra.size();
        printf("real signals: %d training rows (x%d), %zu test rows\n", realTrain, REAL_WEIGHT, RX.size());
    }

    Net net;
    for (int i = 0; i < Net::IN; i++) {
        double m = 0, m2 = 0;
        for (size_t k = 0; k < nTrain; k++) { m += X[idx[k]][i]; }
        m /= nTrain;
        for (size_t k = 0; k < nTrain; k++) { m2 += (X[idx[k]][i] - m) * (X[idx[k]][i] - m); }
        net.mean[i] = (float)m;
        net.sd[i] = (float)std::max(1e-3, std::sqrt(m2 / nTrain));
    }
    std::vector<std::vector<float>> Z(X.size(), std::vector<float>(Net::IN));
    for (size_t k = 0; k < X.size(); k++) {
        for (int i = 0; i < Net::IN; i++) { Z[k][i] = (X[k][i] - net.mean[i]) / net.sd[i]; }
    }
    std::normal_distribution<float> g(0, 1);
    for (int j = 0; j < Net::HID; j++) {
        for (int i = 0; i < Net::IN; i++) { net.W1[j][i] = g(rng) / std::sqrt((float)Net::IN); }
        net.B1[j] = 0;
    }
    for (int k = 0; k < Net::OUT; k++) {
        for (int j = 0; j < Net::HID; j++) { net.W2[k][j] = g(rng) / std::sqrt((float)Net::HID); }
        net.B2[k] = 0;
    }

    // Adam on minibatches, cross-entropy plus a little L2
    const int P = Net::HID * Net::IN + Net::HID + Net::OUT * Net::HID + Net::OUT;
    std::vector<float> m(P, 0), v(P, 0), grad(P);
    float* params[] = { &net.W1[0][0], net.B1, &net.W2[0][0], net.B2 };
    int sizes[] = { Net::HID * Net::IN, Net::HID, Net::OUT * Net::HID, Net::OUT };
    const float lr = 0.01f, b1 = 0.9f, b2 = 0.999f, l2 = 1e-4f;
    int step = 0;
    for (int epoch = 0; epoch < 600; epoch++) {
        std::shuffle(idx.begin(), idx.begin() + nTrain, rng);
        for (size_t start = 0; start < nTrain; start += 32) {
            std::fill(grad.begin(), grad.end(), 0.0f);
            size_t end = std::min(nTrain, start + 32);
            for (size_t q = start; q < end; q++) {
                const float* x = Z[idx[q]].data();
                float h[Net::HID], p[Net::OUT];
                forward(net, x, h, p);
                float dz[Net::OUT], dh[Net::HID] = {};
                for (int k = 0; k < Net::OUT; k++) { dz[k] = p[k] - (Y[idx[q]] == k ? 1.0f : 0.0f); }
                int o = Net::HID * Net::IN + Net::HID;
                for (int k = 0; k < Net::OUT; k++) {
                    for (int j = 0; j < Net::HID; j++) {
                        grad[o + k * Net::HID + j] += dz[k] * h[j];
                        dh[j] += dz[k] * net.W2[k][j];
                    }
                    grad[o + Net::OUT * Net::HID + k] += dz[k];
                }
                for (int j = 0; j < Net::HID; j++) {
                    float da = dh[j] * (1 - h[j] * h[j]);
                    for (int i = 0; i < Net::IN; i++) { grad[j * Net::IN + i] += da * x[i]; }
                    grad[Net::HID * Net::IN + j] += da;
                }
            }
            step++;
            int o = 0;
            for (int blk = 0; blk < 4; blk++) {
                for (int i = 0; i < sizes[blk]; i++, o++) {
                    float gr = grad[o] / (float)(end - start) + l2 * params[blk][i];
                    m[o] = b1 * m[o] + (1 - b1) * gr;
                    v[o] = b2 * v[o] + (1 - b2) * gr * gr;
                    float mh = m[o] / (1 - std::pow(b1, (float)step)), vh = v[o] / (1 - std::pow(b2, (float)step));
                    params[blk][i] -= lr * mh / (std::sqrt(vh) + 1e-8f);
                }
            }
        }
    }

    // Accuracy and confusion on the held-out 20%
    int conf[FAMILY_COUNT][FAMILY_COUNT] = {};
    int right = 0, trainRight = 0;
    for (size_t q = 0; q < idx.size(); q++) {
        float h[Net::HID], p[Net::OUT];
        forward(net, Z[idx[q]].data(), h, p);
        int best = (int)(std::max_element(p, p + Net::OUT) - p);
        if (q < nTrain) { trainRight += best == Y[idx[q]]; }
        else {
            conf[Y[idx[q]]][best]++;
            right += best == Y[idx[q]];
        }
    }
    size_t nTest = idx.size() - nTrain;
    printf("\ntrain accuracy %.1f%%, held-out accuracy %.1f%% (%zu samples)\n", 100.0 * trainRight / nTrain, 100.0 * right / nTest, nTest);
    printf("confusion (rows: true, columns: predicted)\n%11s", "");
    for (int k = 0; k < FAMILY_COUNT; k++) { printf(" %5.5s", familyName(k)); }
    printf("\n");
    for (int t = 0; t < FAMILY_COUNT; t++) {
        printf("%-11s", familyName(t));
        for (int k = 0; k < FAMILY_COUNT; k++) { printf(" %5d", conf[t][k]); }
        printf("\n");
    }

    // Real signals held out (later parts of each recording): old model against new
    if (!RX.empty()) {
        int oldRight[FAMILY_COUNT] = {}, newRight[FAMILY_COUNT] = {}, count[FAMILY_COUNT] = {};
        for (size_t q = 0; q < RX.size(); q++) {
            float z[Net::IN], h[Net::HID], p[Net::OUT];
            for (int i = 0; i < Net::IN; i++) { z[i] = (RX[q][i] - net.mean[i]) / net.sd[i]; }
            forward(net, z, h, p);
            int best = (int)(std::max_element(p, p + Net::OUT) - p);
            count[RY[q]]++;
            oldRight[RY[q]] += ROld[q] == RY[q];
            newRight[RY[q]] += best == RY[q];
        }
        printf("\nreal signals held out (old model -> new):\n");
        for (int k = 0; k < FAMILY_COUNT; k++) {
            if (count[k]) { printf("  %-11s %3d/%3d -> %3d/%3d\n", familyName(k), oldRight[k], count[k], newRight[k], count[k]); }
        }
    }

    FILE* fo = fopen(outPath.c_str(), "w");
    if (!fo) {
        printf("could not write %s\n", outPath.c_str());
        return 1;
    }
    fprintf(fo, "// Generated by test/sigid_train.cpp (%d samples per family%s, held-out accuracy %.1f%%). Do not edit.\n", perFamily,
            realTrain ? (", plus " + std::to_string(realTrain) + " real-signal measurements").c_str() : "", 100.0 * right / nTest);
    fprintf(fo, "#pragma once\nnamespace sigid { namespace model {\n");
    fprintf(fo, "    const int IN = %d, HID = %d, OUT = %d;\n", Net::IN, Net::HID, Net::OUT);
    auto arr = [&](const char* name, const float* a, int n) {
        fprintf(fo, "    const float %s[%d] = {", name, n);
        for (int i = 0; i < n; i++) { fprintf(fo, "%s%.7gf", i ? ", " : " ", a[i]); }
        fprintf(fo, " };\n");
    };
    arr("MEAN", net.mean, Net::IN);
    arr("STD", net.sd, Net::IN);
    fprintf(fo, "    const float W1[%d][%d] = {\n", Net::HID, Net::IN);
    for (int j = 0; j < Net::HID; j++) {
        fprintf(fo, "        {");
        for (int i = 0; i < Net::IN; i++) { fprintf(fo, "%s%.7gf", i ? ", " : " ", net.W1[j][i]); }
        fprintf(fo, " },\n");
    }
    fprintf(fo, "    };\n");
    arr("B1", net.B1, Net::HID);
    fprintf(fo, "    const float W2[%d][%d] = {\n", Net::OUT, Net::HID);
    for (int k = 0; k < Net::OUT; k++) {
        fprintf(fo, "        {");
        for (int j = 0; j < Net::HID; j++) { fprintf(fo, "%s%.7gf", j ? ", " : " ", net.W2[k][j]); }
        fprintf(fo, " },\n");
    }
    fprintf(fo, "    };\n");
    arr("B2", net.B2, Net::OUT);
    fprintf(fo, "} }\n");
    fclose(fo);
    printf("wrote %s\n", outPath.c_str());
    return 0;
}
