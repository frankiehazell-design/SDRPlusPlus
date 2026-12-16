// Standalone test, e.g. c++ -std=c++17 tools/test_signal_detection.cpp -o test_signal_detection
#include "../core/src/gui/widgets/signal_detection.h"
#include <cstdlib>
#include <iostream>
#include <limits>
#include <random>

using signal_detection::findPeaks;
using Row = std::vector<float>;

static void check(bool condition, const char* message) {
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
        std::exit(1);
    }
}

static std::vector<signal_detection::Peak> detect(const Row& db) {
    auto peaks = findPeaks(db.data(), (int)db.size());
    int last = -1;
    for (const auto& p : peaks) {
        check(p.left > last && p.right < (int)db.size(), "sorted, disjoint, in-range bounds");
        check(p.center >= p.left && p.center <= p.right, "centre is finite and inside the box");
        check(p.level == *std::max_element(db.begin() + p.left, db.begin() + p.right + 1), "peak dBFS");
        last = p.right;
    }
    check(peaks.size() <= 24, "bounded clutter");
    return peaks;
}

int main() {
    check(findPeaks(nullptr, 100).empty() && detect({}).empty(), "empty input");
    check(detect({ -100, -60, -100 }).empty(), "insufficient reference bins");
    check(detect(Row(512, -1000)).empty(), "uninitialized display");
    check(detect(Row(512, -95)).empty(), "constant level");
    check(detect(Row(512, std::numeric_limits<float>::quiet_NaN())).empty(), "bad samples");

    Row db(256, -102);
    db[0] = -70;
    db[255] = -67;
    db[128] = -94;
    auto p = detect(db);
    check(p.size() == 2 && p[0].center == 0 && p[1].center == 255, "edge carriers and weak noise");

    db.assign(256, -100);
    for (int i = 99; i <= 101; ++i) { db[i] = (float)(-62 - 10 * (i - 100.25) * (i - 100.25)); }
    p = detect(db);
    check(p.size() == 1 && std::abs(p[0].center - 100.25) < 1e-5, "fractional carrier");
    db[104] = -60;
    db[102] = db[103] = -93;
    p = detect(db);
    check(p.size() == 2 && p[0].center < 101 && p[1].center > 103, "close peaks with a raised valley");

    db.assign(256, -100);
    std::fill(db.begin() + 90, db.begin() + 131, -82.0f);
    std::fill(db.begin() + 92, db.begin() + 99, -60.0f);
    std::fill(db.begin() + 122, db.begin() + 129, -61.0f);
    p = detect(db);
    check(p.size() == 1 && p[0].center == 110, "two lobes within one occupied channel");

    db.assign(1024, -105);
    std::fill(db.begin() + 220, db.begin() + 664, -78.0f);
    p = detect(db);
    check(p.size() == 1 && p[0].left == 220 && p[0].right == 663 && p[0].center == 441.5, "wide flat channel");
    for (int i = 220; i < 664; ++i) { db[i] += (float)(4 * std::sin(0.3 * i)); }
    db[383] = -105;
    db[290] = -42;
    p = detect(db);
    check(p.size() == 1 && std::abs(p[0].center - 441.5) < 2, "wide modulation with a notch and loud sideband");
    db[444] = std::numeric_limits<float>::infinity();
    db[188] = -1000;
    db[189] = std::numeric_limits<float>::quiet_NaN();
    p = detect(db);
    check(p.size() == 2 && p[0].right == 443 && p[1].left == 445, "invalid bins end a region");

    db.assign(2048, -110);
    for (int i = 0; i < 80; ++i) { db[12 + i * 25] = -85.0f + 0.5f * i; }
    p = detect(db);
    check(p.size() == 24 && p.front().left == 12 + 56 * 25 && p.back().left == 12 + 79 * 25, "strongest channels retained");

    std::mt19937 engine(731);
    std::normal_distribution<float> noise(0, 2);
    for (int row = 0; row < 80; ++row) {
        for (int i = 0; i < (int)db.size(); ++i) { db[i] = -112 + 24.0f * i / db.size() + noise(engine); }
        check(detect(db).empty(), "sloped noise floor");
        db[340] += 30;
        db[1500] += 30;
        p = detect(db);
        check(p.size() == 2 && std::abs(p[0].center - 340) < 1 && std::abs(p[1].center - 1500) < 1, "carriers over noise");
    }
    for (int i = 0; i < (int)db.size(); ++i) {
        const int distance = std::min(i, (int)db.size() - 1 - i);
        db[i] = -95.0f - std::max(0.0f, 32.0f - 0.4f * distance);
    }
    check(detect(db).empty(), "receiver filter roll-off");

    // Exercise narrow windows, tile boundaries and partially missing frames.
    for (int width : { 5, 17, 47, 48, 49, 95, 96, 97, 255, 1025, 1920, 4096 }) {
        for (int pass = 0; pass < 24; ++pass) {
            db.assign(width, -100);
            for (float& bin : db) {
                const auto draw = engine() % 32;
                if (draw == 0) { bin = std::numeric_limits<float>::quiet_NaN(); }
                else if (draw == 1) { bin = -std::numeric_limits<float>::infinity(); }
                else if (draw == 2) { bin = -1000; }
                else { bin += noise(engine) + (draw < 7 ? 30 : 0); }
            }
            p = detect(db);
            for (const auto& peak : p) {
                for (int i = peak.left; i <= peak.right; ++i) {
                    check(std::isfinite(db[i]) && db[i] > -300, "no gap enclosed by a box");
                }
            }
        }
    }
    std::cout << "Signal detection tests passed\n";
}
