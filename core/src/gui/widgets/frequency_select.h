#pragma once
#include <stdint.h>

class FrequencySelect {
public:
    void init();
    void draw(float width);
    void setFrequency(int64_t freq);

    uint64_t frequency = 0;
    bool frequencyChanged = false;
    bool digitHovered = false;
    bool limitFreq = false;
    uint64_t minFreq = 0;
    uint64_t maxFreq = 999999999999ULL;

private:
    int digits[12] = {};
};
