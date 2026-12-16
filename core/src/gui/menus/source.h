#pragma once

#include <string>

namespace sourcemenu {
    extern std::string selectedSource;
    void init();
    void draw(void* ctx);
}
