#pragma once

namespace displaymenu {
    extern bool showWaterfall;
    void setWaterfallShown(bool shown);
    void init();
    void checkKeybinds();
    void draw(void* ctx);
}
