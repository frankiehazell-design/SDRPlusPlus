#pragma once
#include <string>

// For other modules (the signal identifier): pick the Utility Decoder's mode.
// in: const std::string* holding a mode id ("mdc1200", "ft8"...), out: unused. Call from the GUI thread.
enum {
    UTILITY_DECODER_IFACE_CMD_SET_MODE = 0
};
