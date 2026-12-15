#pragma once
// What the TETRA decoder shares with other modules (the signal identifier): the cells it has decoded this session.
// Only what base stations broadcast to every radio (network and cell identity, frequencies); no addresses or traffic.
#include <cstdint>
#include <string>
#include <vector>

enum {
    // out: std::vector<TetraCellSummary>* (filled with every cell decoded so far)
    TETRA_DECODER_IFACE_CMD_GET_CELLS = 1
};

struct TetraCellSummary {
    double downlinkHz = 0.0;     // the frequency it was decoded on (SYSINFO's main carrier if known)
    double uplinkHz = 0.0;       // from SYSINFO; 0 if the cell did not say
    int mcc = 0, mnc = 0;
    int colourCode = 0;
    int locationArea = -1;       // -1: no SYSINFO decoded
    std::string country;
    double encryptedShare = -1.0;   // share of MAC headers marked encrypted; -1 if none seen
    int64_t lastSeenUnix = 0;
};
