#pragma once
#include <cstdint>
#include <string>
#include <vector>

// Yaesu System Fusion (C4FM, 4800 symbols/s, 100 ms frames). After the 20-symbol frame sync D471C9634D comes the
// FICH: 32 bits plus a CRC-16, Golay(24,12) coded, a 4-bit tail, rate-1/2 K=5 convolutional code, interleaved
// over 100 dibits. Layout as in MMDVMHost. The FICH says what the frame is (header, voice, terminator), the call
// mode and the data type. Callsigns (in the header's data channel) are not decoded.
namespace ysf {
    struct Fich {
        int fi = 0;    // 0 header, 1 communication, 2 terminator, 3 test
        int cs = 0;    // callsign blocks
        int cm = 0;    // 0 group (CQ), 1 radio ID, 3 individual
        int bn = 0, bt = 0, fn = 0, ft = 0;
        int dev = 0, mr = 0, voip = 0;
        int dt = 0;    // 0 V/D mode 1, 1 data full rate, 2 V/D mode 2, 3 voice full rate
        int sql = 0, sq = 0;
    };

    uint32_t golay24Encode(uint32_t data12);
    int golay24Decode(uint32_t cw24);   // data or -1 when uncorrectable

    // 4 FICH bytes (CRC added here) -> 100 dibits (0..3) in the order sent
    std::vector<int> fichEncode(const uint8_t fich4[4]);
    bool fichDecode(const int* dibits100, Fich& out);
    void fichPack(const Fich& f, uint8_t out[4]);

    const char* frameName(int fi);
    const char* dataTypeName(int dt);
    const char* callModeName(int cm);
}
