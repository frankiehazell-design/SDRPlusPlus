#pragma once
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace aprs {
    // CRC-16/X.25 run over data + FCS: a good frame leaves 0xF0B8
    uint16_t crc16(const uint8_t* data, int len);
    const uint16_t CRC_RESIDUE = 0xF0B8;

    // HDLC deframer: one NRZI level per bit in, whole frames (FCS included) with a good CRC out
    class Hdlc {
    public:
        void push(int level);
        void reset();
        std::function<void(const std::vector<uint8_t>&)> onFrame;

    private:
        int prev = 0;
        uint32_t shreg = 0;
        int ones = 0;
        bool inFrame = false;
        std::vector<uint8_t> bits;
    };

    struct Address {
        std::string call;
        int ssid = 0;
        bool repeated = false;   // H bit, for digipeaters
        std::string str() const;
    };

    struct Frame {
        Address dest, source;
        std::vector<Address> path;
        uint8_t control = 0, pid = 0;
        std::string info;
        bool valid = false;
        bool isUI() const { return (control & 0xEF) == 0x03; }
        // TNC2 monitor format: SRC>DEST,PATH*,...:info
        std::string tnc2() const;
    };

    // bytes without the FCS
    Frame parseFrame(const std::vector<uint8_t>& bytes);
    // Build a UI frame (used by tests): returns the bytes without FCS
    std::vector<uint8_t> buildFrame(const std::string& src, const std::string& dest, const std::vector<std::string>& path, const std::string& info);
}
