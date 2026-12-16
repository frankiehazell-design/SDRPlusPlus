#pragma once
// Meteor-M LRPT decoder: from QPSK soft symbols (as the Meteor demodulator outputs them) to MSU-MR images.
//
//   soft symbols -> QPSK phase/mirror ambiguity found from the coded sync word -> Viterbi (k=7, r=1/2)
//   -> 1024-byte frames (0x1ACFFC1D sync) -> derandomise -> Reed-Solomon (255,223), 4 deep, dual basis
//   -> VCDUs -> CCSDS packets (APID 64-69, one per MSU-MR channel) -> JPEG-style 8x8 blocks -> image strips
//
// No SDR++ code here, so it can be tested on its own.
#include <array>
#include <cstdint>
#include <map>
#include <mutex>
#include <string>
#include <vector>

namespace lrpt {

    const uint32_t ASM = 0x1ACFFC1Du;
    const int FRAME_BYTES = 1024;               // ASM + 1020 (4 interleaved RS codewords)
    const int FRAME_BITS = FRAME_BYTES * 8;      // one QPSK symbol per decoded bit
    const int IMAGE_WIDTH = 1568;                // 196 blocks of 8 pixels
    const int MCUS_PER_PACKET = 14;
    const int FIRST_APID = 64, LAST_APID = 69;

    // ---- Convolutional code (CCSDS k=7, r=1/2: G1 = 171, G2 = 133 octal) ----
    // Each input bit gives two output bits (G1, G2); the newest bit is the register's least significant bit.
    void convEncode(const uint8_t* bits, size_t n, std::vector<uint8_t>& out, uint8_t& state);

    // Soft-decision Viterbi over a block. soft: two values per bit (G1, G2), > 0 means 1. The start state is
    // unknown; the traceback starts from the best end state. Writes n bits (0/1) to out.
    void viterbiDecode(const int8_t* soft, size_t n, uint8_t* out);

    // ---- Randomiser (CCSDS, x^8+x^7+x^5+x^3+1, all ones at the start of each frame) ----
    const uint8_t* pnSequence();   // 1020 bytes, XORed over each frame after its sync word

    // ---- Reed-Solomon (255,223), CCSDS: GF(256) with x^8+x^7+x^2+x+1, roots alpha^(11j) for j=112..143,
    // symbols in the dual basis ----
    void rsEncode(const uint8_t* data223, uint8_t* parity32);
    // Corrects in place; returns the number of symbols corrected, or -1 when it cannot
    int rsDecode(uint8_t* cw255);

    // ---- MSU-MR image blocks ----
    // Standard JPEG luminance quantisation, scaled by the packet's quality factor as Meteor does
    void quantTable(int q, int table[64]);
    // Decodes MCUS_PER_PACKET 8x8 blocks (DC predicted within the packet). Returns how many decoded.
    int decodeMcus(const uint8_t* data, size_t len, int q, uint8_t pixels[MCUS_PER_PACKET][64]);
    // For tests: the matching encoder
    std::vector<uint8_t> encodeMcus(const uint8_t pixels[][64], int count, int q);

    bool writePng(const std::string& path, const std::vector<uint8_t>& px, int w, int h, int channels);

    struct Stats {
        uint64_t symbols = 0;
        bool locked = false;
        uint64_t locks = 0;           // times sync was found
        int transform = -1;           // which of the 8 QPSK rotations/mirrors the signal arrived in
        bool differential = false;    // sync word found differentially coded (Meteor-M2-3, M2-4): NRZ-M undone
        uint64_t frames = 0, framesBadSync = 0;
        uint64_t rsOk = 0, rsFailed = 0, rsCorrected = 0;   // codewords (4 per frame)
        uint64_t vcdus = 0, packets = 0, packetsBad = 0;
        uint32_t spacecraft = 0;
    };

    class Decoder {
    public:
        Decoder() { reset(); }
        void reset();

        // Soft QPSK symbols as interleaved (I, Q) int8 pairs: the Meteor demodulator's .s file format
        void push(const int8_t* iq, size_t symbols);

        Stats stats();
        // Lines with data so far per channel (APID 64..69)
        std::map<int, int> channelLines();
        // One channel's picture (grey, IMAGE_WIDTH wide). Every channel is laid out on the same rows (see place()),
        // so lines is the same for all of them; rows nothing was received for are black.
        std::vector<uint8_t> channel(int apid, int& lines);
        // Colour picture from three channels (R, G, B APIDs); empty if one of them has no data
        std::vector<uint8_t> composite(int r, int g, int b, int& lines);
        // Saves every channel with data and the usual composite; returns the files written
        std::vector<std::string> saveAll(const std::string& folderAndPrefix);

    private:
        // Frame layer
        bool search();
        bool searchOnce();
        void decodeFrame(size_t start, bool syncSeen);
        void handleFrame(uint8_t* frame);
        void handleVcdu(const uint8_t* v);
        void handlePacket(const std::vector<uint8_t>& p);

        std::mutex mtx_;
        Stats st_;
        std::vector<int8_t> buf_;      // soft symbols as received (2 per symbol), from the next frame's run-in on
        size_t frameStart_ = 0;        // symbol index in buf_ of the next frame's first sync word bit
        int badRun_ = 0;               // frames in a row without their sync word

        // Packet layer, per virtual channel
        struct VcState {
            bool valid = false;        // buf holds the start of a packet
            std::vector<uint8_t> buf;
            int64_t lastCount = -1;
        };
        std::map<int, VcState> vc_;

        // Images: every decoded packet is kept, and pictures are laid out from them on demand
        struct Packet {
            int apid, mcu, got;
            int seq;                   // CCSDS packet sequence count (14 bits)
            double t;                  // scan time from the packet's secondary header, seconds of the day (-1: none)
            uint8_t px[MCUS_PER_PACKET][64];
        };
        std::vector<Packet> pk_;
        // Strip (row of 8 lines) for each packet, the same for all channels: from the scan times when they step
        // regularly, else from each channel's packet sequence count (14 packets a strip), else by counting each
        // channel's block numbers wrapping round
        std::vector<int> place(int& strips);   // cached
        std::vector<int> placeAll(int& strips);
        std::vector<int> layout_;
        size_t layoutN_ = 0;
        int layoutStrips_ = 0;
        std::map<int, int> lines_;     // channelLines() for linesN_ packets
        size_t linesN_ = 0;
        std::vector<uint8_t> render(int apid, const std::vector<int>& strip, int strips);
    };

}
