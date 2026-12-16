#pragma once
#include "common.h"
#include <map>

// DAB (Eureka-147, transmission mode I) ensemble information from the Fast Information Channel: the ensemble's
// name and the names of its stations, as a DAB radio lists them. Audio (DAB+ HE-AAC) is not decoded.
// Chain: null-symbol frame timing, fine frequency from the cyclic prefix, whole-carrier offset from where the
// 1536 carriers sit (checked by the FIB CRCs), D-QPSK, frequency de-interleaving, depuncturing (PI_16 x 21,
// PI_15 x 3, PI_X), K=7 rate-1/4 Viterbi, energy dispersal, FIB CRC, FIG 1/0 and 1/1. As in ETSI EN 300 401.
namespace util {
    namespace dab {
        const double RATE = 2.048e6;
        const int NFFT = 2048, GUARD = 504, SYM = 2552, NULLSYM = 2656, CARRIERS = 1536, SYMS = 76;
        const int FRAME = NULLSYM + SYMS * SYM;   // 196608 samples, 96 ms
        // Carrier (-768..768, not 0) that data symbol n goes on
        const std::vector<int>& carrierOf();
        // For the tests: the 2304 bits of one FIC block (3 FIBs of 30 bytes; CRCs added here)
        std::vector<uint8_t> encodeFicBlock(const std::vector<std::vector<uint8_t>>& fibs30);
        bool decodeFicBlock(const float* soft2304, std::vector<std::vector<uint8_t>>& fibsOk);
        std::vector<uint8_t> fig1Label(int ext, uint32_t id, const std::string& label);   // FIG 1/0 or 1/1
        // One transmission frame of samples (null symbol first) carrying these FIC blocks (4 per frame)
        std::vector<cf> frame(const std::vector<std::vector<uint8_t>>& ficBlocks, uint32_t seed);
    }

    class DabMode : public Mode {
    public:
        DabMode();
        double iqRate() const { return dab::RATE; }
        void reset() override;
        void process(const cf* iq, int n) override;
        std::string status() override;
        std::string ensemble;
        std::map<uint32_t, std::string> services;

    private:
        void frameAt(int64_t t0);
        void handleFib(const std::vector<uint8_t>& fib);
        cf at(int64_t i) const { return ring[(size_t)(i & (RING - 1))]; }
        static const int64_t RING = 1 << 19;

        std::vector<cf> ring;
        int64_t total = 0;
        double powLong = 0, powShort = 0;
        int64_t lowSince = -1, nextSearch = 0, pendingFrame = -1;
        int intOffset = 0;
        int frames = 0, fibsOk = 0, fibsBad = 0;
        uint32_t eid = 0;
        std::vector<cf> fftBuf;
    };
}
