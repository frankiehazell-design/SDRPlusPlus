#pragma once
#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

// TETRA downlink burst synchronisation and broadcast decoding.
//
// Scope: this decodes only what a base station broadcasts to every radio in range so they
// can find and join the network (BSCH "SYNC" and BNCH "SYSINFO"), the AACH channel-usage
// flags, and the encryption-mode flag in MAC headers. It does not decode addresses,
// messages, call set-up or voice, and it has no decryption.

namespace tetra {
    enum class SlotUsage { Unknown, Unallocated, CommonControl, AssignedControl, Reserved, Traffic };
    const char* slotUsageName(SlotUsage u);

    struct CellInfo {
        // From SYNC (BSCH)
        bool haveSync = false;
        int systemCode = 0;
        int colourCode = 0;
        int mcc = 0;
        int mnc = 0;
        int sharingMode = 0;
        int neighbourBroadcast = 0;
        int cellServiceLevel = 0;
        bool lateEntry = false;

        // From SYSINFO (BNCH)
        bool haveSysinfo = false;
        int mainCarrier = 0;
        int freqBand = 0;
        int freqOffset = 0;
        int duplexSpacing = 0;
        bool reverseOperation = false;
        int secondaryChannels = 0, accessParameter = 0, downlinkTimeout = 0;
        double downlinkHz = 0.0;
        double uplinkHz = 0.0;           // 0 if not defined
        int msTxPowerMaxDbm = 0;         // 0 if reserved
        int rxLevAccessMinDbm = 0;
        bool cckValid = false;
        int cckOrHyperframe = 0;
        int locationArea = 0;
        int subscriberClass = 0;
        int serviceDetails = 0;          // 12-bit BS service details

        // Time of the last burst
        int tn = 0, fn = 0, mn = 0;

        // Activity
        SlotUsage slotUsage[4] = { SlotUsage::Unknown, SlotUsage::Unknown, SlotUsage::Unknown, SlotUsage::Unknown };
        uint64_t bursts = 0;
        uint64_t usageSamples[4] = {}, trafficSamples[4] = {}, missedUsage[4] = {};
        uint64_t syncBlocks = 0;
        uint64_t sysinfoBlocks = 0;
        uint64_t blocksOk = 0;
        uint64_t blocksFailed = 0;
        uint64_t resourcePdus = 0;       // non-null MAC-RESOURCE headers
        uint64_t encryptedPdus = 0;      // of which marked encrypted
        std::chrono::system_clock::time_point lastSync;
    };

    std::string countryForMcc(int mcc);
    std::string serviceDetailsText(int details);

    class Receiver {
    public:
        Receiver();
        void reset();

        // Feed soft bits (2 per symbol) from the demodulator
        void push(const float* soft, int count);

        CellInfo snapshot();
        bool isLocked() const { return locked; }

        std::atomic<bool> locked { false };

    private:
        void advanceTime();
        bool trySync(size_t start);
        void handleSyncBurst(size_t start);
        void handleNormalBurst(size_t start, bool twoBlocks);
        void handleAach(const float* soft30);
        void handleBlock(const std::vector<uint8_t>& bits);
        void parseSysinfo(const std::vector<uint8_t>& bits);

        std::vector<float> sbuf;
        std::vector<uint8_t> hard;
        size_t searchPos = 0;
        size_t nextSlot = 0;
        int misses = 0;

        uint32_t scramb = 0;
        bool haveScramb = false;
        int tn = 1, fn = 1, mn = 1;

        std::mutex mtx;
        CellInfo cell;
    };
}
