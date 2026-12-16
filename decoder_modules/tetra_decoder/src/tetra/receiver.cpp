#include "receiver.h"
#include "coding.h"
#include <algorithm>
#include <cstring>

namespace tetra {
    // ---- Burst layout (EN 300 392-2 clause 9.4.4) ----
    // Both continuous downlink bursts are 510 bits (255 symbols).
    // Synchronisation burst: q11-q22(12) ha(2) freq-corr(80) SB1(120) y(38) BBK(30) block2(216) hb(2) q1-q10(10)
    // Normal burst:          q11-q22(12) ha(2) block1(216) BBK-a(14) n|p(22) BBK-b(16) block2(216) hb(2) q1-q10(10)
    static const int BURST_BITS = 510;
    static const int SB_SB1 = 94, SB_Y = 214, SB_BBK = 252, SB_BLK2 = 282;
    static const int NB_BLK1 = 14, NB_BBK1 = 230, NB_TRAIN = 244, NB_BBK2 = 266, NB_BLK2 = 282;

    // Training sequences (clause 9.4.4.3)
    static const uint8_t TRAIN_Y[38] = { 1,1, 0,0, 0,0, 0,1, 1,0, 0,1, 1,1, 0,0, 1,1, 1,0, 1,0, 0,1, 1,1, 0,0, 0,0, 0,1, 1,0, 0,1, 1,1 };
    static const uint8_t TRAIN_N[22] = { 1,1, 0,1, 0,0, 0,0, 1,1, 1,0, 1,0, 0,1, 1,1, 0,1, 0,0 };
    static const uint8_t TRAIN_P[22] = { 0,1, 1,1, 1,0, 1,0, 0,1, 0,0, 0,0, 1,1, 0,1, 1,1, 1,0 };

    static int hamming(const uint8_t* a, const uint8_t* b, int n) {
        int d = 0;
        for (int i = 0; i < n; i++) { d += (a[i] != b[i]); }
        return d;
    }

    const char* slotUsageName(SlotUsage u) {
        switch (u) {
        case SlotUsage::Unallocated: return "Idle";
        case SlotUsage::CommonControl: return "Control";
        case SlotUsage::AssignedControl: return "Assigned control";
        case SlotUsage::Reserved: return "Reserved";
        case SlotUsage::Traffic: return "Traffic";
        default: return "-";
        }
    }

    std::string countryForMcc(int mcc) {
        struct E { int mcc; const char* name; };
        static const E table[] = {
            { 202, "Greece" }, { 204, "Netherlands" }, { 206, "Belgium" }, { 208, "France" }, { 212, "Monaco" },
            { 214, "Spain" }, { 216, "Hungary" }, { 218, "Bosnia and Herzegovina" }, { 219, "Croatia" }, { 220, "Serbia" },
            { 222, "Italy" }, { 226, "Romania" }, { 228, "Switzerland" }, { 230, "Czechia" }, { 231, "Slovakia" },
            { 232, "Austria" }, { 234, "United Kingdom" }, { 235, "United Kingdom" }, { 238, "Denmark" }, { 240, "Sweden" },
            { 242, "Norway" }, { 244, "Finland" }, { 246, "Lithuania" }, { 247, "Latvia" }, { 248, "Estonia" },
            { 250, "Russia" }, { 255, "Ukraine" }, { 260, "Poland" }, { 262, "Germany" }, { 268, "Portugal" },
            { 270, "Luxembourg" }, { 272, "Ireland" }, { 274, "Iceland" }, { 278, "Malta" }, { 280, "Cyprus" },
            { 284, "Bulgaria" }, { 286, "Turkey" }, { 293, "Slovenia" }, { 302, "Canada" }, { 310, "United States" },
            { 334, "Mexico" }, { 404, "India" }, { 425, "Israel" }, { 440, "Japan" }, { 450, "South Korea" },
            { 460, "China" }, { 502, "Malaysia" }, { 505, "Australia" }, { 525, "Singapore" }, { 530, "New Zealand" },
            { 655, "South Africa" }, { 724, "Brazil" }, { 901, "International" },
        };
        for (const auto& e : table) {
            if (e.mcc == mcc) { return e.name; }
        }
        return "";
    }

    std::string serviceDetailsText(int d) {
        struct F { int bit; const char* name; };
        static const F flags[] = {
            { 11, "Registration required" }, { 10, "De-registration required" }, { 9, "Priority cell" },
            { 8, "No minimum mode" }, { 7, "Migration" }, { 6, "System-wide services" }, { 5, "Voice" },
            { 4, "Circuit-mode data" }, { 2, "Packet data (SNDCP)" }, { 1, "Air-interface encryption available" },
            { 0, "Advanced link" },
        };
        std::string s;
        for (const auto& f : flags) {
            if (d & (1 << f.bit)) {
                if (!s.empty()) { s += ", "; }
                s += f.name;
            }
        }
        return s.empty() ? "none" : s;
    }

    Receiver::Receiver() { reset(); }

    void Receiver::reset() {
        std::lock_guard<std::mutex> lck(mtx);
        sbuf.clear();
        hard.clear();
        searchPos = 0;
        nextSlot = 0;
        misses = 0;
        locked = false;
        haveScramb = false;
        scramb = 0;
        tn = fn = mn = 1;
        cell = CellInfo();
    }

    CellInfo Receiver::snapshot() {
        std::lock_guard<std::mutex> lck(mtx);
        return cell;
    }

    void Receiver::advanceTime() {
        if (++tn > 4) {
            tn = 1;
            if (++fn > 18) {
                fn = 1;
                if (++mn > 60) { mn = 1; }
            }
        }
    }

    void Receiver::push(const float* soft, int count) {
        std::lock_guard<std::mutex> lck(mtx);
        for (int i = 0; i < count; i++) {
            sbuf.push_back(soft[i]);
            hard.push_back(soft[i] < 0.0f ? 1 : 0);
        }

        while (true) {
            if (!locked) {
                // Look for the synchronisation training sequence, then check the SYNC block's CRC
                bool found = false;
                while (searchPos + BURST_BITS <= hard.size()) {
                    if (hamming(&hard[searchPos + SB_Y], TRAIN_Y, 38) <= 4 && trySync(searchPos)) {
                        found = true;
                        break;
                    }
                    searchPos++;
                }
                if (!found) { break; }
                handleSyncBurst(searchPos);
                locked = true;
                misses = 0;
                nextSlot = searchPos + BURST_BITS;
                continue;
            }

            // Locked: one burst every 510 bits; allow the burst to slip by up to 2 symbols
            if (nextSlot + BURST_BITS + 4 > hard.size()) { break; }
            advanceTime();
            static const int offsets[] = { 0, -2, 2, -4, 4 };
            int type = 0;   // 1 = sync, 2 = normal (n), 3 = normal (p)
            size_t start = nextSlot;
            for (int off : offsets) {
                if ((int64_t)nextSlot + off < 0) { continue; }
                size_t s = nextSlot + off;
                if (hamming(&hard[s + SB_Y], TRAIN_Y, 38) <= 6) { type = 1; }
                else if (hamming(&hard[s + NB_TRAIN], TRAIN_N, 22) <= 3) { type = 2; }
                else if (hamming(&hard[s + NB_TRAIN], TRAIN_P, 22) <= 3) { type = 3; }
                if (type) {
                    start = s;
                    break;
                }
            }

            cell.bursts++;
            if (type == 1) { handleSyncBurst(start); }
            else if (type == 2) { handleNormalBurst(start, false); }
            else if (type == 3) { handleNormalBurst(start, true); }

            if (type) {
                misses = 0;
                nextSlot = start + BURST_BITS;
            }
            else {
                nextSlot += BURST_BITS;
                if (++misses >= 20) {
                    locked = false;
                    searchPos = nextSlot - BURST_BITS;
                }
            }
        }

        // Drop old bits
        size_t base = locked ? nextSlot : searchPos;
        if (base > 16384) {
            size_t drop = base - 1024;
            sbuf.erase(sbuf.begin(), sbuf.begin() + drop);
            hard.erase(hard.begin(), hard.begin() + drop);
            searchPos -= std::min(searchPos, drop);
            nextSlot -= std::min(nextSlot, drop);
        }
    }

    bool Receiver::trySync(size_t start) {
        std::vector<uint8_t> b;
        if (!decodeBlock(&sbuf[start + SB_SB1], BLK_SB1, SCRAMB_BSCH, b)) { return false; }

        // SYNC PDU (clause 21.4.4.2) followed by D-MLE-SYNC (clause 18.4.2.2)
        int systemCode = (int)bitsToUint(&b[0], 4);
        int cc = (int)bitsToUint(&b[4], 6);
        int stn = (int)bitsToUint(&b[10], 2) + 1;
        int sfn = (int)bitsToUint(&b[12], 5);
        int smn = (int)bitsToUint(&b[17], 6);
        int mcc = (int)bitsToUint(&b[31], 10);
        int mnc = (int)bitsToUint(&b[41], 14);
        if (sfn < 1 || sfn > 18 || smn < 1 || smn > 60) { return false; }

        tn = stn;
        fn = sfn;
        mn = smn;
        scramb = scramblingCode((uint16_t)mcc, (uint16_t)mnc, (uint8_t)cc);
        haveScramb = true;

        bool changed = cell.haveSync && (cell.mcc != mcc || cell.mnc != mnc || cell.colourCode != cc);
        if (changed) {
            // A different cell: forget what we knew about the old one
            CellInfo fresh;
            fresh.bursts = cell.bursts;
            cell = fresh;
        }
        cell.haveSync = true;
        cell.systemCode = systemCode;
        cell.colourCode = cc;
        cell.mcc = mcc;
        cell.mnc = mnc;
        cell.sharingMode = (int)bitsToUint(&b[23], 2);
        cell.neighbourBroadcast = (int)bitsToUint(&b[55], 2);
        cell.cellServiceLevel = (int)bitsToUint(&b[57], 2);
        cell.lateEntry = b[59] != 0;
        cell.syncBlocks++;
        cell.lastSync = std::chrono::system_clock::now();
        return true;
    }

    void Receiver::handleSyncBurst(size_t start) {
        // When called right after a successful search, trySync has already run on this burst
        if (locked) { trySync(start); }
        cell.tn = tn;
        cell.fn = fn;
        cell.mn = mn;
        if (!haveScramb) { return; }

        handleAach(&sbuf[start + SB_BBK]);

        std::vector<uint8_t> b;
        if (decodeBlock(&sbuf[start + SB_BLK2], BLK_HALF, scramb, b)) {
            cell.blocksOk++;
            handleBlock(b);
        }
        else {
            cell.blocksFailed++;
        }
    }

    void Receiver::handleNormalBurst(size_t start, bool twoBlocks) {
        cell.tn = tn;
        cell.fn = fn;
        cell.mn = mn;
        if (!haveScramb) { return; }

        // The broadcast block is split around the training sequence
        float bbk[30];
        memcpy(bbk, &sbuf[start + NB_BBK1], 14 * sizeof(float));
        memcpy(bbk + 14, &sbuf[start + NB_BBK2], 16 * sizeof(float));
        handleAach(bbk);

        std::vector<uint8_t> b;
        if (twoBlocks) {
            // Two half-slot blocks (signalling, or signalling stolen from a traffic slot)
            for (int blk : { NB_BLK1, NB_BLK2 }) {
                if (decodeBlock(&sbuf[start + blk], BLK_HALF, scramb, b)) {
                    cell.blocksOk++;
                    handleBlock(b);
                }
                else {
                    cell.blocksFailed++;
                }
            }
            return;
        }

        // One full-slot block. Traffic slots carry voice/data, which this decoder does not handle.
        if (fn != 18 && cell.slotUsage[tn - 1] == SlotUsage::Traffic) { return; }
        std::vector<float> full(432);
        memcpy(full.data(), &sbuf[start + NB_BLK1], 216 * sizeof(float));
        memcpy(full.data() + 216, &sbuf[start + NB_BLK2], 216 * sizeof(float));
        if (decodeBlock(full.data(), BLK_FULL, scramb, b)) {
            cell.blocksOk++;
            handleBlock(b);
        }
        else {
            cell.blocksFailed++;
        }
    }

    void Receiver::handleAach(const float* soft30) {
        uint16_t info;
        // Frame 18 uses a different header meaning and carries no downlink usage marker
        if (fn == 18) { return; }
        if (!decodeAach(soft30, scramb, info)) {
            cell.missedUsage[tn - 1]++;
            cell.slotUsage[tn - 1] = SlotUsage::Unknown;
            return;
        }
        int hdr = (info >> 12) & 3;
        int f1 = (info >> 6) & 0x3f;
        SlotUsage u;
        if (hdr == 0) { u = SlotUsage::CommonControl; }
        else if (f1 == 0) { u = SlotUsage::Unallocated; }
        else if (f1 == 1) { u = SlotUsage::AssignedControl; }
        else if (f1 == 2) { u = SlotUsage::CommonControl; }
        else if (f1 == 3) { u = SlotUsage::Reserved; }
        else { u = SlotUsage::Traffic; }
        cell.slotUsage[tn - 1] = u;
        cell.usageSamples[tn - 1]++;
        if (u == SlotUsage::Traffic) { cell.trafficSamples[tn - 1]++; }
    }

    void Receiver::handleBlock(const std::vector<uint8_t>& b) {
        int pduType = (int)bitsToUint(&b[0], 2);
        if (pduType == 0) {
            // MAC-RESOURCE (clause 21.4.3.1). Only the encryption-mode field is read;
            // a zero address type marks a null PDU (padding), which is not counted.
            int addrType = (int)bitsToUint(&b[13], 3);
            if (addrType == 0) { return; }
            cell.resourcePdus++;
            if (bitsToUint(&b[4], 2) != 0) { cell.encryptedPdus++; }
        }
        else if (pduType == 2) {
            // Broadcast PDU: type 0 is SYSINFO
            if (bitsToUint(&b[2], 2) == 0 && b.size() >= 124) { parseSysinfo(b); }
        }
    }

    void Receiver::parseSysinfo(const std::vector<uint8_t>& b) {
        // SYSINFO (clause 21.4.4.1) with D-MLE-SYSINFO (clause 18.4.2.1) in its last 42 bits
        const uint8_t* p = &b[4];
        auto take = [&](int n) {
            uint32_t v = bitsToUint(p, n);
            p += n;
            return (int)v;
        };
        cell.mainCarrier = take(12);
        cell.freqBand = take(4);
        cell.freqOffset = take(2);
        cell.duplexSpacing = take(3);
        cell.reverseOperation = take(1) != 0;
        cell.secondaryChannels = take(2);
        int txp = take(3);
        int rxl = take(4);
        cell.accessParameter = take(4);
        cell.downlinkTimeout = take(4);
        cell.cckValid = take(1) != 0;
        cell.cckOrHyperframe = take(16);

        const uint8_t* m = &b[82];
        cell.locationArea = (int)bitsToUint(m, 14);
        cell.subscriberClass = (int)bitsToUint(m + 14, 16);
        cell.serviceDetails = (int)bitsToUint(m + 30, 12);

        cell.msTxPowerMaxDbm = txp ? 10 + 5 * txp : 0;
        cell.rxLevAccessMinDbm = -125 + 5 * rxl;

        static const int OFFSET_HZ[4] = { 0, 6250, -6250, 12500 };
        cell.downlinkHz = cell.freqBand * 100e6 + cell.mainCarrier * 25000.0 + OFFSET_HZ[cell.freqOffset & 3];

        // Duplex spacing in kHz by [duplex spacing field][frequency band] (TS 100 392-15); -1 = not defined
        static const int DUPLEX_KHZ[8][16] = {
            { -1, 1600, 10000, 10000, 10000, 10000, 10000, -1, -1, -1, -1, -1, -1, -1, -1, -1 },
            { -1, 4500, -1, 36000, 7000, -1, -1, -1, 45000, 45000, -1, -1, -1, -1, -1, -1 },
            { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
            { -1, -1, -1, 8000, 8000, -1, -1, -1, 18000, 18000, -1, -1, -1, -1, -1, -1 },
            { -1, -1, -1, 18000, 5000, -1, 30000, 30000, -1, 39000, -1, -1, -1, -1, -1, -1 },
            { -1, -1, -1, -1, 9500, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1 },
            { -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1 },
            { -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1 },
        };
        int dk = DUPLEX_KHZ[cell.duplexSpacing & 7][cell.freqBand & 15];
        if (dk < 0) { cell.uplinkHz = 0.0; }
        else { cell.uplinkHz = cell.downlinkHz + (cell.reverseOperation ? 1.0 : -1.0) * dk * 1000.0; }

        cell.haveSysinfo = true;
        cell.sysinfoBlocks++;
    }
}
