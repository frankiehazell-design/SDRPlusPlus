#include "receiver.h"
#include "nxdn.h"
#include "ysf.h"
#include "coding.h"
#include <cmath>
#include <cstdio>
#include <cstring>

namespace dmr {
    // Sync pattern ids
    enum {
        BS_VOICE, BS_DATA, MS_VOICE, MS_DATA, DMO1_VOICE, DMO1_DATA, DMO2_VOICE, DMO2_DATA,
        NXDN_FSW = 10, DPMR_FS1, DPMR_FS2, YSF_FS,
    };
    static const int VOICE_SPS = 10, NARROW_SPS = 20;
    static const int64_t BURST_GAP = 2880;   // 60 ms between bursts of one slot

    const char* protoName(Proto p) {
        switch (p) {
        case Proto::DMR: return "DMR";
        case Proto::DPMR: return "dPMR";
        case Proto::NXDN48: return "NXDN48";
        case Proto::NXDN96: return "NXDN96";
        case Proto::YSF: return "YSF";
        }
        return "";
    }

    LinkControl parseLc(const uint8_t* b) {
        LinkControl lc;
        lc.flco = b[0] & 0x3F;
        lc.fid = b[1];
        lc.serviceOptions = b[2];
        lc.emergency = (b[2] & 0x80) != 0;
        lc.privacy = (b[2] & 0x40) != 0;
        lc.dst = ((uint32_t)b[3] << 16) | ((uint32_t)b[4] << 8) | b[5];
        lc.src = ((uint32_t)b[6] << 16) | ((uint32_t)b[7] << 8) | b[8];
        lc.group = lc.flco != 3;   // 0: group voice, 3: unit to unit
        return lc;
    }

    const char* csbkName(int op, int fid) {
        if (fid == 0) {
            switch (op) {
            case 0x04: return "Unit-to-unit voice request";
            case 0x05: return "Unit-to-unit answer";
            case 0x07: return "Channel timing";
            case 0x19: return "Aloha";
            case 0x1C: return "Ahoy";
            case 0x1F: return "Ackvitation / call alert";
            case 0x20: return "Acknowledge";
            case 0x28: return "Announcement";
            case 0x2E: return "Clear";
            case 0x30: return "Protect";
            case 0x38: return "BS downlink activate";
            case 0x3D: return "Preamble";
            default: return "CSBK";
            }
        }
        return "CSBK (manufacturer)";
    }

    std::string dpmrIdString(uint32_t id) {
        static const uint32_t W[7] = { 1464100, 146410, 14641, 1331, 121, 11, 1 };
        std::string s;
        for (uint32_t w : W) {
            uint32_t d = id / w;
            id %= w;
            s += (d >= 10) ? '*' : (char)('0' + d);
        }
        return s;
    }

    Receiver::Receiver()
        : wide(6500.0, VOICE_SPS), narrow(3500.0, NARROW_SPS), dmrSync(VOICE_SPS, 66, 80), narrowSync(NARROW_SPS, 0, 240), nxdn96Sync(VOICE_SPS, 0, 200), ysfSync(VOICE_SPS, 0, 130) {
        const char* syncs[8] = { "755FD7DF75F7", "DFF57D75DF5D", "7F7D5DD57DFD", "D5D7F77FD757",
                                 "5D577F7757FF", "F7FDD5DDFD55", "7DFFD5F55D5F", "D7557F5FF7F5" };
        for (int i = 0; i < 8; i++) { dmrSync.addPattern(i, hexToSymbols(syncs[i]), 0.82f); }
        narrowSync.addPattern(NXDN_FSW, hexToSymbols("CDF59"), 0.92f);
        narrowSync.addPattern(DPMR_FS1, hexToSymbols("57FF5F75D577"), 0.82f);
        narrowSync.addPattern(DPMR_FS2, hexToSymbols("5FF77D"), 0.88f);
        nxdn96Sync.addPattern(NXDN_FSW, hexToSymbols("CDF59"), 0.92f);
        dmrSync.onHit = [this](const SyncHit& h) { onDmr(h); };
        narrowSync.onHit = [this](const SyncHit& h) { onNarrow(h); };
        nxdn96Sync.onHit = [this](const SyncHit& h) { onNxdn96(h); };
        ysfSync.addPattern(YSF_FS, hexToSymbols("D471C9634D"), 0.9f);
        ysfSync.onHit = [this](const SyncHit& h) { onYsf(h); };
    }

    void Receiver::reset() {
        for (auto& s : slots) { s = SlotState(); }
        follows.clear();
        dpmrHave = 0;
        dpmrActive = false;
        nxdnRun = 0;
    }

    void Receiver::emit(Event e) {
        if (onEvent) { onEvent(e); }
    }

    void Receiver::process(const std::complex<float>* in, int count) {
        for (int i = 0; i < count; i++) {
            float w = wide.push(in[i]);
            dmrSync.push(w);
            nxdn96Sync.push(w);
            ysfSync.push(w);
            narrowSync.push(narrow.push(in[i]));

            // Voice bursts B..F of a superframe have no sync: read them at their expected times
            for (size_t k = 0; k < follows.size();) {
                if (dmrSync.now() - 1 >= follows[k].hit.t0 + 80 * VOICE_SPS) {
                    Follow f = follows[k];
                    follows.erase(follows.begin() + k);
                    onDmrVoiceFollow(f.hit, f.slot, f.n);
                }
                else { k++; }
            }
        }
        // Calls that went quiet
        double t = timeOf(dmrSync.now());
        for (int s = 0; s < 3; s++) {
            if (slots[s].active && t - slots[s].lastVoice > 1.0) { endCall(s, t, "timeout"); }
        }
        if (dpmrActive && dmrSync.now() - dpmrLast > 48000) {
            dpmrActive = false;
            Event e;
            e.proto = Proto::DPMR;
            e.time = t;
            e.kind = "Call end";
            emit(e);
        }
    }

    void Receiver::endCall(int slot, double t, const char* why) {
        SlotState& s = slots[slot];
        if (!s.active) { return; }
        Event e;
        e.proto = Proto::DMR;
        e.time = t;
        e.slot = slot;
        e.kind = "Call end";
        e.hasIds = s.idsKnown;
        e.src = s.src;
        e.dst = s.dst;
        e.group = s.group;
        e.encrypted = s.encrypted;
        e.emergency = s.emergency;
        char b[64];
        snprintf(b, sizeof(b), "%.1f s (%s)", t - s.start, why);
        e.detail = b;
        e.colourCode = lastColourCode;
        emit(e);
        s = SlotState();
    }

    void Receiver::voiceActivity(int slot, int cc, double t, bool sync) {
        SlotState& s = slots[slot];
        if (!s.active) {
            s.active = true;
            s.start = t;
            Event e;
            e.proto = Proto::DMR;
            e.time = t;
            e.slot = slot;
            e.colourCode = cc;
            e.kind = "Voice";
            e.detail = sync ? "voice started (no header heard yet)" : "voice";
            e.encrypted = s.piSeen;
            emit(e);
        }
        s.lastVoice = t;
    }

    // Burst bits from dibits -54..77 around the sync start
    static void burstBits(const SyncFinder& f, const SyncHit& h, uint8_t* bits) {
        for (int i = 0; i < 132; i++) {
            int d = f.dibit(h, i - 54);
            bits[2 * i] = (uint8_t)((d >> 1) & 1);
            bits[2 * i + 1] = (uint8_t)(d & 1);
        }
    }

    void Receiver::onDmr(const SyncHit& h) {
        uint8_t bits[264];
        burstBits(dmrSync, h, bits);
        double t = timeOf(h.t0);

        // Which timeslot
        int slot = 0;
        bool bs = h.pattern == BS_VOICE || h.pattern == BS_DATA;
        if (h.pattern == DMO1_VOICE || h.pattern == DMO1_DATA) { slot = 1; }
        else if (h.pattern == DMO2_VOICE || h.pattern == DMO2_DATA) { slot = 2; }
        else if (bs) {
            // CACH TACT: the TC bit (second TACT bit, CACH bit 4) names the slot. Bursts 30 ms apart alternate.
            int d = dmrSync.dibit(h, -66 + 2);   // CACH bit 4 is the first bit of CACH dibit 2
            int tc = (d >> 1) & 1;
            int64_t gap = h.t0 - lastBsBurst;
            if (lastTc >= 0 && gap > 1300 && gap < 1580 && tc == lastTc) { tc ^= 1; }   // inconsistent CACH: trust the alternation
            lastTc = tc;
            lastBsBurst = h.t0;
            slot = tc + 1;
        }

        bool voice = h.pattern == BS_VOICE || h.pattern == MS_VOICE || h.pattern == DMO1_VOICE || h.pattern == DMO2_VOICE;
        if (voice) {
            // A voice sync alone could be noise: believe it when the next superframe's sync lands 360 ms later
            int64_t prev = lastVoiceSync[slot];
            lastVoiceSync[slot] = h.t0;
            int64_t err = h.t0 - prev - 6 * BURST_GAP;
            bool confirmed = slots[slot].active || (err >= -2 * VOICE_SPS && err <= 2 * VOICE_SPS);
            if (confirmed) {
                dmrBursts++;
                lastProto = (int)Proto::DMR;
                voiceActivity(slot, lastColourCode, t, true);
            }
            for (int n = 1; n <= 5; n++) {
                SyncHit f = h;
                f.t0 = h.t0 + n * BURST_GAP;
                follows.push_back({ f, slot, n });
            }
            return;
        }

        // Data burst: slot type, then the BPTC block
        uint32_t st = 0;
        for (int i = 98; i < 108; i++) { st = (st << 1) | bits[i]; }
        for (int i = 156; i < 166; i++) { st = (st << 1) | bits[i]; }
        int stData = golay2087Decode(st);
        if (stData < 0) { return; }
        int cc = stData >> 4, dataType = stData & 0x0F;
        if (dataType > 9 || dataType == 7 || dataType == 8) { return; }   // reserved, or rate 1/2, 3/4 data blocks (not BPTC-checked here)

        uint8_t info196[196];
        memcpy(info196, bits, 98);
        memcpy(info196 + 98, bits + 166, 98);
        int fixes = 0;
        bool clean = false;
        auto info = bptc196Decode(info196, &fixes, &clean);
        auto bytes = bitsToBytes(info);
        // A burst counts once its BPTC block is consistent (noise almost never is)
        if (!clean) { return; }
        dmrBursts++;
        lastProto = (int)Proto::DMR;
        lastColourCode = cc;

        Event e;
        e.proto = Proto::DMR;
        e.time = t;
        e.slot = slot;
        e.colourCode = cc;
        SlotState& s = slots[slot];

        switch (dataType) {
        case 1:   // voice LC header
        case 2: { // terminator with LC
            uint8_t par[3];
            rs129Parity(bytes.data(), par);
            uint8_t mask = dataType == 1 ? 0x96 : 0x99;
            bool rsOk = (par[0] ^ mask) == bytes[9] && (par[1] ^ mask) == bytes[10] && (par[2] ^ mask) == bytes[11];
            if (!rsOk) { return; }
            LinkControl lc = parseLc(bytes.data());
            if (lc.flco != 0 && lc.flco != 3) {
                e.kind = dataType == 1 ? "Header (other LC)" : "Terminator (other LC)";
                char b[32];
                snprintf(b, sizeof(b), "FLCO %d FID %d", lc.flco, lc.fid);
                e.detail = b;
                emit(e);
                return;
            }
            e.hasIds = true;
            e.src = lc.src;
            e.dst = lc.dst;
            e.group = lc.group;
            e.emergency = lc.emergency;
            e.encrypted = lc.privacy || s.piSeen;
            if (dataType == 1) {
                bool wasActive = s.active;
                s.active = true;
                if (!wasActive) { s.start = t; }
                s.lastVoice = t;
                s.src = lc.src;
                s.dst = lc.dst;
                s.group = lc.group;
                s.emergency = lc.emergency;
                s.encrypted = e.encrypted;
                s.idsKnown = true;
                e.kind = "Call start";
                e.detail = lc.fid ? "manufacturer FID " + std::to_string(lc.fid) : "";
                emit(e);
            }
            else {
                s.src = lc.src;
                s.dst = lc.dst;
                s.group = lc.group;
                s.idsKnown = true;
                if (!s.active) {
                    s.active = true;
                    s.start = t;
                }
                endCall(slot, t, "terminator");
            }
            return;
        }
        case 0: {   // privacy indicator header: the call that follows is encrypted
            if (!clean) { return; }
            s.piSeen = true;
            s.encrypted = true;
            e.kind = "Encryption header";
            e.encrypted = true;
            char b[64];
            snprintf(b, sizeof(b), "algorithm %d, key %d", bytes[0] & 0x07, bytes[2]);
            e.detail = b;
            emit(e);
            return;
        }
        case 3:     // CSBK
        case 6: {   // data header
            uint16_t mask = dataType == 3 ? 0xA5A5 : 0xCCCC;
            uint16_t rx = (uint16_t)((bytes[10] << 8) | bytes[11]);
            bool crcOk = (uint16_t)(crcCcitt(bytes.data(), 10, 0x0000) ^ mask) == rx || (uint16_t)(~crcCcitt(bytes.data(), 10, 0xFFFF) ^ mask) == rx;
            if (!crcOk) { return; }
            if (dataType == 3) {
                int op = bytes[0] & 0x3F, fid = bytes[1];
                e.kind = csbkName(op, fid);
                if (fid == 0 && (op == 0x04 || op == 0x05 || op == 0x3D || op == 0x1F || op == 0x20)) {
                    e.hasIds = true;
                    e.dst = ((uint32_t)bytes[4] << 16) | ((uint32_t)bytes[5] << 8) | bytes[6];
                    e.src = ((uint32_t)bytes[7] << 16) | ((uint32_t)bytes[8] << 8) | bytes[9];
                    e.group = op == 0x3D ? (bytes[2] & 0x40) != 0 : false;
                }
                char b[48];
                snprintf(b, sizeof(b), "opcode 0x%02X FID 0x%02X", op, fid);
                e.detail = b;
            }
            else {
                int dpf = bytes[0] & 0x0F;
                static const char* dpfNames[16] = { "UDT", "Response", "Unconfirmed data", "Confirmed data", "", "", "", "", "",
                                                    "", "", "", "", "Defined short data", "Raw/status short data", "Proprietary" };
                e.kind = "Data header";
                e.detail = dpfNames[dpf];
                e.hasIds = true;
                e.group = (bytes[0] & 0x80) != 0;
                e.dst = ((uint32_t)bytes[2] << 16) | ((uint32_t)bytes[3] << 8) | bytes[4];
                e.src = ((uint32_t)bytes[5] << 16) | ((uint32_t)bytes[6] << 8) | bytes[7];
            }
            emit(e);
            return;
        }
        default:
            return;   // idle, data blocks, MBC: counted only
        }
    }

    void Receiver::onDmrVoiceFollow(const SyncHit& h, int slot, int n) {
        uint8_t bits[264];
        burstBits(dmrSync, h, bits);
        // EMB: colour code (4), PI (1), LCSS (2), parity (9)
        int cc = (bits[108] << 3) | (bits[109] << 2) | (bits[110] << 1) | bits[111];
        int pi = bits[112];
        int lcss = (bits[113] << 1) | bits[114];
        if (lastColourCode >= 0 && cc != lastColourCode) { return; }   // not our call (or noise)
        SlotState& s = slots[slot];
        double t = timeOf(h.t0);
        if (s.active) { s.lastVoice = t; }
        if (pi) { s.piSeen = true; }
        // Embedded LC fragments: first (1), continuation (3), last (2)
        if (lcss == 1) {
            s.emb.assign(bits + 116, bits + 148);
            s.embFrags = 1;
        }
        else if (lcss == 3 && s.embFrags >= 1 && s.embFrags < 3) {
            s.emb.insert(s.emb.end(), bits + 116, bits + 148);
            s.embFrags++;
        }
        else if (lcss == 2 && s.embFrags == 3) {
            s.emb.insert(s.emb.end(), bits + 116, bits + 148);
            uint8_t lc9[9];
            if (embeddedLcDecode(s.emb, lc9)) {
                LinkControl lc = parseLc(lc9);
                if ((lc.flco == 0 || lc.flco == 3) && !s.idsKnown && s.active) {
                    s.src = lc.src;
                    s.dst = lc.dst;
                    s.group = lc.group;
                    s.emergency = lc.emergency;
                    s.encrypted = lc.privacy || s.piSeen;
                    s.idsKnown = true;
                    Event e;
                    e.proto = Proto::DMR;
                    e.time = t;
                    e.slot = slot;
                    e.colourCode = cc;
                    e.kind = "Call (late entry)";
                    e.hasIds = true;
                    e.src = lc.src;
                    e.dst = lc.dst;
                    e.group = lc.group;
                    e.emergency = lc.emergency;
                    e.encrypted = s.encrypted;
                    emit(e);
                }
            }
            s.embFrags = 0;
        }
        else { s.embFrags = 0; }
        (void)n;
    }

    // ---- NXDN ----
    void Receiver::handleNxdn(const SyncFinder& f, const SyncHit& h, Proto p) {
        // Descramble the first 8 body dibits (LICH) with the 9-bit PN sequence (x^9 + x^5 + 1, seed 0xE4)
        int lfsr = 0xE4;
        int lich = 0, offBits = 0;
        for (int i = 0; i < 8; i++) {
            int pn = lfsr & 1;
            int fb = ((lfsr >> 4) ^ lfsr) & 1;
            lfsr = (lfsr >> 1) | (fb << 8);
            int d = f.dibit(h, 10 + i);
            if (pn) { d ^= 2; }
            lich = (lich << 1) | ((d >> 1) & 1);
            offBits += d & 1;
        }
        int par = ((lich >> 7) ^ (lich >> 6) ^ (lich >> 5) ^ (lich >> 4)) & 1;
        if (par != (lich & 1) || offBits < 7) { return; }
        // Whole frame body: 182 dibits after the sync, descrambled, MSB first
        uint8_t d[182];
        for (int i = 0; i < 182; i++) { d[i] = (uint8_t)f.dibit(h, 10 + i); }
        nxdn::scramble(d, 182);
        uint8_t bits[364];
        for (int i = 0; i < 182; i++) {
            bits[2 * i] = (uint8_t)(d[i] >> 1);
            bits[2 * i + 1] = (uint8_t)(d[i] & 1);
        }
        int rfType = (lich >> 6) & 3, fc = (lich >> 4) & 3;
        bool traffic = rfType == 1 || rfType == 2;
        if (traffic) { nxdnTraffic(bits, fc, h, p); }
        // Believe NXDN only after two good frames close together (a 10-symbol sync can occur by chance)
        int64_t gap = h.t0 - lastNxdn;
        lastNxdn = h.t0;
        int64_t frameLen = (p == Proto::NXDN48) ? 3840 : 1920;   // 80 / 40 ms
        if (gap > frameLen * 4) {
            nxdnRun = 1;
            return;
        }
        nxdnRun++;
        nxdnFrames++;
        lastProto = (int)p;
        static const char* rf[4] = { "Control channel (RCCH)", "Traffic channel (RTCH)", "Direct (RDCH)", "Traffic (RTCH-C)" };
        int opt = (lich >> 2) & 3, dir = (lich >> 1) & 1;
        // Report a change of channel type, not every frame
        if (lich == lastLich && nxdnRun > 2) { return; }
        lastLich = lich;
        Event e;
        e.proto = p;
        e.time = timeOf(h.t0);
        e.kind = rf[rfType];
        char b[96];
        snprintf(b, sizeof(b), "LICH 0x%02X: function %d, option %d, %s", lich, fc, opt, dir ? "outbound" : "inbound");
        e.detail = b;
        emit(e);
    }

    void Receiver::onNxdn96(const SyncHit& h) { handleNxdn(nxdn96Sync, h, Proto::NXDN96); }

    // ---- YSF ----
    void Receiver::onYsf(const SyncHit& h) {
        int d[100];
        for (int i = 0; i < 100; i++) { d[i] = ysfSync.dibit(h, 20 + i); }
        ysf::Fich f;
        if (!ysf::fichDecode(d, f)) { return; }
        ysfFrames++;
        lastProto = (int)Proto::YSF;
        int key = f.fi << 16 | f.cm << 12 | f.dt << 8 | f.sql << 7 | f.sq;
        bool fresh = h.t0 - lastYsf > (int64_t)(SAMPLE_RATE * 1.0);
        lastYsf = h.t0;
        if (key == lastFich && !fresh && f.fi == 1) { return; }
        lastFich = key;
        Event e;
        e.proto = Proto::YSF;
        e.time = timeOf(h.t0);
        e.kind = std::string("YSF ") + ysf::frameName(f.fi);
        char b[160];
        snprintf(b, sizeof(b), "%s, call %s%s, frame %d of %d", ysf::dataTypeName(f.dt), ysf::callModeName(f.cm),
                 f.sql ? (", squelch code " + std::to_string(f.sq)).c_str() : "", f.fn, f.ft + 1);
        e.detail = b;
        emit(e);
    }

    // Traffic channel: SACCH (call metadata in every frame) and FACCH1 (call set-up/release, stolen from voice)
    void Receiver::nxdnTraffic(const uint8_t* bits, int fc, const SyncHit& h, Proto p) {
        double t = timeOf(h.t0);
        auto report = [&](const nxdn::Message& m, const char* via) {
            if (m.type < 0) { return; }
            bool call = m.type == 0x01 || m.type == 0x04 || m.type == 0x05;
            bool release = m.type == 0x07 || m.type == 0x08;
            if (!call && !release) { return; }
            if (m.src == 0 && m.dst == 0) { return; }
            bool same = nxdnCall.src == m.src && nxdnCall.dst == m.dst && (call ? nxdnCall.active : (!nxdnCall.active && t - nxdnCall.last < 1.0));
            nxdnCall.last = t;
            if (same) { return; }   // the same message again (both FACCH1 halves, every superframe)
            Event e;
            e.proto = p;
            e.time = t;
            e.kind = nxdn::messageName(m.type);
            e.hasIds = true;
            e.src = m.src;
            e.dst = m.dst;
            e.group = m.group;
            e.emergency = m.emergency;
            e.encrypted = m.cipher != 0;
            char b[128];
            static const char* ciph[4] = { "", ", scrambler", ", DES", ", AES" };
            snprintf(b, sizeof(b), "%s %u -> %s %u%s%s (%s)", "unit", m.src, m.group ? "group" : "unit", m.dst,
                     ciph[m.cipher & 3], m.emergency ? ", EMERGENCY" : "", via);
            e.detail = b;
            nxdnCall.active = call;
            nxdnCall.src = m.src;
            nxdnCall.dst = m.dst;
            emit(e);
        };
        if (nxdnCall.active && t - nxdnCall.last > 1.0) { nxdnCall.active = false; }

        // FACCH1 in either half of the frame (CRC-12 protected)
        for (int half = 0; half < 2; half++) {
            uint8_t m[80];
            if (nxdn::facch1Decode(bits + 76 + 144 * half, m)) { report(nxdn::parseMessage(m, 80), "FACCH1"); }
        }

        // SACCH: 26 bits = structure (2), RAN (6), 18 data bits
        uint8_t s[26];
        if (fc == 1 || !nxdn::sacchDecode(bits + 16, s)) { return; }   // fc 1: UDCH, no SACCH
        int sf = (int)nxdn::bitsValue(s, 0, 2);
        if (fc == 0) {   // non-superframe: one complete short message
            report(nxdn::parseMessage(s + 8, 18), "SACCH");
            return;
        }
        // Superframe: four 18-bit segments make one 72-bit message. Keep the order they arrived in.
        if (h.t0 - sacchLast > (p == Proto::NXDN48 ? 3840 : 1920) * 2) { sacchCount = 0; }
        sacchLast = h.t0;
        if (sacchCount == 4) {
            for (int k = 0; k < 3; k++) {
                sacchSf[k] = sacchSf[k + 1];
                sacchRan[k] = sacchRan[k + 1];
                memcpy(sacchSeg[k], sacchSeg[k + 1], 18);
            }
            sacchCount = 3;
        }
        sacchSf[sacchCount] = sf;
        sacchRan[sacchCount] = (int)nxdn::bitsValue(s, 2, 6);
        memcpy(sacchSeg[sacchCount], s + 8, 18);
        sacchCount++;
        if (sacchCount < 4) { return; }
        // The structure field counts the segments 3,2,1,0 (or 0..3): require a complete run in either order
        bool down = sacchSf[0] == 3 && sacchSf[1] == 2 && sacchSf[2] == 1 && sacchSf[3] == 0;
        bool up = sacchSf[0] == 0 && sacchSf[1] == 1 && sacchSf[2] == 2 && sacchSf[3] == 3;
        if (!down && !up) { return; }
        bool sameRan = sacchRan[0] == sacchRan[1] && sacchRan[1] == sacchRan[2] && sacchRan[2] == sacchRan[3];
        if (!sameRan) { return; }
        uint8_t msg[72];
        for (int k = 0; k < 4; k++) { memcpy(msg + 18 * k, sacchSeg[k], 18); }
        sacchCount = 0;
        // CRC-6 alone lets about one random segment in 64 through: believe a new call only when two superframes agree
        nxdn::Message m = nxdn::parseMessage(msg, 72);
        bool known = nxdnCall.active && m.src == nxdnCall.src && m.dst == nxdnCall.dst;
        bool repeated = sacchPrevValid && memcmp(sacchPrev, msg, 72) == 0;
        memcpy(sacchPrev, msg, 72);
        sacchPrevValid = true;
        if (known || repeated) { report(m, "SACCH"); }
    }

    // ---- dPMR ----
    static int crc7(const uint8_t* bits, int n) {
        int crc = 0;
        for (int i = 0; i < n; i++) {
            int fb = ((crc >> 6) & 1) ^ bits[i];
            crc = (crc << 1) & 0x7F;
            if (fb) { crc ^= 0x09; }
        }
        return crc;
    }

    // 72 channel bits -> 48 data bits; tries the two plausible scrambler and interleaver conventions
    static bool dpmrCch(const uint8_t* in, uint8_t* out48) {
        for (int sv = 0; sv < 2; sv++) {
            uint8_t ds[72];
            int S[9] = { 1, 1, 1, 1, 1, 1, 1, 1, 1 };
            for (int i = 0; i < 72; i++) {
                if (sv == 0) {
                    ds[i] = in[i] ^ S[0];
                    int t = S[4] ^ S[0];
                    for (int j = 0; j < 8; j++) { S[j] = S[j + 1]; }
                    S[8] = t;
                }
                else {
                    ds[i] = in[i] ^ S[8];
                    int t = S[8] ^ S[4];
                    for (int j = 8; j > 0; j--) { S[j] = S[j - 1]; }
                    S[0] = t;
                }
            }
            for (int iv = 0; iv < 2; iv++) {
                uint8_t di[72];
                for (int r = 0; r < 6; r++) {
                    for (int c = 0; c < 12; c++) {
                        if (iv == 0) { di[r * 12 + c] = ds[c * 6 + r]; }
                        else { di[c * 6 + r] = ds[r * 12 + c]; }
                    }
                }
                // Six Hamming(12,8) words, data bits first
                for (int w = 0; w < 6; w++) {
                    for (int k = 0; k < 8; k++) { out48[w * 8 + k] = di[w * 12 + k]; }
                }
                int c = 0;
                for (int k = 41; k < 48; k++) { c = (c << 1) | out48[k]; }
                if (crc7(out48, 41) == c) { return true; }
            }
        }
        return false;
    }

    void Receiver::onNarrow(const SyncHit& h) {
        if (h.pattern == NXDN_FSW) {
            handleNxdn(narrowSync, h, Proto::NXDN48);
            return;
        }
        if (h.pattern == DPMR_FS1) { return; }   // header frame: the IDs come again in the payload frames
        // FS2 voice/data frame pair: one control channel (CCH) in each 80 ms frame
        for (int part = 0; part < 2; part++) {
            int start = part == 0 ? 12 : 12 + 36 + 144 + 12;
            uint8_t bits[72];
            for (int i = 0; i < 36; i++) {
                int d = narrowSync.dibit(h, start + i);
                bits[2 * i] = (uint8_t)((d >> 1) & 1);
                bits[2 * i + 1] = (uint8_t)(d & 1);
            }
            uint8_t data[48];
            if (!dpmrCch(bits, data)) { continue; }
            dpmrFrames++;
            lastProto = (int)Proto::DPMR;
            dpmrLast = h.t0;
            auto field = [&](int a, int n) {
                uint32_t v = 0;
                for (int k = 0; k < n; k++) { v = (v << 1) | data[a + k]; }
                return v;
            };
            int frameNo = (int)field(0, 2);
            uint32_t chunk = field(2, 12);
            int mode = (int)field(14, 3), version = (int)field(17, 2), format = (int)field(19, 2);
            bool emergency = field(21, 1) != 0;
            if (frameNo == 0) { dpmrCalledHi = chunk; dpmrHave |= 1; }
            else if (frameNo == 1 && (dpmrHave & 1)) { dpmrCalled = (dpmrCalledHi << 12) | chunk; dpmrHave |= 2; }
            else if (frameNo == 2) { dpmrOwnHi = chunk; dpmrHave |= 4; }
            else if (frameNo == 3 && (dpmrHave & 4)) { dpmrOwn = (dpmrOwnHi << 12) | chunk; dpmrHave |= 8; }
            if ((dpmrHave & 0xA) == 0xA && !dpmrActive) {
                dpmrActive = true;
                Event e;
                e.proto = Proto::DPMR;
                e.time = timeOf(h.t0);
                e.kind = "Call start";
                e.hasIds = true;
                e.src = dpmrOwn;
                e.dst = dpmrCalled;
                e.group = format != 0;
                e.emergency = emergency;
                e.encrypted = version == 3;
                char b[96];
                snprintf(b, sizeof(b), "from %s to %s, mode %d, format %d", dpmrIdString(dpmrOwn).c_str(), dpmrIdString(dpmrCalled).c_str(), mode, format);
                e.detail = b;
                emit(e);
            }
        }
        if (!dpmrActive && dmrSync.now() - dpmrLast > 48000) { dpmrHave = 0; }
    }
}
