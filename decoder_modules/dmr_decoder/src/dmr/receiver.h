#pragma once
#include "fsk4.h"
#include <atomic>
#include <complex>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace dmr {
    enum class Proto { DMR, DPMR, NXDN48, NXDN96, YSF };
    const char* protoName(Proto p);

    // Something worth showing: call start/end, a control message, a data header...
    struct Event {
        Proto proto = Proto::DMR;
        double time = 0;       // seconds of signal processed
        int slot = 0;          // DMR timeslot 1/2, 0 when unknown or not TDMA
        int colourCode = -1;   // DMR colour code
        std::string kind;
        bool hasIds = false;
        uint32_t src = 0, dst = 0;
        bool group = true;
        bool emergency = false, encrypted = false;
        std::string detail;
    };

    // DMR link control (voice header, terminator, embedded): the 9 bytes interpreted
    struct LinkControl {
        int flco = 0, fid = 0, serviceOptions = 0;
        uint32_t dst = 0, src = 0;
        bool group = true, emergency = false, privacy = false;
    };
    LinkControl parseLc(const uint8_t* lc9);
    const char* csbkName(int opcode, int fid);

    class Receiver {
    public:
        Receiver();
        // 48 kHz complex baseband, channel at 0 Hz
        void process(const std::complex<float>* in, int count);
        void reset();

        std::function<void(const Event&)> onEvent;

        std::atomic<uint64_t> dmrBursts { 0 }, dpmrFrames { 0 }, nxdnFrames { 0 }, ysfFrames { 0 };
        std::atomic<int> lastColourCode { -1 };
        std::atomic<int> lastProto { -1 };

        struct SlotState {
            bool active = false;
            uint32_t src = 0, dst = 0;
            bool group = true, encrypted = false, emergency = false, idsKnown = false;
            double start = 0, lastVoice = 0;
            // Embedded LC assembly
            std::vector<uint8_t> emb;
            int embFrags = 0;
            bool piSeen = false;
        };
        SlotState slots[3];   // [0] unknown slot, [1] TS1, [2] TS2

    private:
        void onDmr(const SyncHit& h);
        void onDmrVoiceFollow(const SyncHit& h, int slot, int n);
        void onNarrow(const SyncHit& h);
        void onNxdn96(const SyncHit& h);
        void onYsf(const SyncHit& h);
        void handleNxdn(const SyncFinder& f, const SyncHit& h, Proto p);
        void nxdnTraffic(const uint8_t* bits, int fc, const SyncHit& h, Proto p);
        void emit(Event e);
        void voiceActivity(int slot, int cc, double t, bool sync);
        void endCall(int slot, double t, const char* why);
        double timeOf(int64_t sample) const { return sample / SAMPLE_RATE; }

        Discriminator wide, narrow;
        SyncFinder dmrSync, narrowSync, nxdn96Sync, ysfSync;
        struct Follow { SyncHit hit; int slot; int n; };
        std::vector<Follow> follows;
        int lastTc = -1;
        int64_t lastBsBurst = -1000000;
        int64_t lastVoiceSync[3] = { -1000000, -1000000, -1000000 };
        int lastLich = -1;
        // YSF: report a change of what the frames say, not every frame
        int lastFich = -1;
        int64_t lastYsf = -1000000;

        // NXDN needs two good frames in a row before it is believed
        int64_t lastNxdn = -1000000;
        int nxdnRun = 0;
        struct { bool active = false; uint32_t src = 0, dst = 0; double last = 0; } nxdnCall;
        uint8_t sacchSeg[4][18] = {};
        int sacchSf[4] = {}, sacchRan[4] = {};
        uint8_t sacchPrev[72] = {};
        bool sacchPrevValid = false;
        int sacchCount = 0;
        int64_t sacchLast = -1000000;
        // dPMR IDs gathered across frames
        uint32_t dpmrCalledHi = 0, dpmrOwnHi = 0;
        int dpmrHave = 0;
        uint32_t dpmrCalled = 0, dpmrOwn = 0;
        int64_t dpmrLast = -1000000;
        bool dpmrActive = false;
    };

    // dPMR air-interface ID (24 bits) to the 7-character dialling form
    std::string dpmrIdString(uint32_t id);
}
