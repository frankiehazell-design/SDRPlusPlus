#include "afsk.h"
#include <algorithm>

namespace util {
    // ---- AFSK 1200 -------------------------------------------------------------------------------------

    Afsk1200::Afsk1200(double rate, double spaceHz) : rate(rate) {
        sps = rate / 1200.0;
        n = (int)std::lround(sps);
        stm = std::polar(1.0, -2 * PI * 1200.0 / rate);
        sts = std::polar(1.0, -2 * PI * spaceHz / rate);
        reset();
    }

    void Afsk1200::reset() {
        rm.assign(n, 0);
        rs.assign(n, 0);
        sm = ss = 0;
        pm = ps = 1;
        at = 0;
        phase = 0;
        prevD = 0;
        count = 0;
    }

    int Afsk1200::push(float x) {
        // Sliding one-bit correlation with each tone
        std::complex<double> a = pm * (double)x, b = ps * (double)x;
        pm *= stm;
        ps *= sts;
        if ((++count & 1023) == 0) {
            pm /= std::abs(pm);
            ps /= std::abs(ps);
        }
        sm += a - rm[at];
        ss += b - rs[at];
        rm[at] = a;
        rs[at] = b;
        at = (at + 1) % n;
        int d = std::norm(sm) > std::norm(ss) ? 1 : 0;
        // Clock: bit edges at phase 0, decisions at 0.5; nudge towards each edge seen
        if (d != prevD) {
            double err = phase < 0.5 ? phase : phase - 1.0;
            phase -= 0.35 * err;
            if (phase < 0) { phase += 1.0; }
        }
        prevD = d;
        double before = phase;
        phase += 1.0 / sps;
        if (phase >= 1.0) { phase -= 1.0; }
        if (before < 0.5 && (phase >= 0.5 || phase < before)) { return d; }
        return -1;
    }

    // ---- MDC1200 ---------------------------------------------------------------------------------------

    namespace mdc {
        static const int TAPS[4] = { 0, 2, 5, 6 };

        uint16_t crc(const uint8_t* bytes, int n) {
            uint16_t c = 0;
            for (int i = 0; i < n; i++) {
                for (int j = 0; j < 8; j++) {
                    int b = (bytes[i] >> j) & 1;
                    if ((c ^ b) & 1) { c = (uint16_t)((c >> 1) ^ 0x8408); }
                    else { c >>= 1; }
                }
            }
            return (uint16_t)(c ^ 0xFFFF);
        }

        static void parity(const int* d, int* p) {
            for (int i = 0; i < 56; i++) {
                int v = 0;
                for (int t : TAPS) {
                    if (i - t >= 0) { v ^= d[i - t]; }
                }
                p[i] = v;
            }
        }

        std::vector<int> encodePacket(const uint8_t data[7]) {
            int out[112];
            for (int k = 0; k < 7; k++) {
                for (int j = 0; j < 8; j++) { out[8 * k + j] = (data[k] >> j) & 1; }
            }
            parity(out, out + 56);
            std::vector<int> in(112);
            for (int col = 0; col < 16; col++) {
                for (int row = 0; row < 7; row++) { in[16 * row + col] = out[7 * col + row]; }
            }
            return in;
        }

        static bool crcOk(const int* d, uint8_t data[7]) {
            for (int k = 0; k < 7; k++) {
                data[k] = 0;
                for (int j = 0; j < 8; j++) { data[k] |= (uint8_t)(d[8 * k + j] << j); }
            }
            uint16_t c = crc(data, 4);
            return (c & 0xFF) == data[4] && (c >> 8) == data[5];
        }

        bool decodePacket(const std::vector<int>& in, uint8_t data[7], int& corrected) {
            int out[112];
            for (int col = 0; col < 16; col++) {
                for (int row = 0; row < 7; row++) { out[7 * col + row] = in[16 * row + col]; }
            }
            corrected = 0;
            if (crcOk(out, data)) { return true; }
            // Majority logic: flip a data bit when 3 or more of the parity checks it is in fail
            int d[56], p[56], fail[56];
            std::copy(out, out + 56, d);
            parity(d, p);
            for (int i = 0; i < 56; i++) { fail[i] = p[i] ^ out[56 + i]; }
            for (int i = 0; i < 56; i++) {
                int bad = 0, checks = 0;
                for (int t : TAPS) {
                    if (i + t < 56) {
                        checks++;
                        bad += fail[i + t];
                    }
                }
                if (bad >= 3 || (checks <= 2 && bad == checks && checks > 0)) {
                    d[i] ^= 1;
                    corrected++;
                }
            }
            return corrected > 0 && crcOk(d, data);
        }

        std::string opName(int op, int arg) {
            switch (op) {
            case 0x00: return "Emergency";
            case 0x01: return arg & 0x80 ? "PTT ID (end of call)" : "PTT ID (start of call)";
            case 0x11: return "Remote monitor";
            case 0x20: return "Acknowledge emergency";
            case 0x22: return "Call alert / page";
            case 0x23: return "Acknowledge";
            case 0x2B: return arg == 0x0C ? "Radio inhibit" : (arg == 0x0B ? "Radio enable" : "Inhibit/enable");
            case 0x35: return "Selective call (2 packets)";
            case 0x46: case 0x47: return "Status";
            case 0x63: return "Radio check";
            default: return "Op " + hex(op, 2);
            }
        }
    }

    const double MdcMode::IQ_RATE = 24000.0;

    MdcMode::MdcMode() : fm(IQ_RATE), afsk(IQ_RATE) { reset(); }

    void MdcMode::reset() {
        fm.reset();
        dc.reset();
        afsk.reset();
        prevS = 0;
        sr = 0;
        collecting = -1;
        pkt.clear();
    }

    void MdcMode::process(const cf* iq, int n) {
        for (int i = 0; i < n; i++) {
            int b = afsk.push(dc.step(fm.step(iq[i])));
            if (b >= 0) { bit(b); }
        }
    }

    static int popcount64(uint64_t x) {
        int c = 0;
        while (x) {
            x &= x - 1;
            c++;
        }
        return c;
    }

    void MdcMode::bit(int s) {
        int c = s ^ prevS;   // NRZI
        prevS = s;
        if (collecting >= 0) {
            pkt.push_back(inv ? c ^ 1 : c);
            if ((int)pkt.size() == 112) {
                uint8_t d[7];
                int fixed;
                if (mdc::decodePacket(pkt, d, fixed)) {
                    int op = d[0], arg = d[1], unit = d[2] << 8 | d[3];
                    bool emerg = op == 0x00;
                    last = mdc::opName(op, arg) + " from " + hex(unit, 4);
                    emit("MDC1200", "unit " + hex(unit, 4), mdc::opName(op, arg) + ", arg " + hex(arg, 2) + (fixed ? fmt(", %d bits corrected", fixed) : ""), emerg);
                }
                collecting = -1;
                pkt.clear();
            }
            return;
        }
        sr = ((sr << 1) | (uint64_t)c) & 0xFFFFFFFFFFull;
        if (popcount64(sr ^ mdc::SYNC) <= 3) {
            inv = false;
            collecting = 0;
        }
        else if (popcount64(sr ^ (~mdc::SYNC & 0xFFFFFFFFFFull)) <= 3) {
            inv = true;
            collecting = 0;
        }
    }

    std::string MdcMode::status() { return last.empty() ? "Listening" : "Last: " + last; }

    // ---- FleetSync II ----------------------------------------------------------------------------------

    namespace fleetsync {
        uint16_t crc15(const int* bits) {
            uint16_t reg = 1;
            for (int i = 0; i < 48; i++) {
                int fb = ((reg >> 14) ^ bits[i]) & 1;
                reg = (uint16_t)((reg << 1) & 0x7FFF);
                if (fb) { reg ^= 0x6815; }
            }
            return reg;
        }

        void seal(int* b) {
            uint16_t c = crc15(b);
            for (int i = 0; i < 15; i++) { b[48 + i] = (c >> (14 - i)) & 1; }
            int p = 0;
            for (int i = 0; i < 63; i++) { p ^= b[i]; }
            b[63] = p;
        }

        static bool ok(const int* b) {
            uint16_t c = crc15(b), r = 0;
            for (int i = 0; i < 15; i++) { r = (uint16_t)(r << 1 | b[48 + i]); }
            int p = 0;
            for (int i = 0; i < 64; i++) { p ^= b[i]; }
            return c == r && p == 0;
        }

        bool check(int* b, int& corrected) {
            corrected = 0;
            if (ok(b)) { return true; }
            for (int i = 0; i < 64; i++) {
                b[i] ^= 1;
                if (ok(b)) {
                    corrected = 1;
                    return true;
                }
                b[i] ^= 1;
            }
            return false;
        }
    }

    const double FleetSyncMode::IQ_RATE = 24000.0;

    FleetSyncMode::FleetSyncMode() : fm(IQ_RATE), afsk(IQ_RATE) { reset(); }

    void FleetSyncMode::reset() {
        fm.reset();
        dc.reset();
        afsk.reset();
        sr = 0;
        collecting = -1;
        msg.clear();
    }

    void FleetSyncMode::process(const cf* iq, int n) {
        for (int i = 0; i < n; i++) {
            int b = afsk.push(dc.step(fm.step(iq[i])));
            if (b >= 0) { bit(b); }
        }
    }

    void FleetSyncMode::bit(int b) {
        if (collecting >= 0) {
            msg.push_back(b);
            if ((int)msg.size() == 128) {
                Event e;
                if (decode(msg, e)) {
                    last = e.summary;
                    if (onEvent) { onEvent(e); }
                }
                collecting = -1;
                msg.clear();
            }
            return;
        }
        sr = ((sr << 1) | (uint32_t)b) & 0x1FFFFF;
        uint32_t x = sr ^ fleetsync::SYNC21;
        int errs = 0;
        while (x) {
            x &= x - 1;
            errs++;
        }
        if (errs <= 1) { collecting = 0; }
    }

    bool FleetSyncMode::decode(std::vector<int> bits, Event& e) {
        // Absolute positions as sdrtrunk numbers them: the sync word is 0..20, block 1 is 21..84, block 2 85..148
        int fixed1, fixed2;
        if (!fleetsync::check(&bits[0], fixed1)) { return false; }
        bool b2 = fleetsync::check(&bits[64], fixed2);
        auto get = [&](int from, int to) {
            int v = 0;
            for (int i = from; i <= to; i++) { v = v << 1 | bits[i - 21]; }
            return v;
        };
        auto flag = [&](int i) { return bits[i - 21] != 0; };
        int fleet = get(37, 44) + 99, from = get(45, 56) + 999, to = get(57, 68) + 999;
        int toFleet = flag(36) && b2 ? get(85, 92) + 99 : fleet;
        std::string type;
        bool alert = false;
        if (flag(31)) { type = "Acknowledge"; }
        else if (flag(35)) { type = "GPS report (position not shown)"; }
        else if (flag(30)) { type = fmt("Status %d", get(21, 27)); }
        else if (flag(29)) { type = "ID (ANI)"; }
        else if (!flag(26)) { type = "Page"; }
        else if (!flag(24) && !flag(22)) {
            type = "Emergency / lone worker";
            alert = true;
        }
        else { type = "Message"; }
        if (!flag(27)) { type += ", end of transmission"; }
        e.kind = "FleetSync II";
        e.summary = fmt("%d-%d to %d-%d", fleet, from, toFleet, to);
        e.detail = type + (fixed1 + (b2 ? fixed2 : 0) ? ", 1 bit corrected" : "");
        e.alert = alert;
        return true;
    }

    std::string FleetSyncMode::status() { return last.empty() ? "Listening" : "Last: " + last; }
}
