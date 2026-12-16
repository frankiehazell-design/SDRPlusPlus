#pragma once
#include "common.h"
#include <deque>

// NAVTEX (518 and 490 kHz, needs HF reception): SITOR-B, 100 baud FSK +-85 Hz. Each character is a 7-bit CCIR 476
// code with 4 marks; it is sent twice, the repeat (RX) five character slots before the main (DX) copy, so a burst of
// interference rarely takes both. Messages run "ZCZC B1B2B3B4" ... "NNNN"; B1 is the station, B2 the subject.
// These are public safety broadcasts to shipping (code tables from fldigi).
//
// MSF (60 kHz, Anthorn): the UK time signal. Carrier off at the start of each second for 100-300 ms carries two
// bits (A and B); a 500 ms gap marks the minute. A bits give year, month, day, weekday, hour and minute (BCD) for
// the minute that starts at the next marker; B bits give odd parity and summer time.
namespace util {
    namespace ccir476 {
        const int LTRS = 0x5A, FIGS = 0x36, ALPHA = 0x0F, BETA = 0x33, REP = 0x66;
        bool valid(int code);
        int toChar(int code, bool figs);   // -1 when none
        // Text -> codes (with LTRS/FIGS shifts as needed)
        std::vector<int> encode(const std::string& text, bool& figs);
        std::string subject(char b2);
    }

    class NavtexMode : public Mode {
    public:
        static const double IQ_RATE;
        NavtexMode();
        void reset() override;
        void process(const cf* iq, int n) override;
        std::string status() override;

    private:
        void bit(int b);
        void group(int code);
        void dx(int i);
        void text(char c);
        void endMessage(bool complete);
        FmDemod fm;
        Biquad lp;
        double phase = 0;
        int prevD = 0;
        float acc = 0;
        int accN = 0;
        std::vector<int> bits;
        bool locked = false;
        int pol = 0, groupPhase = 0;
        std::vector<int> groups;
        int slotParity = -1;
        bool figs = false;
        std::string msg, header;
        bool inMessage = false;
        int badRun = 0;
        std::string lastText;
    };

    namespace msf {
        // The 60 A and B bits of a minute for a time (UTC or BST as broadcast)
        void encode(int year, int month, int day, int dow, int hour, int minute, bool bst, int a[60], int b[60]);
        // Back to a time; false if a parity check fails
        bool decode(const int a[60], const int b[60], int& year, int& month, int& day, int& dow, int& hour, int& minute, bool& bst);
    }

    class MsfMode : public Mode {
    public:
        static const double IQ_RATE;
        MsfMode();
        void reset() override;
        void process(const cf* iq, int n) override;
        std::string status() override;

    private:
        void sample(bool on);
        Biquad lp;
        double hi = 0, lo = 0;
        bool on = true;
        long long t = 0, onSince = 0, secondStart = -1;
        int sec = -1;
        int A[60], B[60];
        std::string last;
        bool sawMarker = false;
        int aBit = 0, bBit = 0;
    };
}
