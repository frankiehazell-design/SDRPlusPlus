#pragma once
// Waterfall marks: where and when each identified signal was seen, in waterfall lines, so the GUI can draw a box
// over the part of the waterfall that shows it. No GUI code here, so it can be tested on its own.
#include "sigid.h"
#include <algorithm>
#include <cstdint>
#include <vector>

namespace sigid {

    struct Mark {
        int signalId = 0;
        double freqHz = 0.0, bandwidthHz = 0.0;
        double centreHz = 0.0;           // waterfall centre frequency when it was seen (old rows keep old centres)
        uint64_t firstLine = 0, lastLine = 0;   // waterfall line counter at the start of the first capture and the end
                                                // of the last capture that saw it
        uint64_t lastPass = 0;
        float snrDb = 0.0f;
        Classification cls;
    };

    class MarkHistory {
    public:
        // After an analysis pass: the capture it analysed began at waterfall line startLine and ended at endLine,
        // with the waterfall centred on centreHz. A signal seen in this pass and the one before (at the same centre)
        // extends its box; otherwise it starts a new one. Marks that scrolled more than keepLines off are dropped.
        void addPass(const std::vector<TrackedSignal>& sigs, uint64_t pass, uint64_t startLine, uint64_t endLine,
                     double centreHz, uint64_t keepLines) {
            if (endLine < startLine) { endLine = startLine; }
            for (const auto& s : sigs) {
                if (s.lastSeen != pass) { continue; }
                Mark* m = nullptr;
                for (auto it = marks_.rbegin(); it != marks_.rend(); ++it) {
                    if (it->signalId == s.id) { m = &*it; break; }
                }
                if (m && m->lastPass + 1 == pass && m->centreHz == centreHz) {
                    m->lastLine = endLine;
                    m->lastPass = pass;
                    m->freqHz = s.freqHz;
                    m->bandwidthHz = std::max(m->bandwidthHz, s.bandwidthHz);
                    m->snrDb = std::max(m->snrDb, s.snrDb);
                    m->cls = s.cls;   // the label may firm up as more passes see it
                    continue;
                }
                Mark n;
                n.signalId = s.id;
                n.freqHz = s.freqHz;
                n.bandwidthHz = s.bandwidthHz;
                n.centreHz = centreHz;
                n.firstLine = startLine;
                n.lastLine = endLine;
                n.lastPass = pass;
                n.snrDb = s.snrDb;
                n.cls = s.cls;
                marks_.push_back(n);
            }
            marks_.erase(std::remove_if(marks_.begin(), marks_.end(),
                                        [&](const Mark& m) { return m.lastLine + keepLines < endLine; }),
                         marks_.end());
            if (marks_.size() > MAX_MARKS) { marks_.erase(marks_.begin(), marks_.begin() + (marks_.size() - MAX_MARKS)); }
        }

        const std::vector<Mark>& marks() const { return marks_; }
        void clear() { marks_.clear(); }

        static constexpr size_t MAX_MARKS = 3000;

    private:
        std::vector<Mark> marks_;
    };

}
