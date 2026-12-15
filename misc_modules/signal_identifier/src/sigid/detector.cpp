#include "sigid.h"
#include <algorithm>
#include <cmath>

namespace sigid {
    namespace {
        // Welch PSD without the segments where an impulse lifted a large part of the band at once
        std::vector<float> welchPsdNoImpulses(const cf* x, size_t len, size_t fftSize, double fs, int& dropped) {
            dropped = 0;
            const size_t hop = fftSize / 2;
            size_t nseg = 0;
            for (size_t start = 0; start + fftSize <= len && nseg < 512; start += hop) { nseg++; }
            if (nseg < 8) { return welchPsd(x, len, fftSize); }
            FFT fft(fftSize);
            auto win = hannWindow(fftSize);
            std::vector<cf> buf(fftSize);
            std::vector<float> seg(nseg * fftSize);
            for (size_t k = 0; k < nseg; k++) {
                for (size_t i = 0; i < fftSize; i++) { buf[i] = x[k * hop + i] * win[i]; }
                fft.forward(buf.data());
                for (size_t i = 0; i < fftSize; i++) { seg[k * fftSize + i] = std::norm(buf[i]); }
            }
            // Typical level of each bin across the segments
            std::vector<float> med(fftSize), col(nseg);
            for (size_t i = 0; i < fftSize; i++) {
                for (size_t k = 0; k < nseg; k++) { col[k] = seg[k * fftSize + i]; }
                std::nth_element(col.begin(), col.begin() + nseg / 2, col.end());
                med[i] = col[nseg / 2] + 1e-30f;
            }
            // In noise about 1.6% of bins exceed 6x their median; an impulse lifts 10-40% of them. Real impulses
            // (recorded at 383 MHz) raise 1-2 segments in a row, about 3 ms; a real signal that switches on raises
            // a run as long as itself, and the shortest bursts that matter (a TETRA slot) last 14 ms. So a run of
            // raised segments lasting 12 ms or more is a signal and is kept. Segments overlap by half, so the
            // neighbours of an impulse segment carry part of the impulse too.
            std::vector<char> hit(nseg, 0), bad(nseg, 0);
            for (size_t k = 0; k < nseg; k++) {
                size_t hi = 0;
                for (size_t i = 0; i < fftSize; i++) { hi += seg[k * fftSize + i] > 6.0f * med[i]; }
                hit[k] = hi > fftSize / 12;
            }
            const size_t longRun = (size_t)std::ceil(0.012 * fs / (double)hop);
            for (size_t k = 0; k < nseg;) {
                if (!hit[k]) {
                    k++;
                    continue;
                }
                size_t e = k;
                while (e < nseg && hit[e]) { e++; }
                if (e - k >= longRun) { std::fill(hit.begin() + k, hit.begin() + e, 0); }
                k = e;
            }
            for (size_t k = 0; k < nseg; k++) {
                bad[k] = hit[k] || (k > 0 && hit[k - 1]) || (k + 1 < nseg && hit[k + 1]);
                dropped += bad[k];
            }
            // Mostly "impulses" means a real wideband burst filling the window: keep everything
            if ((size_t)dropped * 2 > nseg) { dropped = 0; }
            std::vector<double> acc(fftSize, 0.0);
            size_t used = 0;
            for (size_t k = 0; k < nseg; k++) {
                if (dropped && bad[k]) { continue; }
                for (size_t i = 0; i < fftSize; i++) { acc[i] += seg[k * fftSize + i]; }
                used++;
            }
            std::vector<float> shifted(fftSize);
            for (size_t i = 0; i < fftSize; i++) { shifted[(i + fftSize / 2) % fftSize] = (float)(acc[i] / used); }
            return shifted;
        }
    }

    std::vector<Detection> detectSignals(const cf* x, size_t len, double fs, const DetectorConfig& cfg) {
        std::vector<Detection> out;
        size_t fftSize = nextPow2((size_t)std::max(1.0, fs / cfg.resolutionHz));
        fftSize = std::clamp<size_t>(fftSize, 256, 65536);
        while (fftSize > 256 && fftSize * 8 > len) { fftSize >>= 1; }
        if (len < fftSize * 2) { return out; }

        int impulseSegments = 0;
        std::vector<float> psd = cfg.rejectImpulses ? welchPsdNoImpulses(x, len, fftSize, fs, impulseSegments) : welchPsd(x, len, fftSize);
        double binHz = fs / (double)fftSize;

        // Noise floor: 25th percentile of blocks of bins, linearly interpolated.
        // A low percentile over wide blocks keeps busy regions from lifting the floor.
        size_t block = std::max<size_t>(32, fftSize / 32);
        size_t nblocks = (fftSize + block - 1) / block;
        std::vector<float> blockFloor(nblocks);
        for (size_t b = 0; b < nblocks; b++) {
            size_t s = b * block;
            size_t e = std::min(fftSize, s + block);
            blockFloor[b] = percentile(std::vector<float>(psd.begin() + s, psd.begin() + e), 0.25);
        }
        // Don't let a fully occupied block (e.g. a wide FM station) define the floor:
        // limit each block to 6 dB above the quietest of its neighbours.
        std::vector<float> fl = blockFloor;
        for (size_t b = 0; b < nblocks; b++) {
            float m = blockFloor[b];
            for (int d = -2; d <= 2; d++) {
                long nb = (long)b + d;
                if (nb >= 0 && nb < (long)nblocks) { m = std::min(m, blockFloor[nb]); }
            }
            fl[b] = std::min(blockFloor[b], m * 4.0f);
        }
        std::vector<float> floorv(fftSize);
        for (size_t i = 0; i < fftSize; i++) {
            double pos = ((double)i - block / 2.0) / (double)block;
            long b0 = (long)std::floor(pos);
            double fr = pos - b0;
            long b1 = b0 + 1;
            b0 = std::clamp<long>(b0, 0, (long)nblocks - 1);
            b1 = std::clamp<long>(b1, 0, (long)nblocks - 1);
            floorv[i] = (float)(fl[b0] * (1.0 - fr) + fl[b1] * fr);
        }

        float thr = std::pow(10.0f, cfg.thresholdDb / 10.0f);
        float edgeThr = 2.0f; // +3 dB: how far a detection extends
        size_t guard = fftSize / 25; // skip the roll-off at the band edges
        size_t gapBins = (size_t)std::ceil(cfg.mergeGapHz / binHz);

        struct Region { size_t s, e; };
        std::vector<Region> regions;
        for (size_t i = guard; i < fftSize - guard; i++) {
            if (psd[i] <= floorv[i] * thr) { continue; }
            size_t s = i, e = i;
            while (s > guard && psd[s - 1] > floorv[s - 1] * edgeThr) { s--; }
            while (e + 1 < fftSize - guard && psd[e + 1] > floorv[e + 1] * edgeThr) { e++; }
            if (!regions.empty() && s <= regions.back().e + gapBins) {
                regions.back().e = std::max(regions.back().e, e);
            }
            else {
                regions.push_back({ s, e });
            }
            i = e;
        }

        size_t dcBin = fftSize / 2;
        for (const auto& r : regions) {
            size_t width = r.e - r.s + 1;
            // Ignore the receiver's own DC spike
            if (width <= 3 && r.s <= dcBin + 1 && r.e + 1 >= dcBin) { continue; }

            double sumP = 0.0, sumF = 0.0, sumW = 0.0, wIdx = 0.0;
            float peak = 0.0f;
            for (size_t i = r.s; i <= r.e; i++) {
                sumP += psd[i];
                sumF += floorv[i];
                double excess = std::max(0.0, (double)psd[i] - floorv[i]);
                sumW += excess;
                wIdx += excess * (double)i;
                peak = std::max(peak, psd[i] / floorv[i]);
            }
            // Occupied bandwidth: the span holding 99% of the power above the floor.
            // The +3 dB extent alone overstates strong signals with gentle skirts.
            size_t lo = r.s, hi = r.e;
            if (sumW > 0) {
                double acc = 0.0;
                for (size_t i = r.s; i <= r.e; i++) {
                    acc += std::max(0.0, (double)psd[i] - floorv[i]);
                    if (acc >= 0.005 * sumW) { lo = i; break; }
                }
                acc = 0.0;
                for (size_t i = r.e + 1; i-- > r.s;) {
                    acc += std::max(0.0, (double)psd[i] - floorv[i]);
                    if (acc >= 0.005 * sumW) { hi = i; break; }
                }
                if (hi < lo) { hi = lo; }
            }

            Detection d;
            double centreBin = sumW > 0 ? wIdx / sumW : (r.s + r.e) / 2.0;
            d.offsetHz = (centreBin - (double)dcBin) * binHz;
            d.bandwidthHz = (double)(hi - lo + 1) * binHz;
            d.snrDb = toDb((float)(sumP / sumF));
            d.peakDb = toDb(peak);
            if (d.bandwidthHz < cfg.minBandwidthHz) { continue; }
            out.push_back(d);
        }
        return out;
    }
}
