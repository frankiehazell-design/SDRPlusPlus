#include "sigid.h"

namespace sigid {
    std::vector<Detection> detectSignals(const cf* x, size_t len, double fs, const DetectorConfig& cfg) {
        std::vector<Detection> out;
        size_t fftSize = nextPow2((size_t)std::max(1.0, fs / cfg.resolutionHz));
        fftSize = std::clamp<size_t>(fftSize, 256, 65536);
        while (fftSize > 256 && fftSize * 8 > len) { fftSize >>= 1; }
        if (len < fftSize * 2) { return out; }

        std::vector<float> psd = welchPsd(x, len, fftSize);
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
