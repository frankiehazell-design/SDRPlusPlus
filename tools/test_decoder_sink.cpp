// Standalone regression test. Build with C++17, core/src includes and VOLK.
#include <dsp/sink.h>
#include <iostream>

class DecoderSink final : public dsp::Sink<float> {
public:
    int run() override { return -1; }
    bool onlyReads(dsp::stream<float>* input) const {
        return inputs.size() == 1 && inputs.front() == input && _in == input;
    }
};

int main() {
    dsp::stream<float> first, second;
    DecoderSink sink;
    // Decoders keep their sink while their VFO and output stream are replaced.
    // Keep both streams alive here so the failure is deterministic even without ASan.
    for (int i = 0; i < 32; ++i) {
        auto* input = i % 2 ? &first : &second;
        sink.init(input);
        if (!sink.onlyReads(input)) {
            std::cerr << "Stale stream registration after decoder switch " << i << '\n';
            return 1;
        }
        sink.start();
        sink.stop();
    }
    std::cout << "Decoder sink reconnection passed\n";
}
