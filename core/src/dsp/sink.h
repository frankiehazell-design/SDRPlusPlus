#pragma once
#include "block.h"

namespace dsp {
    template <class T>
    class Sink : public block {
    public:
        Sink() {}

        Sink(stream<T>* in) { init(in); }

        virtual ~Sink() {}

        virtual void init(stream<T>* in) {
            // Decoders reuse their sink after deleting and recreating a VFO.
            // Leaving the old stream registered makes stop() touch freed memory.
            // Stopping a running sink still reads the old stream, so callers must
            // stop the sink before the stream it reads from is deleted.
            if (_block_init) {
                assert(!running && "Stop the sink before replacing its input");
                setInput(in);
                return;
            }
            _in = in;
            registerInput(_in);
            _block_init = true;
        }

        virtual void setInput(stream<T>* in) {
            assert(_block_init);
            std::lock_guard<std::recursive_mutex> lck(ctrlMtx);
            tempStop();
            unregisterInput(_in);
            _in = in;
            registerInput(_in);
            tempStart();
        }

        virtual int run() = 0;

    protected:
        stream<T>* _in;
    };
}
