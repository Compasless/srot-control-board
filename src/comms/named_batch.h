#pragma once
#include <stdint.h>

namespace mav_stream {

// Static names only. Preserve the acquisition stamp across the UART drain.
// A later snapshot replaces any unsent tail. Never delay reliable replies.
struct NamedBatch {
    struct Field { const char* name; float value; };
    Field fields[80];
    unsigned size = 0, cursor = 0;
    uint32_t stamp = 0;
    unsigned dropped = 0;      // since boot: values that never fitted on the link

    void begin(uint32_t now) { dropped += size-cursor; stamp = now; size = cursor = 0; }
    void add(const char* name, float value) {
        if (size < sizeof(fields)/sizeof(fields[0])) fields[size++] = {name, value};
    }

    // `quiet` says whether the link has room for one more: mav_stream.cpp, linkQuiet().
    template<class Quiet, class Send>
    void drain(uint32_t now, Quiet quiet, Send send) {
        if (now-stamp >= 400) { dropped += size-cursor; cursor = size; return; }
        while (cursor < size && quiet()) {
            const auto& f = fields[cursor++];
            send(stamp, f.name, f.value);
        }
    }
};

} // namespace mav_stream
