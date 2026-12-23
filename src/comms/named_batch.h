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

    template<class Room, class Send>
    void drain(uint32_t now, Room room, Send send, unsigned most = 4) {
        if (now-stamp >= 400) { dropped += size-cursor; cursor = size; return; }
        // At 115200 baud about 115 bytes drain per 10 ms task cycle: four fields, or `most`
        // when they go packed.
        for (unsigned i=0; i<most && cursor<size && room() >= 512+30; ++i) {
            const auto& f = fields[cursor++];
            send(stamp, f.name, f.value);
        }
    }
};

} // namespace mav_stream
