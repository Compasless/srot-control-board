#include <cassert>
#include <cstdio>
#include <cstring>
#include "drivers/pid_ring.h"

int main() {
    pid_log::Ring<64> ring;
    control_trace::Slot sample{}, wire{};
    unsigned wireCount = 0;
    control_trace::Controllers c{};
    c.angle[0] = 0.5f;
    c.output[2] = -0.25f;
    const int16_t demand[8] = {1048,1050,0,0,0,0,1300,2000};
    auto push = [&](unsigned n) {
        sample.capture(4294967290ULL + n*2000ULL, demand,127,c,1.25f,.5f,1,2,3,4,5,6,7);
        if (wire.publishDue(sample)) {
            ++wireCount;
            assert(wire.stamp == sample.stamp);
            assert(memcmp(wire.data, sample.data, sizeof(wire.data)) == 0);
        }
        ring.push(&sample);
    };
    FILE* f = fopen("pid.bin", "wb");
    assert(f);
    auto write = [&](const void* bytes, size_t size) {return fwrite(bytes,1,size,f);};
    assert(pid_log::header(write));
    // 60 seconds at 500 Hz, consumer checks every 10 ms.
    for (unsigned i=0; i<30000; ++i) {
        push(i);
        if (i%5==4) assert(ring.writeBatch(write,false));
    }
    while (ring.pending()) assert(ring.writeBatch(write,true));
    assert(ring.drops()==0 && wireCount==1200);
    // Block the consumer for longer than capacity. Never overwrite unread data.
    for (unsigned i=30000; i<30068; ++i) push(i);
    assert(ring.drops()==4 && ring.pending()==64);
    while (ring.pending()) assert(ring.writeBatch(write,true));
    ring.push(nullptr); // output publication missed
    push(30069);
    assert(ring.writeBatch(write,true));
    ring.push(nullptr);
    ring.finish(); // retain the final loss even if recording stops here
    assert(ring.writeBatch(write,true));
    fclose(f);
    assert(ring.drops()==6 && !ring.pending());
    push(30071);
    auto shortWrite=[](const void*,size_t n){return n-1;};
    assert(!pid_log::header(shortWrite));
    assert(!ring.writeBatch(shortWrite,true) && ring.pending()==1);
}
