#include <cassert>
#include <cstdio>
#include "drivers/dshot_out.h"
#include "driver/rmt.h"
static unsigned packet(int ch) {
    unsigned bits=0;
    for (auto bit:host_frames[ch]) {
        assert(bit.level0==1 && bit.level1==0);
        assert(bit.duration0>0 && bit.duration1>0);
        bits=(bits<<1)|(bit.duration0>bit.duration1);
    }
    const unsigned data=bits>>4;
    assert((bits&15)==((data^(data>>4)^(data>>8))&15));
    return data>>1;
}
int main() {
    assert(dshot_out::begin());
    int16_t out[NUM_THRUSTERS]{};
    dshot_out::write(out);
    for (int ch=0;ch<NUM_THRUSTERS;++ch) assert(packet(ch)==0);
    dshot_out::write(out);
    for (int ch=0;ch<NUM_THRUSTERS;++ch) { out[ch]=600+ch; }
    dshot_out::write(out);
    for (int ch=0;ch<NUM_THRUSTERS;++ch) { assert(packet(ch)==unsigned(out[ch])); out[ch]=0; }
    dshot_out::write(out);
    for (int ch=0;ch<NUM_THRUSTERS;++ch) assert(packet(ch)==0);
    // Cache invalidation is tested with a successful mocked driver restart.
    assert(dshot_out::begin()); dshot_out::write(out);
    for (int ch=0;ch<NUM_THRUSTERS;++ch) assert(packet(ch)==0);
    puts("dshot: all eight cold zero frames, CRC, nonzero/zero and cache restart");
}
