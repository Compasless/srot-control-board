// Actual driver with explicitly modeled SDK readiness and submission outcomes.
#include <cassert>
#include <cstdio>
#include "drivers/dshot_out.cpp"

static void resetCounters() { host_rmt_polls=host_rmt_submitted=host_rmt_attempted=0; }
static unsigned packet(int channel) {
    unsigned bits=0;
    for (const auto& item : host_rmt_frames[channel]) {
        assert(item.level0==1 && item.level1==0);
        assert(item.duration0+item.duration1==533);
        bits=(bits<<1)|(item.duration0==400 ? 1u : 0u);
    }
    return bits;
}

int main() {
    int16_t command[NUM_THRUSTERS];
    for (auto& value : command) value=600;
    assert(dshot_out::begin());
    assert(dshot_out::write(command));
    assert(host_rmt_submitted==8 && host_rmt_polls==8);

    // Readiness is tested for the entire batch, before any new armed submission.
    resetCounters(); host_rmt_busy[3]=true;
    assert(!dshot_out::write(command));
    assert(host_rmt_polls==4 && host_rmt_submitted==0 && host_rmt_attempted==0);

    // Once ready, a stop retry is a real zero packet on every channel.
    resetCounters(); host_rmt_busy[3]=false;
    for (auto& value : command) value=0;
    assert(dshot_out::write(command));
    assert(host_rmt_submitted==8);
    for (int i=0;i<NUM_THRUSTERS;++i) assert(packet(i)==0);

    // A submission error is reported, not treated as accepted output. Earlier
    // channels can already have been submitted: this API is not an atomic bus.
    resetCounters(); host_rmt_write_error=4;
    for (auto& value : command) value=700;
    assert(!dshot_out::write(command));
    assert(host_rmt_attempted==5 && host_rmt_submitted==4);
    resetCounters(); host_rmt_write_error=-1;
    for (auto& value : command) value=0;
    assert(dshot_out::write(command));
    for (int i=0;i<NUM_THRUSTERS;++i) assert(packet(i)==0);

    resetCounters(); host_rmt_config_error=2;
    assert(!dshot_out::begin());
    assert(!dshot_out::write(command));
    assert(host_rmt_submitted==0 && host_rmt_polls==0);
    puts("RMT all-channel readiness, busy refusal, zero retry, partial SDK failure, init failure: PASS");
}
