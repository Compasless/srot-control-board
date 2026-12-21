// The newest accepted camera sample reaches control whatever telemetry does (srot #226).
#include "comms/velocity_delivery.h"
#include <cassert>
#include <cstdint>
#include <cstdio>

struct Sample { uint64_t capture_us; float vx; };

int main() {
    setvbuf(stdout, nullptr, _IONBF, 0);
    velocity_delivery::Mailbox<Sample> box;
    Sample control{0, 0};
    auto store = [&](const Sample& s) { control = s; };
    // 7.5 Hz camera for 4 s; the task passes every 10 ms. From 1 s to 3 s a
    // parameter download is active: the old code skipped delivery there.
    // Every 7th pass the control lock is busy for that pass.
    uint64_t worst_lag_us = 0, last_capture = 0;
    for (uint64_t t = 0; t < 4000000; t += 10000) {
        if (t % 133000 < 10000) {                      // a new accepted sample
            box.offer({t, float(t) * 1e-6f});
            last_capture = t;
        }
        const bool lock_ok = (t / 10000) % 7 != 3;
        box.deliver(lock_ok, store);                   // runs during the download too
        if (control.capture_us != last_capture && !box.pending()) assert(false);
        if (last_capture > control.capture_us) {
            const uint64_t lag = t - last_capture;
            if (lag > worst_lag_us) worst_lag_us = lag;
        }
        assert(control.capture_us <= last_capture);    // never a sample from the future
    }
    printf("delivered %u, replaced %u, worst delivery lag %.0f ms\n",
           box.delivered(), box.replaced(), worst_lag_us * 1e-3);
    assert(worst_lag_us <= 10000);                     // one busy pass at most
    assert(box.delivered() >= 29 && box.replaced() == 0);
    // A lock busy across two offers keeps the newest and counts the one it replaced.
    box.offer({5000000, 1});
    assert(!box.deliver(false, store));
    box.offer({5133000, 2});
    assert(box.deliver(true, store) && control.capture_us == 5133000 && box.replaced() == 1);
    assert(!box.deliver(true, store));                 // nothing new: nothing re-delivered
    puts("velocity delivery: every pass, newest only, counted PASS");
    return 0;
}
