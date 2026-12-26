// One coherent hold record (srot #227): exact fields, honest evidence, never torn.
#include "control/hold_record.h"
#include <cassert>
#include <cstdio>
#include <thread>

using hold_record::Evidence;
using hold_record::Snapshot;

int main() {
    setvbuf(stdout, nullptr, _IONBF, 0);
    {   // every integer and the capture time come back exactly
        Snapshot s;
        s.kind = 2; s.state = 1; s.loss = 4; s.holding = true;
        s.invocation = 7; s.anchor = 123456; s.reacquisitions = 3; s.sigma_m = .021f;
        s.capture_us = 3600000000123ull;                       // an hour of board time
        float d[hold_record::FIELDS];
        hold_record::pack(s, s.capture_us + 80000, 0xABCDEF, d);
        assert(d[0] == 1 && d[1] == float(0xABCDEF) && d[2] == 7 && d[3] == 123456 && d[4] == 3);
        assert(d[5] == 2 && d[6] == 1 && d[7] == 4);
        assert(hold_record::captureFrom(d) == s.capture_us);
        assert(d[9] > .0799f && d[9] < .0801f);
        assert(d[10] == float(uint8_t(Evidence::OBSERVED)));
    }
    {   // what vouches for the point
        Snapshot s;
        s.kind = 2; s.holding = true; s.capture_us = 1000000;
        assert(hold_record::evidence(s, 1000000 + fused_distance::Leg::settle_age_us) == Evidence::OBSERVED);
        assert(hold_record::evidence(s, 1000001 + fused_distance::Leg::settle_age_us) == Evidence::PREDICTED);
        s.holding = false;                                     // NO_FLOW or the pilot's
        assert(hold_record::evidence(s, 1000000 + 1000) == Evidence::UNAVAILABLE);
        s.holding = true; s.kind = 0;                          // the exit record
        assert(hold_record::evidence(s, 1000000 + 1000) == Evidence::UNAVAILABLE);
        s.kind = 2; s.capture_us = 0;                          // no capture yet
        assert(hold_record::evidence(s, 1000000) == Evidence::UNAVAILABLE);
        float d[hold_record::FIELDS];
        hold_record::pack(s, 1000000, 1, d);
        assert(d[9] == -1.0f && hold_record::captureFrom(d) == 0);
    }
    {   // a reader never sees half of one step
        hold_record::Published pub;
        Snapshot probe;
        assert(!pub.read(probe));                              // nothing written yet
        std::atomic<bool> stop{false};
        long torn = 0, reads = 0;
        std::thread reader([&] {
            Snapshot r;
            while (!stop.load()) {
                if (!pub.read(r)) continue;
                ++reads;
                if (r.anchor != r.invocation || r.reacquisitions != r.anchor ||
                    r.capture_us != uint64_t(r.anchor) * 1000) ++torn;
            }
        });
        for (uint32_t i = 1; i <= 2000000; ++i) {
            Snapshot w;
            w.kind = 1; w.invocation = w.anchor = w.reacquisitions = i;
            w.capture_us = uint64_t(i) * 1000;
            pub.write(w);
        }
        stop = true;
        reader.join();
        printf("seqlock: %ld reads, %ld torn\n", reads, torn);
        assert(reads > 0 && torn == 0);
    }
    puts("hold record: exact fields, evidence, untorn snapshots PASS");
    return 0;
}
