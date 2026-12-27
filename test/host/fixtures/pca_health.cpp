// The payload-servo extender's health from its 1 Hz probe (issue #55, the healthy() part).
// The verdict is drivers/pca9685_health.h, the real header; the probe itself is an ACK on
// Wire1 in the UI task and is covered on the bench.
#include <cstdio>
#include "drivers/pca9685_health.h"

using namespace pca9685_health;

int main() {
    int failures = 0;
    auto check = [&](bool ok, const char* what) {
        if (!ok) { std::printf("  %s\n", what); ++failures; }
    };
    Link link;
    check(link.healthy, "a fresh link is healthy (the outputs run as before)");
    note(link, false); note(link, false);
    check(link.healthy, "two lost probes do not condemn the chip");
    note(link, false);
    check(!link.healthy, "three lost probes in a row make it unhealthy: a chip unplugged after begin() is seen");
    note(link, true);
    check(link.healthy && link.nacks == 0, "one answer brings it back and clears the count");
    note(link, false); note(link, true); note(link, false); note(link, false);
    check(link.healthy, "an answer in between resets the count: NACKs must be consecutive");
    for (int i = 0; i < 1000; ++i) note(link, false);
    check(!link.healthy && link.nacks == 255, "a long outage saturates the count without wrapping");
    if (failures) { std::printf("pca_health: FAIL\n"); return 1; }
    std::printf("pca_health: PASS\n");
    return 0;
}
