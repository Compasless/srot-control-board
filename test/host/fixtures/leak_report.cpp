// A leak sensor that is switched off says nothing: neither a named 0 nor an enabled bit.
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include "common/mavlink.h"

static struct { float leak_en; } g_params;
struct Snap { bool leak; };
static int sent;
static float value;
static void diagnostic(const char* name, float v) { assert(!strcmp(name, "LEAK")); ++sent; value = v; }

static void report(float enabled, bool wet) {
    g_params.leak_en = enabled;
    const Snap s{wet};
    sent = 0;
#include "leak_report.inc"
}

static bool enabledBit(float enabled) {
    g_params.leak_en = enabled;
    const Snap s{false};
#include "leak_bits.inc"
    assert(ext_present == MAV_SYS_STATUS_SENSOR_LEAK && ext_health == MAV_SYS_STATUS_SENSOR_LEAK);
    return ext_enabled != 0;
}

int main() {
    report(1, false); assert(sent == 1 && value == 0.0f);
    report(1, true);  assert(sent == 1 && value == 1.0f);
    report(0, false); assert(sent == 0);
    assert(enabledBit(1) && !enabledBit(0));
    puts("leak_report: dry and wet said while sensing, nothing said while off");
}
