#include "Arduino.h"
static uint32_t test_us=100000;
#define micros() test_us
static const unsigned TL_NUM_THRUSTERS=8, THR_POLE_PAIRS=7;
static const uint32_t RPM_FEEDBACK_TIMEOUT_US=50000;
static uint32_t s_rpm_sample_us[8]{};
#include "rpm_direction.inc"

static int16_t sample(int direction, unsigned magnitude) {
    test_us+=500;
    const auto value=signedRpm(0,direction,magnitude*THR_POLE_PAIRS);
    s_rpm_sample_us[0]=test_us;
    return value;
}

int main() {
    assert(sample(1,800)==800 && !s_rpm_known[0]);
    assert(sample(1,0)==0 && s_rpm_known[0]);
    assert(sample(1,800)==800 && s_rpm_known[0]);
    setRpmDirection(0,-1);
    assert(!s_rpm_known[0] && s_rpm_reversing[0]); // invalidates before any further eRPM/EDT
    for (int n=0;n<10000;++n) {
        assert(sample(-1,800)==800);
        assert(!s_rpm_known[0] && s_rpm_reversing[0]);
    }
    assert(sample(-1,59)==-59 && s_rpm_known[0] && !s_rpm_reversing[0]);
    assert(sample(-1,800)==-800);
    assert(sample(1,800)==800 && !s_rpm_known[0] && s_rpm_reversing[0]);
    assert(sample(1,0)==0 && s_rpm_known[0]);
    // Loss/EDT-only gaps cannot preserve a previously inferred direction.
    test_us+=RPM_FEEDBACK_TIMEOUT_US;
    assert(sample(1,800)==800 && !s_rpm_known[0]);
    assert(sample(1,0)==0 && s_rpm_known[0]);
    // Let go, it coasts on the way it went; on again the same way nothing was lost.
    assert(sample(0,400)==400 && s_rpm_known[0] && !s_rpm_reversing[0]);
    assert(sample(1,700)==700 && s_rpm_known[0]);
    assert(sample(-1,0)==0 && sample(-1,800)==-800 && s_rpm_known[0]);
    assert(sample(0,600)==-600 && s_rpm_known[0]);
    assert(sample(-1,600)==-600 && s_rpm_known[0]);
    // Let go and then sent the other way: nobody knows until it was slow.
    assert(sample(0,600)==-600 && sample(1,600)==600 && !s_rpm_known[0] && s_rpm_reversing[0]);
    assert(sample(0,600)==600 && !s_rpm_known[0]);          // and letting go does not make it known
    assert(sample(1,0)==0 && s_rpm_known[0]);
    // Let go until it stands: the water may turn it either way.
    assert(sample(0,0)==0 && !s_rpm_known[0]);
    assert(sample(0,300)==300 && !s_rpm_known[0]);
    assert(sample(-1,800)==800 && !s_rpm_known[0]);
    assert(sample(-1,0)==0 && s_rpm_known[0]);
    // Returning to an earlier request does not reconstruct unobserved rotor motion.
    assert(sample(1,800)==800 && !s_rpm_known[0]);
    assert(sample(-1,800)==800 && !s_rpm_known[0]);
    assert(sample(-1,0)==0 && s_rpm_known[0]);
    test_us=UINT32_MAX-200;
    s_rpm_sample_us[0]=test_us;
    assert(sample(-1,800)==-800 && s_rpm_known[0]);
    s_rpm_sample_us[0]=0;
    assert(sample(-1,800)==800 && !s_rpm_known[0]);
    puts("RPM direction: inferred low-speed provenance, missed-zero reversals, gaps/coasting/reset and rollover PASS");
}
