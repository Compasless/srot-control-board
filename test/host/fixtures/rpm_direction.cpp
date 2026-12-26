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
    // Sent the other way it still turns as it did, however long that lasts, until it was slow.
    setRpmDirection(0,-1);
    assert(s_rpm_known[0] && s_rpm_reversing[0]);
    for (int n=0;n<10000;++n) assert(sample(-1,800)==800 && s_rpm_known[0] && s_rpm_reversing[0]);
    assert(sample(-1,59)==-59 && s_rpm_known[0] && !s_rpm_reversing[0]);
    assert(sample(-1,800)==-800);
    // The zero fell between two readings: it speeds up, so it has turned round.
    assert(sample(1,800)==-800 && sample(1,300)==-300 && sample(1,440)==-440 && s_rpm_reversing[0]);
    assert(sample(1,460)==460 && s_rpm_known[0] && !s_rpm_reversing[0]);
    // Called back before it had turned: it never did.
    assert(sample(-1,700)==700 && s_rpm_reversing[0] && sample(1,650)==650 && !s_rpm_reversing[0] && sample(1,900)==900);
    // Loss/EDT-only gaps cannot preserve a previously inferred direction.
    test_us+=RPM_FEEDBACK_TIMEOUT_US;
    assert(sample(1,800)==800 && !s_rpm_known[0]);
    assert(sample(-1,800)==800 && !s_rpm_known[0] && s_rpm_reversing[0]);   // unknown and sent round: nobody knows
    for (int n=0;n<1000;++n) assert(sample(-1,800)==800 && !s_rpm_known[0]);
    assert(sample(1,0)==0 && s_rpm_known[0]);
    // Let go, it coasts on the way it went; on again the same way nothing was lost.
    assert(sample(0,400)==400 && s_rpm_known[0] && !s_rpm_reversing[0]);
    assert(sample(1,700)==700 && s_rpm_known[0]);
    assert(sample(0,600)==600 && sample(-1,500)==500 && s_rpm_reversing[0] && sample(-1,20)==-20 && s_rpm_known[0]);
    assert(sample(0,600)==-600 && sample(-1,600)==-600 && s_rpm_known[0]);
    // Let go until it stands: the water may turn it either way.
    assert(sample(0,0)==0 && !s_rpm_known[0]);
    assert(sample(0,300)==300 && !s_rpm_known[0]);
    assert(sample(-1,800)==800 && !s_rpm_known[0]);
    assert(sample(-1,0)==0 && s_rpm_known[0]);
    test_us=UINT32_MAX-200;
    s_rpm_sample_us[0]=test_us;
    assert(sample(-1,800)==-800 && s_rpm_known[0]);
    s_rpm_sample_us[0]=0;
    assert(sample(-1,800)==800 && !s_rpm_known[0]);
    puts("RPM direction: low-speed provenance, reversals seen and missed, gaps/coasting/reset and rollover PASS");
}
