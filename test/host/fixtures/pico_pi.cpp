#include "Arduino.h"
#include "thruster_link_proto.h"

static uint32_t test_us = 100000;
static uint64_t time_us_64() { return test_us; }
static const unsigned THR_POLE_PAIRS=1;
#define micros() test_us
static const uint32_t OUT_PERIOD_US = TL_OUT_PERIOD_US, RPM_FEEDBACK_TIMEOUT_US = 50000;
static float g_rpm_kp=.6f, g_rpm_ki=.02f, g_rpm_ff_a=.00025f, g_rpm_max=4000;
static float g_rpm_filt=1, g_rpm_slew=0, g_rpm_spin_min=0, g_rpm_min_target=30, g_rpm_idle=0;
static uint8_t g_rpm_loop=1;
static float s_integ[8]{}, s_prev_lvl[8]{}, s_filt_rpm[8]{};
static uint32_t s_rpm_sample_us[8]{}, s_rpm_interval_us[8]{}, s_last_tlm_ms[8]{}, s_nospin_ms[8]{};
static bool s_rpm_new[8]{};
static bool s_rpm_known[8]{};
static uint16_t s_raw_magnitude[8]{}, s_raw_sequence[8]{};
static uint64_t s_raw_stamp_us[8]{};
static uint16_t s_tc_erpm[8]{}, s_tc_edt[8]{}, s_tc_crc[8]{}, s_tc_none[8]{};
static int s_prev_dir[8]{};
static int16_t signedRpm(int, int, uint32_t value) { return (int16_t)value; }
enum class BidirDshotTelemetryType { ERPM, VOLTAGE, CURRENT, TEMPERATURE, STATUS,
    STRESS, DEBUG_FRAME_1, DEBUG_FRAME_2, CHECKSUM_ERROR, NO_PACKET };
#include "pico_level_raw.inc"
#include "pico_pi.inc"

static uint8_t packet(BidirDshotTelemetryType type, int16_t measurement) {
    int i=0;
    uint32_t tval=(uint16_t)measurement, now=test_us/1000;
    uint8_t status[8]{};
    switch (type) {
#include "pico_pi_observe.inc"
    return status[0];
}

static float output(int16_t target, bool armed=true, bool rpm_mode=true, bool beeping=false) {
    const uint8_t active_mask = 0xff;
    const bool starting = false;
    int16_t cmd[8] = {target};
#include "pico_pi_output.inc"
    assert(rv[0] >= -1 && rv[0] <= 2047);
    return s_prev_lvl[0];
}

static bool warning() {
    int i=0;
    bool armed=true, rpm_mode=true;
    uint8_t status[8]{};
#include "pico_pi_warning.inc"
    return status[0] & TL_ST_WARNING;
}

static void reset() {
    test_us=100000;
    g_rpm_kp=.6f; g_rpm_ki=.02f; g_rpm_ff_a=.00025f; g_rpm_max=4000;
    g_rpm_filt=1; g_rpm_slew=0; g_rpm_spin_min=0; g_rpm_loop=1;
    for (int i=0;i<8;++i) {
        s_integ[i]=s_prev_lvl[i]=s_filt_rpm[i]=0;
        s_rpm_sample_us[i]=s_rpm_interval_us[i]=0;
        s_rpm_new[i]=false;
        s_rpm_known[i]=true;
    }
}

int main() {
    reset();
    assert(warning());
    assert(packet(BidirDshotTelemetryType::ERPM,1000) & TL_ST_RPM_VALID);
    assert(!warning());
    output(2000);
    assert(s_integ[0]==0); // the first sample establishes the interval
    test_us+=5000;
    packet(BidirDshotTelemetryType::ERPM,1000);
    output(2000);
    assert(fabsf(s_integ[0]-.05f)<1e-6f); // ten 500 us periods, one new sample
    for (int i=0;i<20;++i) { test_us+=500; output(2000); }
    assert(fabsf(s_integ[0]-.05f)<1e-6f);
    const uint32_t measured=s_rpm_sample_us[0];
    const uint16_t sequence=s_raw_sequence[0];
    packet(BidirDshotTelemetryType::VOLTAGE,0);
    packet(BidirDshotTelemetryType::CHECKSUM_ERROR,0);
    packet(BidirDshotTelemetryType::NO_PACKET,0);
    assert(s_tc_erpm[0]==2 && s_tc_edt[0]==1 && s_tc_crc[0]==1 && s_tc_none[0]==1);
    output(2000);
    assert(s_rpm_sample_us[0]==measured && !s_rpm_new[0]);
    assert(s_raw_sequence[0]==sequence && s_raw_stamp_us[0]==measured);
    test_us=measured+RPM_FEEDBACK_TIMEOUT_US;
    assert(warning());
    assert(fabsf(output(2000)-.5f)<1e-6f && s_integ[0]==0);
    packet(BidirDshotTelemetryType::ERPM,800);
    output(2000);
    assert(!warning() && s_integ[0]==0 && s_filt_rpm[0]==800);

    // Unreachable forward/reverse requests cannot wind up and delay a lower target.
    for (int sign : {1,-1}) {
        reset(); g_rpm_ff_a=.0005f;
        for (int tick=0;tick<4000;++tick) {
            test_us+=500;
            packet(BidirDshotTelemetryType::ERPM,0);
            output(sign*4000);
            assert(s_integ[0]==0 && fabsf(s_prev_lvl[0])==1);
        }
        assert(fabsf(output(sign*1000))<.8f);
    }
    // Slew-limited integration grows only as far as the delivered output permits.
    reset(); g_rpm_kp=0; g_rpm_ki=.1f; g_rpm_slew=.01f;
    for (int tick=0;tick<80;++tick) {
        const float previous=s_prev_lvl[0];
        test_us+=500; packet(BidirDshotTelemetryType::ERPM,0); output(2000);
        assert(s_prev_lvl[0]-previous <= .010001f);
        assert(s_integ[0] <= fmaxf(0,s_prev_lvl[0]-.5f)+1e-6f);
    }
    assert(s_integ[0]>0); // partial integration can advance along the slew boundary
    reset(); g_rpm_kp=0; g_rpm_ff_a=.00001f; g_rpm_spin_min=.15f;
    packet(BidirDshotTelemetryType::ERPM,2000); output(1000);
    test_us+=500; packet(BidirDshotTelemetryType::ERPM,2000); output(1000);
    assert(s_integ[0]==0 && s_prev_lvl[0]==.15f);

    reset(); g_rpm_ff_a=.0005f; g_rpm_kp=0; s_integ[0]=.7f;
    packet(BidirDshotTelemetryType::ERPM,2400); output(2000);
    test_us+=500; packet(BidirDshotTelemetryType::ERPM,2400); output(2000);
    assert(s_integ[0]<.7f); // error that releases a rail can unwind
    output(2000,false); assert(s_integ[0]==0 && s_prev_lvl[0]==0);
    s_integ[0]=.3f; output(1000,true,false); assert(s_integ[0]==0);
    s_integ[0]=.3f; output(0); assert(s_integ[0]==0 && s_prev_lvl[0]==0);
    s_integ[0]=.3f; output(1000,false,true,true); assert(s_integ[0]==0);
    reset(); g_rpm_loop=0; s_integ[0]=.3f;
    assert(fabsf(output(1000)-.25f)<1e-6f && s_integ[0]==0);
    reset(); packet(BidirDshotTelemetryType::ERPM,1000);
    s_rpm_known[0]=false; s_integ[0]=.3f;
    assert(fabsf(output(1000)-.25f)<1e-6f && s_integ[0]==0 && warning());

    reset(); test_us=UINT32_MAX-200;
    packet(BidirDshotTelemetryType::ERPM,1000); output(2000);
    test_us+=500; packet(BidirDshotTelemetryType::ERPM,1000); output(2000);
    assert(s_rpm_interval_us[0]==500 && fabsf(s_integ[0]-.005f)<1e-6f);
    s_raw_sequence[0]=65535;
    test_us+=500; packet(BidirDshotTelemetryType::ERPM,1000);
    assert(s_raw_sequence[0]==0);
    puts("Pico PI: sample ownership, gap/reset, gain units, rails/slew/floor, unwind and rollover PASS");
}
