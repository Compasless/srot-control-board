#include <cassert>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>
#include "comms/params.h"
#include "comms/mavlink_bridge.h"

Params g_params{};
static int saves = 0;
static std::vector<std::string> notices;
namespace params { void requestSaveAll() { ++saves; } }
namespace ui_log { void set(const char*) {} }
namespace mav_stream {
void queueStatusText(uint8_t, const char* text) { notices.emplace_back(text); }
}
#include "control/motor_tune.cpp"

#ifdef SROT_TEST_GEOMETRIC_DEFAULT
static_assert(SROT_ENABLE_GEOMETRIC_FRAMES == 1, "Production geometry selector must be enabled");
#endif

int main() {
    g_params.mot_spin_min = .8f;
    g_params.mot_spin_arm = .5f;
    g_params.mot_thst_expo = 1;
    g_params.rpm_max = 4000;
    g_params.rpm_kp = .6f;
    g_params.rpm_ki = .02f;
    g_params.rpm_idle = 0;
    assert(mixer::dutyToDshot(0) == 1048);
    assert(mixer::dutyToDshot(.3f) == 1348);
    assert(mixer::dutyToDshot(-.3f) == 347);
    assert(mixer::dutyToDshot(NAN) == 1048);
    bool armed = true;
    int am = 0;
    float mtthr = .3f;
    int16_t dshot[NUM_THRUSTERS]{};
#include "motor_tune_output.inc"
    assert(dshot[0] == 1348); // Actual flight caller bypasses the .8 floor and expo.
    assert(mixer::oneToDshot(.3f, 1) != dshot[0]);
    armed = false; dshot[0] = 0;
#include "motor_tune_output.inc"
    assert(dshot[0] == 0);

#if SROT_ENABLE_GEOMETRIC_FRAMES
    mixer::selectFrame(frames::CLASS_ARATI7);
    const int expected_motors = 7;
#else
    const int expected_motors = 8;
#endif
    host_millis = 100;
    motor_tune::start();
    assert(motor_tune::s_motor_count == expected_motors);
    int16_t rpm[NUM_THRUSTERS]{};
    uint32_t rpm_stamps[NUM_THRUSTERS]{};
    int steps = 0;
    while (motor_tune::s_motor >= 0) {
        assert(++steps < 100000);
        const int motor = motor_tune::s_motor;
        assert(motor < expected_motors);
        switch (motor_tune::s_phase) {
            case motor_tune::P_SPINUP:
                rpm[motor] = motor_tune::s_out >= .05f ? 300 : 0;
                break;
            case motor_tune::P_FF:
                rpm[motor] = static_cast<int16_t>(lroundf(motor_tune::s_out * 4000));
                break;
            case motor_tune::P_PI:
                // One real oscillation record; every other motor has no limit cycle.
                rpm[motor] = static_cast<int16_t>(lroundf(motor_tune::s_pi_target)) +
                    (motor == 0 ? ((host_millis / 250) % 2 ? 200 : -200) : 0);
                break;
        }
        float duty = 0;
        rpm_stamps[motor] = host_millis;
        motor_tune::update(rpm, rpm_stamps, .002f, host_millis, am, duty);
        host_millis += 2;
    }
    assert(motor_tune::s_spin_n == expected_motors);
    assert(motor_tune::s_ff_n_motors == expected_motors && motor_tune::s_pi_n == 1);
    assert(g_params.mot_spin_min >= .049f && g_params.mot_spin_min <= .056f);
    assert(fabsf(g_params.rpm_ff_a - .00025f) < 1e-7f);
    const float expected_kp = .33f * 4 * .12f / (PI * (200.f / 4000));
    assert(fabsf(g_params.rpm_kp - expected_kp) < 1e-5f);
    assert(fabsf(g_params.rpm_ki - .0005f) < 1e-8f);
    assert(g_params.rpm_idle == 0 && saves == 1);
    assert(notices.back().find("PI 1") != std::string::npos);
    assert(std::string(motor_tune::failureReason()).find("partial") != std::string::npos);

    const auto retained = g_params;
    motor_tune::start();
    motor_tune::s_motor = expected_motors - 1;
    motor_tune::s_phase = motor_tune::P_PI;
    motor_tune::s_t0 = host_millis - motor_tune::PI_TIMEOUT - 1;
    motor_tune::s_period_n = 0;
    rpm_stamps[expected_motors-1] = host_millis;
    motor_tune::update(rpm, rpm_stamps, .002f, host_millis, am, mtthr);
    assert(motor_tune::s_motor < 0 && saves == 1);
    assert(g_params.mot_spin_min == retained.mot_spin_min &&
           g_params.rpm_kp == retained.rpm_kp && g_params.rpm_ki == retained.rpm_ki);
    motor_tune::start(); motor_tune::abort();
    assert(!motor_tune::update(rpm, rpm_stamps, .002f, host_millis, am, mtthr));
    assert(am == -1 && mtthr == 0 && saves == 1);
    motor_tune::start();
    rpm_stamps[0] = host_millis - motor_tune::RPM_MAX_AGE_MS - 1;
    assert(!motor_tune::update(rpm, rpm_stamps, .002f, host_millis, am, mtthr));
    assert(am == -1 && mtthr == 0 && saves == 1 && motor_tune::failureReason());
    assert(g_params.mot_spin_min == retained.mot_spin_min);
    // A motor whose RPM reads ten times too low must not set everyone's feed-forward.
    motor_tune::start();
    motor_tune::s_phase = motor_tune::P_FF;
    motor_tune::s_t0 = host_millis;
    while (motor_tune::s_phase == motor_tune::P_FF) {
        rpm[0] = static_cast<int16_t>(lroundf(motor_tune::s_out * 400)) + 201;
        rpm_stamps[0] = host_millis;
        motor_tune::update(rpm, rpm_stamps, .002f, host_millis, am, mtthr);
        host_millis += 2;
    }
    assert(motor_tune::s_ff_n == 3 && motor_tune::s_ff_n_motors == 0);
    motor_tune::abort();
    puts("motor tune: raw duty, held break-away, valid-result averages, Pico Ki units, frame count and abort PASS");
}
