#include <cassert>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>
#include "comms/params.h"
#include "control/stunt.h"

Params g_params{};
SystemState g_state;
namespace mav_stream {
static std::vector<std::string> status;
static constexpr uint8_t MAV_SEVERITY_WARNING = 4;
void queueStatusText(uint8_t, const char* text) { status.emplace_back(text); }
}
using mav_stream::MAV_SEVERITY_WARNING;

static void standalone(bool depth_ok) {
    struct {
        float roll = 0, pitch = 0, gx = 0, gy = 0, gz = 0, sp_throttle = .5f;
        bool depth_ok;
        uint32_t manoeuvre_seq = 0;
    } in;
    in.depth_ok = depth_ok;
    in.manoeuvre_seq = g_state.control.manoeuvre.seq;
    float roll = 1, pitch = 1, yaw = 1, thr = 1, fwd = 1, lat = 1;
    const float dt = .01f;
#include "stunt_output.inc"
    assert(roll == 0 && pitch == 0 && yaw == 0 && thr == 0 && fwd == 0 && lat == 0);
}

static bool tick(StuntAxis axis, float rate) {
    float roll, pitch, yaw;
    host_millis += 10;
    return stunt::update(0, 0,
        axis == StuntAxis::ROLL ? rate : 0,
        axis == StuntAxis::PITCH ? rate : 0,
        axis == StuntAxis::YAW ? rate : 0,
        .01f, roll, pitch, yaw);
}

int main() {
    g_state.initMutexes();
    constexpr float rate = 1.5707963268f;
    for (StuntAxis axis : {StuntAxis::ROLL, StuntAxis::PITCH, StuntAxis::YAW}) {
        for (float sign : {-1.0f, 1.0f}) {
            stunt::start(axis, 360, sign * 90);
            for (int i = 0; i < 200; ++i)
                assert(tick(axis, (i % 2 ? -sign : sign) * rate));
            assert(stunt::progress() < .001f);

            // Keep the signed deficit when the hull first turns the wrong way.
            for (int i = 0; i < 100; ++i) assert(tick(axis, -sign * rate));
            assert(stunt::progress() == 0);
            for (int i = 0; i < 100; ++i) assert(tick(axis, sign * rate));
            assert(stunt::progress() < .001f);
            for (int i = 0; i < 200; ++i) assert(tick(axis, sign * rate));
            assert(fabsf(stunt::progress() - .5f) < .001f);
            for (int i = 0; i < 100; ++i) assert(tick(axis, -sign * rate));
            assert(fabsf(stunt::progress() - .25f) < .001f);

            int remaining = 0;
            while (tick(axis, sign * rate)) assert(++remaining < 305);
            assert(remaining >= 298 && stunt::progress() == 1);
            stunt::abort();
            stunt::start(axis, 360, sign * 90);
            assert(stunt::progress() == 0);
        }
    }
    float roll, pitch, yaw;
    for (uint32_t start : {0u, UINT32_MAX - 5000u}) {
        host_millis = start;
        stunt::start(StuntAxis::YAW, 360, 90);
        host_millis += 12999;
        assert(stunt::update(0, 0, 0, 0, 0, .01f, roll, pitch, yaw));
        ++host_millis;
        assert(!stunt::update(0, 0, 0, 0, 0, .01f, roll, pitch, yaw));
        assert(stunt::outcome() == MoveOutcome::TIMED_OUT && stunt::failureReason());
        assert(roll == 0 && pitch == 0 && yaw == 0 && stunt::progress() < 1);
        assert(!stunt::update(0, 0, 0, 0, 0, .01f, roll, pitch, yaw));
    }
    // The normal mode branch zeros this cycle even if the handoff lock is busy.
    g_state.control.mode = FlightMode::STUNT;
    g_state.mtx_control->fail_next = 1;
    standalone(true);
    assert(g_state.control.mode == FlightMode::STUNT && mav_stream::status.empty());
    g_state.control.manoeuvre.seq = 42;
    g_state.control.manoeuvre.pending = true;
    standalone(true);
    assert(g_state.control.manoeuvre.started);
    assert(g_state.control.manoeuvre.outcome == MoveOutcome::TIMED_OUT);
    assert(g_state.control.manoeuvre.reason == ManoeuvreReason::TIMEOUT);
    assert(g_state.control.mode == FlightMode::DEPTH_HOLD && mav_stream::status.size() == 1);
    g_state.control.mode = FlightMode::STUNT;
    standalone(false);
    assert(g_state.control.mode == FlightMode::STABILIZE);
    g_state.control.mode = FlightMode::SURFACE;
    standalone(true);
    assert(g_state.control.mode == FlightMode::SURFACE);
    stunt::start(StuntAxis::YAW, 360, 0);
    assert(!stunt::update(0, 0, 0, 0, 0, .01f, roll, pitch, yaw));
    assert(stunt::outcome() == MoveOutcome::FAILED);
    stunt::start(StuntAxis::YAW, 360, 90);
    assert(!stunt::update(0, 0, NAN, 0, 0, .01f, roll, pitch, yaw));
    assert(stunt::outcome() == MoveOutcome::FAILED && roll == 0 && pitch == 0 && yaw == 0);

    // Equivalent Euler representations through either pitch inversion cannot inject roll.
    g_params.ang_rll_p = 4;
    g_params.rat_rll_p = g_params.rat_pit_p = g_params.rat_yaw_p = 1;
    for (float sign : {-1.0f, 1.0f}) {
        stunt::start(StuntAxis::PITCH, 360, sign * 90);
        bool running = true;
        for (int i = 1; i <= 410 && running; ++i) {
            const float angle = rate * i * .01f;
            const float euler_roll = angle > PI / 2 && angle < 3 * PI / 2 ? PI : 0;
            host_millis += 10;
            running = stunt::update(euler_roll, asinf(sinf(sign * angle)),
                                    0, sign * rate, 0, .01f, roll, pitch, yaw);
            assert(fabsf(roll) < 1e-6f && fabsf(yaw) < 1e-6f);
        }
        assert(!running && stunt::outcome() == MoveOutcome::REACHED);
        assert(roll == 0 && pitch == 0 && yaw == 0);
    }
    puts("stunt: net commanded rotation required across axes, directions and reversals");
}
