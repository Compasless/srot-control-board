#include <cassert>
#include <cstdio>
#include <string>
#include <vector>
#include "state_types.h"
#include "comms/mavlink_bridge.h"
#include "control/movement.h"
#include "control/thruster_recovery.h"
#include "control/mixer.h"
#include "comms/params.h"

SystemState g_state;
Params g_params{};
void vTaskDelay(TickType_t) {}
static unsigned aborts = 0, calibration_cancels = 0, pi_updates = 0;
static bool move_running = true;
static MoveOutcome move_outcome = MoveOutcome::NONE;
static std::vector<std::string> notices;
namespace mav_stream { void queueStatusText(uint8_t, const char* text) { notices.emplace_back(text); } }
namespace movement {
Type type() { return move_running ? Type::FWD : Type::NONE; }
void cancel(float, bool, MoveOutcome result) { move_running = false; move_outcome = result; }
}
namespace autotune { void abort() { ++aborts; } }
namespace motor_tune { void abort() { ++aborts; } }
namespace stunt { void abort() { ++aborts; } }
namespace pattern { void abort() { ++aborts; } }
namespace calibration { void cancelMotorTests() { ++calibration_cancels; } }
#include "recovery_input.inc"

static bool s_fs_surface = false, at_active = true, mt_active = true, g_mtune_active = true;
static bool kill_inhibit = false;
static bool prev_autotune = true, prev_mtune = true;
static uint32_t pico_recovery_seen = 0, pico_recovery_ack = 0;
static void selectSurface(LoopIn& in) {
#include "recovery_surface.inc"
}
static ThrusterRecovery::Output updateOutput(ThrusterRecovery& recovery, bool demand_armed,
    bool armed, bool qualified_link, bool pico_reboot, uint32_t recovery_ack, bool pico_starting) {
#include "recovery_update.inc"
    return recovery_output;
}
static uint32_t publishAck(FlightMode mode, bool armed, bool failsafe, bool test_active = false) {
    LoopIn in{};
    in.mode = mode;
    const bool s_fs_surface = failsafe;
#include "recovery_publish_ack.inc"
    return g_state.thrusters.pico_recovery_ack;
}

static uint32_t s_nospin_ms[8]{};
static float s_integ[8]{}, s_prev_lvl[8]{};
static bool s_rpm_new[8]{};
static const float g_rpm_min_target = 30, g_rpm_idle = 900;
static uint32_t micros() { return host_millis * 1000; }
static float rpmLevel(int, int16_t, uint32_t) { ++pi_updates; return .2f; }
static int16_t levelToDshotRaw(float) { return 1249; }
static bool picoLinkAge(uint32_t stamp, uint32_t current) {
    uint32_t s_last_cmd_ms = stamp;
    const uint32_t LINK_TIMEOUT_MS = 500;
    // A command can arrive on core 1 immediately after core 0 samples its clock.
    const auto millis = [&]() { s_last_cmd_ms = current + 1; return current; };
#include "pico_link_age.inc"
    return link_ok;
}
static void picoOutputs(bool armed, bool rpm_mode, uint32_t now, int16_t emitted[8], bool beeping = false) {
    const uint8_t active_mask = 0xff;
    host_millis = now;
    int16_t cmd[8] = {1500, 500, 1500, 500, 1500, 500, 1500, 500};
#include "pico_startup.inc"
#include "pico_startup_outputs.inc"
    for (int i = 0; i < 8; ++i) emitted[i] = rv[i];
}
static void all(const int16_t values[8], int16_t expected) {
    for (int i = 0; i < 8; ++i) assert(values[i] == expected);
}

static void recoveryNeutral(ThrusterRecovery::Output recovery_output, bool armed) {
    int16_t out[NUM_THRUSTERS];
    float nrm[NUM_THRUSTERS];
    bool testing = true;
    for (int i = 0; i < NUM_THRUSTERS; ++i) { out[i] = 1500; nrm[i] = .5f; }
#include "recovery_neutral.inc"
    assert(!testing);
    const bool neutral = armed && recovery_output == ThrusterRecovery::Output::NEUTRAL;
    assert(pico_armed == neutral);
    for (int i = 0; i < NUM_THRUSTERS; ++i) {
        assert(out[i] == (neutral ? 1048 : 0));
        assert(nrm[i] == 0);
    }
}

int main() {
    g_state.initMutexes();
    assert(picoLinkAge(1000, 1000));
    assert(!picoLinkAge(1000, 1500));
    assert(!picoLinkAge(0, 1000));
    assert(picoLinkAge(UINT32_MAX - 10, 10));
    using Output = ThrusterRecovery::Output;
    ThrusterRecovery killed;
    kill_inhibit = true;
    assert(updateOutput(killed, true, false, true, false, 0, true) == Output::STOP);
    assert(!killed.pending() && killed.sequence() == 0);
    assert(updateOutput(killed, true, false, false, true, 0, true) == Output::STOP);
    assert(!killed.pending());
    LoopIn killed_input{};
    killed_input.armed = true;
    killed_input.mode = FlightMode::MANUAL;
    killed_input.pico_recovery_pending = true;
    killed_input.pico_recovery_seq = 42;
    selectSurface(killed_input);
    assert(killed_input.mode == FlightMode::MANUAL && !s_fs_surface && notices.empty());
    assert(aborts == 0 && calibration_cancels == 0);
    kill_inhibit = false;
    g_params.mot_spin_arm = .8f;
    recoveryNeutral(Output::NEUTRAL, true);
    recoveryNeutral(Output::STOP, true);
    recoveryNeutral(Output::NEUTRAL, false);
    ThrusterRecovery recovery;
    assert(recovery.update(false, false, true, false, 0, 100, true) == Output::STOP);
    assert(recovery.update(true, true, true, false, 0, 110, true) == Output::DEMAND);
    assert(recovery.update(true, true, false, false, 0, 120, true) == Output::STOP);
    assert(recovery.pending() && recovery.sequence() == 1);
    assert(recovery.update(true, true, true, false, 0, 900, true) == Output::STOP);
    LoopIn in{};
    in.armed = true; in.mode = FlightMode::AUTO; in.depth_ok = true;
    in.depth = 2; in.test_override = true; in.pico_recovery_pending = true;
    in.pico_recovery_seq = recovery.sequence();
    g_state.control.armed = true;
    g_state.control.mode = FlightMode::AUTO;
    g_state.control.manoeuvre.pending = true;
    g_state.mtx_control->fail_next = 1;
    selectSurface(in);
    assert(s_fs_surface && in.mode == FlightMode::SURFACE && !in.test_override);
    assert(!move_running && move_outcome == MoveOutcome::FAILED && aborts == 4);
    assert(!at_active && !mt_active && !g_mtune_active && !prev_autotune && !prev_mtune);
    assert(pico_recovery_ack == 0 && g_state.control.mode == FlightMode::AUTO);
    assert(recovery.update(true, true, true, false, pico_recovery_ack, 1000, true) == Output::STOP);
    selectSurface(in);
    assert(notices.size() == 1 && calibration_cancels == 2);
    assert(g_state.control.failsafe_surface && g_state.control.mode == FlightMode::SURFACE);
    assert(g_state.control.manoeuvre.outcome == MoveOutcome::FAILED);
    assert(publishAck(FlightMode::AUTO, true, true) == 0);
    assert(publishAck(FlightMode::SURFACE, true, false) == 0);
    assert(publishAck(FlightMode::SURFACE, false, true) == 0);
    assert(publishAck(FlightMode::SURFACE, true, true, true) == 0);
    const uint32_t ack = publishAck(FlightMode::SURFACE, true, true);
    assert(ack == 1);
    assert(recovery.update(true, true, true, false, ack, 1100, true) == Output::NEUTRAL);
    assert(recovery.update(true, true, true, false, ack, 1499, true) == Output::NEUTRAL);
    assert(recovery.update(true, true, true, false, ack, 1500, false) == Output::NEUTRAL);
    assert(recovery.update(true, true, true, false, ack, 1501, true) == Output::DEMAND);
    assert(!recovery.pending());
    assert(recovery.update(true, true, true, true, ack, 1600, true) == Output::STOP);
    assert(recovery.sequence() == 2);
    assert(recovery.update(true, true, true, false, 1, 2000, true) == Output::STOP);
    assert(recovery.update(true, true, true, false, 2, 2100, true) == Output::NEUTRAL);
    assert(recovery.update(true, false, true, false, 2, 2400, true) == Output::STOP);
    assert(recovery.update(true, true, true, false, 2, UINT32_MAX - 100, true) == Output::NEUTRAL);
    assert(recovery.update(true, true, true, false, 2, 298, true) == Output::NEUTRAL);
    assert(recovery.update(true, true, true, false, 2, 299, true) == Output::DEMAND);
    assert(recovery.update(false, false, true, false, 2, 300, true) == Output::STOP);
    assert(!recovery.pending());
    // A live disarm wins even if the input snapshot predates it.
    g_state.control.armed = false;
    selectSurface(in);
    assert(!in.armed && !s_fs_surface && pico_recovery_ack == 0);
    // Pico output cadence independently qualifies both raw and RPM output paths.
    int16_t outputs[8]{};
    for (bool rpm_mode : {false, true}) {
        picoOutputs(false, rpm_mode, 0, outputs); all(outputs, 0);
        for (uint32_t ms = 1; ms < 400; ++ms) {
            picoOutputs(true, rpm_mode, ms, outputs); all(outputs, 1048);
        }
        assert(pi_updates == 0);
        picoOutputs(true, rpm_mode, 400, outputs);
        assert(outputs[0] == (rpm_mode ? 1249 : 1500));
        pi_updates = 0;
        for (uint32_t ms = 451; ms < 851; ++ms) {
            picoOutputs(true, rpm_mode, ms, outputs); all(outputs, 1048);
        }
        assert(pi_updates == 0);
        picoOutputs(true, rpm_mode, 851, outputs);
        assert(outputs[0] == (rpm_mode ? 1249 : 1500));
        pi_updates = 0;
        const uint32_t before_wrap = UINT32_MAX - 100;
        picoOutputs(false, rpm_mode, before_wrap, outputs); all(outputs, 0);
        for (uint32_t delta = 1; delta < 400; ++delta) {
            picoOutputs(true, rpm_mode, before_wrap + delta, outputs); all(outputs, 1048);
        }
        picoOutputs(true, rpm_mode, before_wrap + 400, outputs);
        assert(outputs[0] == (rpm_mode ? 1249 : 1500));
        pi_updates = 0;
        for (uint32_t ms = 1000; ms <= 1400; ++ms)
            picoOutputs(false, rpm_mode, ms, outputs);
        picoOutputs(true, rpm_mode, 1401, outputs);
        assert(outputs[0] == (rpm_mode ? 1249 : 1500));
        pi_updates = 0;
        picoOutputs(false, rpm_mode, 1500, outputs, true); all(outputs, -1);
        for (uint32_t ms = 1501; ms < 1900; ++ms)
            picoOutputs(false, rpm_mode, ms, outputs);
        picoOutputs(true, rpm_mode, 1900, outputs); all(outputs, 1048);
        picoOutputs(true, rpm_mode, 1901, outputs);
        assert(outputs[0] == (rpm_mode ? 1249 : 1500));
        pi_updates = 0;
    }
    ThrusterStartupNeutral neutral;
    assert(!neutral.ready(true, 100));
    assert(neutral.ready(true, 500));
    assert(neutral.ready(true, 50));
    assert(!neutral.ready(false, 50));
    assert(!neutral.ready(true, 50));
    assert(neutral.ready(true, 450));
    // A startup report during otherwise healthy operation is a new recovery event.
    assert(recovery.update(true, true, true, false, 2, 500, false) == Output::STOP);
    assert(recovery.pending() && recovery.sequence() == 3);
    assert(recovery.update(true, true, true, false, 3, 501, false) == Output::NEUTRAL);
    assert(recovery.update(true, true, true, false, 3, 901, false) == Output::NEUTRAL);
    assert(recovery.update(true, true, true, false, 3, 902, true) == Output::DEMAND);
    puts("thruster_recovery: SURFACE acknowledgement, failed moves, lock retries, prior generations, neutral time, permission loss, disarm, clock wrap and actual Pico raw/RPM startup outputs");
}
