// Real output-task translation unit, deterministic clock/RTOS/I/O boundaries.
// No hardware is opened; none of these times are measured MCU stop times.
#include <cassert>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>
#include "comms/params.h"
#include "tasks/task_dshot_rmt.cpp"

SystemState g_state;
Params g_params{};
volatile uint32_t g_stack_hw[6]{};
volatile bool g_thr_beep_req = false;
static std::string scenario;
static uint32_t start_ms;
struct Frame { uint32_t elapsed; bool active; bool estop; };
static std::vector<Frame> frames;
static unsigned fault_messages;
static unsigned recovery_messages;
static unsigned disarm_stop_messages, startup_notices;

static uint32_t elapsed() { return host_millis - start_ms; }
static void publish(bool armed) {
    g_state.thrusters.output_valid = true;
    g_state.thrusters.output_stamp_ms = host_millis;
    ++g_state.thrusters.output_seq;
    g_state.thrusters.armed = armed;
    for (int i = 0; i < NUM_THRUSTERS; ++i) {
        // Deliberately retain inconsistent nonzero data while disarmed: the
        // final output gate must dominate raw and RPM payloads on both backends.
        g_state.thrusters.throttle[i] = 600;
        g_state.thrusters.norm[i] = 0.25f;
    }
}

TickType_t xTaskGetTickCount() { return host_millis; }
void vTaskDelay(TickType_t n) { host_millis += n; }
UBaseType_t uxTaskGetStackHighWaterMark(void*) { return 4096; }
void vTaskDelayUntil(TickType_t* previous, TickType_t n) {
    *previous += n;
    host_millis = *previous;
    if (scenario == "scheduler_gap" && elapsed() == 2) {
        *previous += 198;
        host_millis = *previous;
    }
    if (elapsed() > 200) throw std::runtime_error("end deterministic schedule");
    if (scenario == "normal" || scenario == "rollover" || scenario == "authority_mutex" ||
        scenario == "authority_sliced" || scenario == "torpedo7" || scenario == "stats_only" ||
        scenario == "id_late" || scenario == "id_missing" || scenario == "id_reset")
        publish(true);
    if (scenario == "thruster_mutex") g_state.mtx_thrusters->held = true;
    if (scenario == "authority_mutex") g_state.mtx_control->held = true;
    // The board, 2026-12-03: entering AUTO armed, Task_ControlLoop held mtx_control at
    // every output execution for 21-40 ms. A fresh producer and an armed authority must
    // keep output; the zero-wait observation faulted here and refused every SROT_MOVE.
    if (scenario == "authority_sliced") {
        g_state.mtx_control->held = true;
        g_state.mtx_control->sliced = true;
    }
    if (scenario == "authoritative_disarm") {
        // A still-running producer retains old armed input. It does not gain
        // permission from publishing new data; authoritative disarm dominates.
        publish(true);
        if (elapsed() >= 10) g_state.control.armed = false;
        if (elapsed() >= 40) g_state.control.armed = true;
    }
    if (scenario == "recover" || scenario == "rmt_busy") {
        if (elapsed() >= 100) publish(true);
        if (elapsed() >= 140 && elapsed() < 160) {
            g_state.control.armed = false;
            publish(false);
        }
        if (elapsed() >= 160) { g_state.control.armed = true; publish(true); }
    }
    if (scenario == "kill_inhibit") {
        if (elapsed() < 100) {
            g_state.thrusters.kill_inhibit = true;
            g_state.control.armed = true;
            publish(true);
        } else if (elapsed() < 140) {
            g_state.thrusters.kill_inhibit = false;
            g_state.control.armed = false;
            publish(false);
        } else {
            g_state.thrusters.kill_inhibit = false;
            g_state.control.armed = true;
            publish(true);
        }
    }
    if (scenario == "disarmed") publish(false);
}

static void record(const int16_t* cmd, bool armed, bool estop) {
    bool active = false;
    for (int i = 0; i < NUM_THRUSTERS; ++i) {
        if (!armed) assert(cmd[i] == DSHOT_DISARMED);
        active |= cmd[i] != DSHOT_DISARMED;
    }
    assert(!estop || !active);
    frames.push_back({elapsed(), active, estop});
}

namespace thruster_link {
#if THRUSTER_BACKEND == THRUSTER_PICO
void begin() {}
void send(const int16_t* cmd, bool armed, bool estop, bool rpm, bool, uint8_t mask, bool request_id) {
    if (scenario == "id_late" || scenario == "id_reset")
        assert(request_id == (elapsed() >= 10));
    if (scenario == "id_missing") assert(request_id);
    if (scenario == "torpedo7") {
        assert(mask == 0x7f && cmd[7] == DSHOT_DISARMED);
        assert(rpm == (g_params.rpm_loop > 0.5f));
        for (int i = 0; i < 7; ++i) assert(cmd[i] == (rpm ? 1000 : 600));
    }
    record(cmd, armed, estop);
}
bool poll(int16_t* rpm, uint8_t* status, uint8_t& fault) {
    if (scenario == "stats_only") return false;
    fault = 0;
    for (int i = 0; i < NUM_THRUSTERS; ++i) {
        rpm[i] = 0;
        status[i] = (mixer::activeOutputMask() & (1u << i)) ? TL_ST_PRESENT : 0;
    }
    if ((scenario == "authoritative_disarm" && elapsed() >= 12) ||
        (scenario == "frozen" && elapsed() >= 24)) status[0] |= TL_ST_STARTING;
    return true;
}
bool linkOk() { return scenario != "stats_only"; }
uint32_t picoResetSequence() { return scenario == "id_reset" && elapsed() >= 20; }
bool continuousIdentity() {
    return linkOk() && !(scenario == "id_reset" && elapsed() >= 20);
}
bool buildIdentity(tl_identity_t& identity, uint32_t& stamp) {
    identity.protocol_rev = TL_PROTOCOL_REV;
    const bool valid = linkOk() && scenario != "id_missing" &&
        !((scenario == "id_late" || scenario == "id_reset") && elapsed() >= 10);
    stamp = valid ? host_millis : 0;
    return valid;
}
bool rpmEvidence(tl_rpm_evidence_t&, uint64_t&, uint16_t&) { return false; }
void escStats(tl_esc_stats_t& frame, tl_edt_t& edt, uint32_t& stamp) {
    edt.schema = TL_EDT_SCHEMA;
    edt.status_valid = 0x7f;
    // Even a fresh statistics frame cannot establish normal link authority.
    frame.window_ms = 1000;
    frame.counts[0].erpm = 2000;
    stamp = host_millis;
}
uint32_t picoUptime() { return host_millis; }
bool bytesRecent() { return true; }
void resyncRx() {}
uint32_t flapCount() { return 0; }
void sendConfig(float,float,float,float,float,float,float,uint8_t,uint8_t,float,float) {}
#endif
}
namespace dshot_out {
bool begin() { return true; }
bool write(const int16_t* cmd) {
    if (scenario == "rmt_busy" && elapsed() >= 10 && elapsed() < 14) return false;
    bool active = false;
    for (int i = 0; i < NUM_THRUSTERS; ++i) active |= cmd[i] != DSHOT_DISARMED;
    record(cmd, active, false);
    return true;
}
}
namespace ui_log { void set(const char*) {} }
namespace mav_stream {
void queueStatusText(uint8_t severity, const char* message) {
    if (std::string(message).find("Output authority lost w") == 0) {
        assert(!frames.empty() && frames.back().elapsed == elapsed() && !frames.back().active);
    }
    if (std::string(message) == "Pico recovery: startup neutral") ++startup_notices;
    if (severity == MAV_SEVERITY_ERROR) ++fault_messages;
    if (std::string(message) == "Output recovered disarmed - re-arm required") ++recovery_messages;
    if (std::string(message) == "Output stopped by disarm") {
        assert(severity == MAV_SEVERITY_INFO);
        ++disarm_stop_messages;
    }
}
}

static void testAgeAcrossRollover() {
    const uint32_t before = UINT32_MAX - 9;
    OutputPermission producer_age(20);
    producer_age.observeAuthority(true, 10);
    assert(producer_age.allow(true, before, true, 10)); // age 20 across rollover
    producer_age.observeAuthority(true, 11);
    assert(!producer_age.allow(true, before, true, 11) && producer_age.faulted());
    OutputPermission authority_age(20);
    authority_age.observeAuthority(true, before);
    assert(authority_age.allow(true, 10, true, 10)); // fresh demand, authority age 20
    assert(!authority_age.allow(true, 11, true, 11) && authority_age.faulted());
}

static void testPostFaultAuthority() {
    OutputPermission gate(20);
    gate.observeAuthority(false, 0);
    assert(!gate.allow(true, 1, true, 1) && gate.faulted());
    // Cached pre-fault disarm is still recent, but cannot clear the fault.
    assert(!gate.allow(true, 2, false, 2) && gate.faulted());
    gate.observeAuthority(true, 3);
    assert(!gate.allow(true, 3, true, 3) && gate.faulted());
    gate.observeAuthority(false, 4);
    assert(!gate.allow(true, 4, false, 4) && !gate.faulted());
    gate.observeAuthority(true, 5);
    assert(gate.allow(true, 5, true, 5));
}

static void testExternalInhibitRequiresDisarm() {
    OutputPermission gate(20);
    gate.observeAuthority(true, 0);
    gate.latchFault(32);
    assert(!gate.allow(true, 1, true, 1) && gate.faulted() && gate.faultWhy() == 32);
    gate.observeAuthority(false, 2);
    assert(!gate.allow(true, 2, false, 2) && !gate.faulted());
    gate.observeAuthority(true, 3);
    assert(gate.allow(true, 3, true, 3));
}

int main(int argc, char** argv) {
    testAgeAcrossRollover();
    testPostFaultAuthority();
    testExternalInhibitRequiresDisarm();
    assert(argc >= 2);
    scenario = argv[1];
    start_ms = scenario == "rollover" ? UINT32_MAX - 9 : 0;
    host_millis = start_ms;
    g_state.initMutexes();
    if (scenario == "torpedo7") mixer::selectFrame(4);
    g_state.control.armed = scenario != "disarmed";
    publish(scenario != "disarmed");
    if (scenario == "unpublished") g_state.thrusters.output_valid = false;
    if (scenario == "kill_inhibit") g_state.thrusters.kill_inhibit = true;
    if (argc > 2 && std::string(argv[2]) == "rpm") {
        g_params.rpm_loop = 1;
        g_params.rpm_max = 4000;
    }
    try { Task_DShot_RMT(nullptr); } catch (const std::runtime_error&) {}
    assert(!frames.empty());
    unsigned active_count = 0;
    uint32_t first_stop = UINT32_MAX;
    for (const auto& f : frames) {
        active_count += f.active;
        if (!f.active && first_stop == UINT32_MAX) first_stop = f.elapsed;
        if (scenario == "normal" || scenario == "rollover" || scenario == "authority_sliced" ||
            scenario == "torpedo7" || scenario == "id_late")
            assert(f.active);
        else if (scenario == "id_reset") assert(f.active == (f.elapsed < 20));
        else if (scenario == "id_missing") assert(!f.active);
        else if (scenario == "stats_only") assert(!f.active);
        else if (scenario == "disarmed" || scenario == "unpublished") assert(!f.active);
        else if (scenario == "kill_inhibit") assert(f.active == (f.elapsed >= 140));
        else if (scenario == "recover")
            assert(f.active == (f.elapsed <= CTRL_OUTPUT_MAX_AGE_MS || f.elapsed >= 160));
        else if (scenario == "rmt_busy")
            assert(f.active == (f.elapsed < 10 || f.elapsed >= 160));
        else if (scenario == "authoritative_disarm") assert(f.active == (f.elapsed < 10));
        else assert(f.active == (f.elapsed <= CTRL_OUTPUT_MAX_AGE_MS));
        if (THRUSTER_BACKEND == THRUSTER_PICO && !f.active &&
            scenario != "disarmed" && scenario != "stats_only" &&
            scenario != "id_missing" && scenario != "id_reset" &&
            !(scenario == "kill_inhibit" && f.elapsed >= 100) &&
            !(scenario == "recover" && f.elapsed >= 140))
            assert(f.estop);
    }
    if (scenario == "frozen" || scenario == "thruster_mutex" || scenario == "authority_mutex")
        assert(first_stop == 22 && active_count == 11 && fault_messages == 1);
    if (scenario == "scheduler_gap") assert(first_stop == 200 && fault_messages == 1);
    if (scenario == "stats_only") {
        assert(g_state.thrusters.esc_stats_stamp_ms == 200);
        assert(!g_state.thrusters.link_ok && g_state.thrusters.pico_recovery_pending);
        assert(!g_state.thrusters.esc_present && !g_state.thrusters.pico_tlm_stamp_ms);
    }
    if (scenario == "id_late") assert(!g_state.thrusters.pico_recovery_pending);
    if (scenario == "id_missing" || scenario == "id_reset") assert(g_state.thrusters.pico_recovery_pending);
    if (scenario == "authority_sliced") assert(fault_messages == 0 && active_count == frames.size());
    if (scenario == "recover") assert(fault_messages == 1 && recovery_messages == 1);
    if (scenario == "rmt_busy") assert(fault_messages == 1 && recovery_messages == 1);
    if (scenario == "authoritative_disarm")
        assert(disarm_stop_messages == 1 && fault_messages == 0 && startup_notices == 0);
    if (scenario == "frozen" && THRUSTER_BACKEND == THRUSTER_PICO)
        assert(startup_notices == 1);
    printf("scenario=%s backend=%s frames=%zu active=%u first_stop_simulated_ms=%u PASS\n",
        scenario.c_str(), THRUSTER_BACKEND == THRUSTER_PICO ? "pico" : "rmt",
        frames.size(), active_count, first_stop);
}
