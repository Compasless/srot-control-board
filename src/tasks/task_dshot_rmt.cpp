// =============================================================================
//  Task_DShot_RMT (Core 1) — thruster output @ TASK_DSHOT_HZ (500 Hz)
//  Emits g_state.thrusters.throttle[] each cycle. Backend selected by
//  THRUSTER_BACKEND (config.h):
//    THRUSTER_RMT  — on-board ESP32 RMT DShot (dshot_out), no RPM.
//    THRUSTER_PICO — UART link to the Pico 2 co-processor; publishes RPM back.
// =============================================================================

#include "control/flight_iram.h"
#include "tasks.h"
#include "tasks/flight_watchdog.h"
#include "config.h"
#ifdef SROT_ICM42605
#include "drivers/nav_timing.h"
#include "flight_schedule.h"
#endif
#include "state_types.h"
#include "control/output_permission.h"
#include "control/mixer.h"

#include "comms/mav_stream.h"
#include "comms/mavlink_bridge.h"

// How long the output task waits for mtx_control to observe arming. Two ticks
// cover a preempted holder (Task_ControlLoop) and stay well inside the
// output age limit, so a frozen holder still faults on time.
static constexpr TickType_t AUTHORITY_LOCK_WAIT_TICKS = 2;

#if THRUSTER_BACKEND == THRUSTER_PICO
  #include "drivers/thruster_link.h"
  #include "thruster_link_proto.h"   // TL_ST_PRESENT
  #include "comms/ui_log.h"
  #include "comms/params.h"          // g_params.rpm_* for the config push
  #include "control/thrust_trim.h"   // slow RPM-based thrust normalisation
  #include "control/thruster_recovery.h"
  #include "control/mixer.h"
  #include "comms/mav_stream.h"      // queueStatusText — stall reports
  #include "comms/mavlink_bridge.h"  // MAV_SEVERITY_*
#else
  #include "drivers/dshot_out.h"
#endif

extern volatile uint32_t g_stack_hw[6];   // [5] = this task
extern volatile bool g_thr_beep_req;      // set by Task_Buzzer; one-shot ESC beacon chirp
volatile bool g_mtune_active = false;     // MOTOR_TUNE: force RAW throttle (control loop sets it)

SROT_FLIGHT_IRAM void Task_DShot_RMT(void* pv) {
    const TickType_t period = pdMS_TO_TICKS(1000 / TASK_DSHOT_HZ);
    TickType_t last = xTaskGetTickCount();

#if THRUSTER_BACKEND == THRUSTER_PICO
    thruster_link::begin();
#else
    dshot_out::begin();
#endif

    // A cached command can bridge a short mutex miss, but its producer timestamp
    // never changes on a read. OutputPermission bounds that reuse in wall time.
    int16_t out[NUM_THRUSTERS] = {0};
    float   nrm[NUM_THRUSTERS] = {0};
    bool    demand_armed = false, testing = false, kill_inhibit = false;
    bool    output_valid = false;
    uint32_t output_stamp_ms = 0;
    OutputPermission permission(CTRL_OUTPUT_MAX_AGE_MS);
    bool previous_output_fault = false;
    uint32_t stk_cnt = 0;
    int beep_frames = 0;      // when >0, tag outgoing frames with the beep flag
    bool prev_link = false;   // Pico link edge, for the gap-reason diagnostic
    uint32_t last_cycle_ms = 0;   // to catch a flight-core (Core 1) stall of THIS task
    uint32_t last_stall_ms = 0;   // when this task last stalled (to attribute a flap)
    uint32_t previous_reset_seq = 0;
    uint32_t reboot_cnt    = 0;
    uint32_t cfg_last_ms   = 0;   // periodic RPM-config push (survives a Pico reset)
#if THRUSTER_BACKEND == THRUSTER_PICO
    ThrusterRecovery recovery;
    uint32_t recovery_ack = 0;
    bool pico_starting = true;
    bool run_qualified = false;
#endif

    flight_watchdog::watch();
    for (;;) {
        flight_watchdog::feed();
#ifdef SROT_ICM42605
        ++nav_timing::activity.output;
#endif
        if (++stk_cnt >= TASK_DSHOT_HZ) { stk_cnt = 0; g_stack_hw[5] = uxTaskGetStackHighWaterMark(nullptr); }

        // If THIS task didn't run for a while, the flight core (Core 1) was starved — that
        // stops the Pico poll and flaps the link. Log it so we can tell an ESP32-side stall
        // apart from a Pico-side reset. (Runs at 500 Hz, so a >120 ms gap is abnormal.)
#if THRUSTER_BACKEND == THRUSTER_PICO
        uint32_t nowc = millis();
        if (last_cycle_ms != 0 && (nowc - last_cycle_ms) > 120) last_stall_ms = nowc;
        last_cycle_ms = nowc;
#endif

        {
            StateLock lk(g_state.mtx_thrusters, pdMS_TO_TICKS(2), 32);
            if (lk.ok()) {   // refresh the cache; on a miss we keep the previous command
                for (int i = 0; i < NUM_THRUSTERS; ++i) { out[i] = g_state.thrusters.throttle[i]; nrm[i] = g_state.thrusters.norm[i]; }
                demand_armed = g_state.thrusters.armed;
                kill_inhibit = g_state.thrusters.kill_inhibit;
                testing = g_state.thrusters.test_override;
                output_valid = g_state.thrusters.output_valid;
                output_stamp_ms = g_state.thrusters.output_stamp_ms;
#if THRUSTER_BACKEND == THRUSTER_PICO
                recovery_ack = g_state.thrusters.pico_recovery_ack;
#endif
            }
        }

        // Observe authoritative arming independently of a frozen producer.
        //
        // The wait is bounded, never zero. Task_ControlLoop holds this mutex for
        // microseconds, but preemption on this core can happen
        // inside its hold. A zero-wait try then misses; in AUTO the two tasks phase-locked
        // and every try missed for 21-40 ms, past the age limit, so entering AUTO armed
        // latched an output fault and every SROT_MOVE was refused. Waiting lets the holder
        // finish its hold. A frozen holder still times out, and the age limit catches it.
        {
            StateLock lk(g_state.mtx_control, AUTHORITY_LOCK_WAIT_TICKS, 33);
            if (lk.ok()) permission.observeAuthority(g_state.control.armed, millis());
        }
        if (kill_inhibit) permission.latchFault(32);
        const bool armed = permission.allow(output_valid, output_stamp_ms, demand_armed, millis());
        bool output_fault = permission.faulted();
        bool backend_refused = false;
        // Enforce the shared snapshot's armed permission at the final backend
        // boundary too. An inconsistent/stale nonzero payload tagged disarmed
        // must never become an RMT frame or a Pico RPM target.
        const uint8_t active_mask = mixer::activeOutputMask();
        for (int i = 0; i < NUM_THRUSTERS; ++i) {
            if (!armed || !(active_mask & (1u << i))) {
                out[i] = DSHOT_DISARMED;
                nrm[i] = 0.0f;
            }
        }
        if (!armed) testing = false;

#if THRUSTER_BACKEND == THRUSTER_PICO
        // One-shot ESC beacon chirp: latch the request and tag ~6 consecutive frames so
        // the Pico can't miss it. Only sent once the link is up, and only while disarmed.
        if (g_thr_beep_req && thruster_link::linkOk()) { g_thr_beep_req = false; beep_frames = 6; }
        bool beep = false;
        if (beep_frames > 0 && !armed) { beep = true; beep_frames--; }
        else if (armed) beep_frames = 0;

        // Drain the Pico's telemetry reply and publish RPM/status back to state.
        int16_t rpm[NUM_THRUSTERS];
        uint8_t st[NUM_THRUSTERS];
        uint8_t fault = 0;
        bool fresh = thruster_link::poll(rpm, st, fault);
        if (fresh) {
            pico_starting = false;
            for (int i = 0; i < NUM_THRUSTERS; ++i)
                pico_starting = pico_starting || (st[i] & TL_ST_STARTING);
        }
        // Pico-reset detector: its uptime jumping backward = it rebooted. Catches a reset even
        // when the Pico recovers fast enough that the link never drops. Definitive answer.
        bool pico_reboot = false;
        if (fresh) {
            const uint32_t reset_seq = thruster_link::picoResetSequence();
            pico_reboot = reset_seq != previous_reset_seq;
            if (pico_reboot) {
                reboot_cnt = reset_seq;
                char b[32]; snprintf(b, sizeof(b), "PICO REBOOT#%lu", (unsigned long)reboot_cnt);
                ui_log::set(b);
                mav_stream::queueStatusText(MAV_SEVERITY_CRITICAL, b);
            }
            previous_reset_seq = reset_seq;
        }
        tl_identity_t identity{};
        uint32_t identity_stamp = 0;
        const bool fresh_id = thruster_link::buildIdentity(identity, identity_stamp);
        const bool qualified_link = (fresh_id && identity.protocol_rev == TL_PROTOCOL_REV) ||
            (run_qualified && thruster_link::continuousIdentity());
        run_qualified = armed && !kill_inhibit && qualified_link && !pico_reboot && !pico_starting;
        const uint32_t beforeRecovery = recovery.sequence();
        const auto recovery_output = recovery.update(demand_armed && !kill_inhibit, armed, qualified_link,
            pico_reboot, recovery_ack, millis(), !pico_starting);
        // An intentional disarm resets the Pico's startup-neutral timer.
        // Keep genuine faults visible, including a stale output (reason 2).
        const bool normal_stop = output_fault && permission.faultWhy() == 8 &&
                                 pico_starting && qualified_link && !pico_reboot;
        if (beforeRecovery != recovery.sequence() && !normal_stop) {
            const char* reason = pico_reboot ? "Pico recovery: reboot" :
                !thruster_link::linkOk() ? "Pico recovery: telemetry expired" :
                !identity_stamp ? "Pico recovery: identity unavailable" :
                !qualified_link ? "Pico recovery: protocol mismatch" :
                                  "Pico recovery: startup neutral";
            mav_stream::queueStatusText(MAV_SEVERITY_CRITICAL, reason);
        }
        {
            StateLock lk(g_state.mtx_thrusters, pdMS_TO_TICKS(2), 34);
            if (lk.ok()) {
                if (fresh) {
                    uint8_t present = 0;
                    auto& thr = g_state.thrusters;
                    const uint32_t receipt = millis();
                    const uint32_t epoch = thruster_link::picoResetSequence();
                    for (int i = 0; i < NUM_THRUSTERS; ++i) {
                        if (epoch != thr.rpm_reset_seq || !(st[i] & TL_ST_PRESENT)) {
                            thr.rpm_magnitude_ms[i] = 0;
                            thr.rpm_stamp_ms[i] = 0;
                        }
                        if ((st[i] & (TL_ST_PRESENT | TL_ST_RPM_VALID)) == (TL_ST_PRESENT | TL_ST_RPM_VALID)) {
                            thr.rpm_magnitude[i] = (uint16_t)abs((int)rpm[i]);
                            thr.rpm_magnitude_ms[i] = receipt;
                        }
                        g_state.thrusters.rpm[i] = rpm[i];
                        const uint8_t known = TL_ST_DIR_TRACKED | TL_ST_DIR_KNOWN;
                        if ((st[i] & (TL_ST_RPM_VALID | known)) == (TL_ST_RPM_VALID | known))
                            g_state.thrusters.rpm_stamp_ms[i] = millis();
                        if ((st[i] & known) != known) g_state.thrusters.rpm_stamp_ms[i] = 0;
                        g_state.thrusters.esc_status[i] = st[i];
                        if (st[i] & TL_ST_PRESENT) present |= (1 << i);
                    }
                    thr.rpm_reset_seq = epoch;
                    g_state.thrusters.esc_fault = fault;
                    g_state.thrusters.esc_present = present;
                    g_state.thrusters.pico_tlm_stamp_ms = millis();
                }
                thruster_link::buildIdentity(g_state.thrusters.pico_identity,
                                            g_state.thrusters.pico_identity_stamp_ms);
                thruster_link::rpmEvidence(g_state.thrusters.rpm_evidence,
                                          g_state.thrusters.rpm_evidence_stamp_us,
                                          g_state.thrusters.rpm_evidence_epoch);
                thruster_link::escStats(g_state.thrusters.esc_stats,
                                       g_state.thrusters.edt,
                                       g_state.thrusters.esc_stats_stamp_ms);
                g_state.thrusters.link_ok = thruster_link::linkOk();
                g_state.thrusters.pico_recovery_pending = recovery.pending();
                g_state.thrusters.pico_recovery_seq = recovery.sequence();
            }
        }
        bool pico_armed = armed;
        if (recovery_output != ThrusterRecovery::Output::DEMAND) {
            pico_armed = armed && recovery_output == ThrusterRecovery::Output::NEUTRAL;
            const int16_t neutral = pico_armed ? mixer::dutyToDshot(0.0f) : DSHOT_DISARMED;
            for (int i = 0; i < NUM_THRUSTERS; ++i) { out[i] = neutral; nrm[i] = 0.0f; }
            testing = false;
        }
        // Closed-loop RPM unless disabled or a motor test is running (test = raw DShot for
        // predictable bench behaviour).
        //
        // Gated on the RUNTIME param, not the compile-time THR_RPM_CLOSED_LOOP. The cfg
        // frame below already pushes g_params.rpm_loop to the Pico as its loop enable, so
        // using a different switch here meant RPM_LOOP=1 told the Pico to close the loop
        // while this side kept sending raw DShot frames tagged raw — one feature with two
        // disagreeing switches, and the runtime one silently did nothing. Open vs closed
        // loop is the operator's call, so it lives in the param.
#ifdef SROT_ICM_CONTROL
        const bool rpm_closed_loop = false;
#else
        const bool rpm_closed_loop = g_params.rpm_loop >= 0.5f;
#endif
        bool rpm_mode = recovery_output == ThrusterRecovery::Output::DEMAND && rpm_closed_loop && !testing && !g_mtune_active;
        int16_t tgt[NUM_THRUSTERS] = {0};   // target rpm (rpm_mode) — kept for the stall message
        if (rpm_mode) {   // always send (cached command on a lock miss) — never starve the link
            // Scale by the RPM_MAX *param*, not the THR_MAX_RPM #define: the Pico
            // normalises its loop error by the same value (g_rpm_max, pushed in the cfg
            // frame), so two sources of truth could silently disagree. Using the param
            // also lets it be matched to the thruster/battery from Bondor without a
            // rebuild (a T200 tops out ~3600 rpm at 16 V, not the old 4000).
            float rpm_full = g_params.rpm_max > 1.0f ? g_params.rpm_max : (float)THR_MAX_RPM;
            for (int i = 0; i < NUM_THRUSTERS; ++i) {
                float r = nrm[i] * rpm_full;
                tgt[i] = (int16_t)constrain(r, -32000.0f, 32000.0f);
            }
            thruster_link::send(tgt, pico_armed, output_fault, true, beep, active_mask, !fresh_id);
        } else {
            thruster_link::send(out, pico_armed, output_fault, false, beep, active_mask, !fresh_id);
        }
        // Announce a stalled thruster HERE rather than in mav_stream: this is the only
        // place the commanded value and the measured rpm are in scope on the same cycle,
        // so the message can actually say what was asked for vs what happened. A stall
        // WARNS but never disarms — the pilot decides what to do about it.
        if (fresh) {
            static uint8_t s_fault_prev = 0;
            uint8_t rising = (uint8_t)(fault & ~s_fault_prev);
            s_fault_prev = fault;
            for (int i = 0; i < NUM_THRUSTERS; ++i) {
                if (!(rising & (1 << i))) continue;
                char b[64];
                if (rpm_mode) {
                    snprintf(b, sizeof(b), "Thruster %d STALLED: target=%d rpm, got %d",
                             i + 1, (int)tgt[i], (int)rpm[i]);
                } else {
                    snprintf(b, sizeof(b), "Thruster %d STALLED: dshot=%d rpm=%d",
                             i + 1, (int)out[i], (int)rpm[i]);
                }
                mav_stream::queueStatusText(MAV_SEVERITY_ERROR, b);
            }
        }
        // --- Slow thrust normalisation (~10 Hz) ---------------------------------------
        // Learns a bounded per-thruster gain so a given command produces the same thrust
        // as the battery drains. Deliberately OUTSIDE the attitude path and ~100x slower
        // than it: RPM as a fast setpoint is what made the vehicle oscillate.
        {
            static uint32_t trim_last_ms = 0;
            static bool     trim_prev_armed = false;
            uint32_t nowt = millis();
            if (trim_last_ms == 0) trim_last_ms = nowt;
            if (armed && !trim_prev_armed) thrust_trim::reset();   // clean slate each dive
            trim_prev_armed = armed;

            if (nowt - trim_last_ms >= 100) {
                float dt_s = (nowt - trim_last_ms) * 0.001f;
                trim_last_ms = nowt;
                // Only learn while armed and actually driving; never while a motor
                // test/tune is stimulating the thrusters, and never without telemetry.
                bool allow = armed && !testing && !g_mtune_active && thruster_link::linkOk() &&
                             (g_params.dshot_bidir >= 0.5f);
#ifdef SROT_ICM_CONTROL
                allow = false; // ESC RPM is used for gyro filtering and diagnostics in this profile.
#endif
                uint8_t present = 0;
                int16_t rpm_now[NUM_THRUSTERS] = {0};
                { StateLock lk(g_state.mtx_thrusters, pdMS_TO_TICKS(2), 35);
                  if (lk.ok()) {
                      for (int i = 0; i < NUM_THRUSTERS; ++i) {
                          rpm_now[i] = g_state.thrusters.rpm[i];
                          if ((g_state.thrusters.esc_present & (1u << i)) &&
                              (g_state.thrusters.esc_status[i] & (TL_ST_DIR_TRACKED | TL_ST_DIR_KNOWN)) ==
                                  (TL_ST_DIR_TRACKED | TL_ST_DIR_KNOWN) &&
                              g_state.thrusters.rpm_stamp_ms[i] &&
                              nowt - g_state.thrusters.rpm_stamp_ms[i] < 50)
                              present |= 1u << i;
                      }
                  } else {
                      allow = false;   // couldn't read a consistent snapshot this tick
                  } }
                thrust_trim::update(nrm, rpm_now, present, dt_s, allow);
            }
        }

        // Push the Pico's RPM closed-loop config ~1 Hz so it always has current gains and
        // re-applies them after a Pico reset (MOTOR_TUNE writes g_params.rpm_*).
        if (millis() - cfg_last_ms >= 1000) {
            cfg_last_ms = millis();
            thruster_link::sendConfig(g_params.rpm_kp, g_params.rpm_ki, g_params.rpm_ff_a,
                                      g_params.rpm_idle, g_params.rpm_max,
                                      g_params.rpm_filt, g_params.rpm_slew,
                                      (uint8_t)rpm_closed_loop,
                                      (uint8_t)(g_params.dshot_bidir >= 0.5f ? 1 : 0),
                                      g_params.mot_spin_min, g_params.rpm_min_tgt);
        }

        // On the link-drop edge: resync (flush stale RX) + log ONE self-classifying line naming
        // the guilty side. With telemetry now streamed, this should essentially never fire.
        bool link_now = thruster_link::linkOk();
        if (prev_link && !link_now) {
            thruster_link::resyncRx();
            const char* why = (last_stall_ms != 0 && (millis() - last_stall_ms) < 600) ? "ESP32-STALL"
                            : thruster_link::bytesRecent() ? "LINK-NOISE" : "PICO-SILENT";
            char b[32]; snprintf(b, sizeof(b), "Flap#%lu %s", (unsigned long)thruster_link::flapCount(), why);
            ui_log::set(b);
            mav_stream::queueStatusText(MAV_SEVERITY_CRITICAL, b);
        }
        prev_link = link_now;
#else
        backend_refused = !dshot_out::write(out);
        if (backend_refused) {
            permission.latchFault();
            output_fault = true;
        }
#endif

        // Attempt the backend command/e-stop before diagnostic queue work.
        if (output_fault != previous_output_fault) {
            const bool authority_disarmed = permission.faultWhy() == 8;
            const bool kill_inhibited = permission.faultWhy() == 32;
            if (output_fault && authority_disarmed && !backend_refused) {
                mav_stream::queueStatusText(MAV_SEVERITY_INFO, "Output stopped by disarm");
            } else if (output_fault && kill_inhibited) {
                mav_stream::queueStatusText(MAV_SEVERITY_WARNING,
                                            "Thruster power state - output inhibited");
            } else if (output_fault) {
                char why[50];
                snprintf(why, sizeof(why), "Output authority lost w%u d%lu a%lu",
                         (unsigned)permission.faultWhy(),
                         (unsigned long)permission.faultDemandAgeMs(),
                         (unsigned long)permission.faultAuthorityAgeMs());
                mav_stream::queueStatusText(MAV_SEVERITY_ERROR,
                    backend_refused ? "RMT output refused - disarm before re-arm" : why);
            } else if (!authority_disarmed) {
                mav_stream::queueStatusText(MAV_SEVERITY_INFO,
                                            "Output recovered disarmed - re-arm required");
            }
            previous_output_fault = output_fault;
        }

#ifdef SROT_ICM42605
        const auto release = flight_schedule::wait(last, period);
        nav_timing::tick(nav_timing::Dshot, release.late, release.skipped);
#else
        vTaskDelayUntil(&last, period);
#endif
    }
}
