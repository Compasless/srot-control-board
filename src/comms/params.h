#pragma once

// =============================================================================
//  comms/params — runtime parameter store (table + NVS), MAVLink-agnostic
//
//  Holds every live-editable tuning value as a float (MAV_PARAM_TYPE_REAL32).
//  P2's MAVLink layer wraps PARAM_REQUEST_LIST/READ/SET around this table; other
//  tasks just read the fields of g_params directly.
//
//  Concurrency: Task_MAVLink owns NVS and command-originated writes. Core-1 tune
//  and sensor paths also change live fields. Readers currently rely on aligned
//  32-bit hardware accesses; there is no coherent multi-field snapshot or C++
//  synchronization for the whole Params object. Single NVS ownership does not
//  make live configuration transactions atomic or isolate flash stalls.
// =============================================================================

#include <Arduino.h>

// All tunable parameters. Names in the descriptor table (params.cpp) mirror the
// MAVLink param_id and the NVS key (≤15 chars for Preferences).
struct Params {
    // INFORMATIONAL ONLY. Reflects the build's PARAM_DEFAULTS_VER; forced every boot and
    // never read back by anything, so writing it has no effect. It exists so an exported
    // parameter file records which defaults schema it was taken from — a file saved before
    // a bump restores onto a post-bump board fine, but you want to KNOW that is what you
    // are doing. init() sets it after loading, so it can't be shadowed by a stored value.
    float param_ver;
    // Stunt / pattern
    float stunt_spin_cnt;
    float stunt_rate;
    float headroom_depth;
    // Indicators
    float rgb_brightness;
    // Battery source + ADC calibration
    float pm1_src;   // PM1_SRC: 0 = off, 1 = local ADC (GPIO36), 2 = ESP-NOW aux
    // PM2_SRC: 0 = off, 1 = DEPRECATED (no 2nd voltage ADC exists — treated as 2), 2 = ESP-NOW.
    // There is exactly ONE battery-voltage divider on this board (PIN_BATT_VOLT); PIN_BATT_CURR
    // is a current shunt, not a second voltage input. "1" was documented and never implemented,
    // so it fell through to off IN SILENCE and blanked the OLED, Battery 2, the mixer's voltage
    // linearisation and the low-thruster-battery failsafe all at once.
    float pm2_src;
    float pm1_vmult;
    float pm2_vmult;
    float leak_en;
    // Attitude — outer angle-loop P
    float ang_rll_p, ang_pit_p, ang_yaw_p;
#ifdef SROT_ICM_CONTROL
    float ctrl_trace;  // CTRL_TRACE: 20 Hz direct-link PID trace
    float icm_bias_tau; // ICM_BIAS_TAU: s; the ICM bias and heading follow the BNO, 0 = seed held
    float atc_acc_roll, atc_acc_pitch, atc_acc_yaw; // deg/s²
    float rat_rll_smax, rat_pit_smax, rat_yaw_smax; // normalized torque/s
    float rat_rll_pdmx, rat_pit_pdmx, rat_yaw_pdmx; // normalized torque
#endif
    // Attitude — inner rate-loop PID (+ integrator limit ATC_RAT_*_IMAX + feedforward
    // ATC_RAT_*_FF for crisp small-command response).
    float rat_rll_p, rat_rll_i, rat_rll_d, rat_rll_imax, rat_rll_ff;
    // Per-axis filter cutoffs (Hz), mirroring ArduSub's ATC_RAT_*_FLTD / FLTT.
    float rat_rll_fltd, rat_rll_fltt;
    float rat_pit_p, rat_pit_i, rat_pit_d, rat_pit_imax, rat_pit_ff;
    float rat_pit_fltd, rat_pit_fltt;
    float rat_yaw_p, rat_yaw_i, rat_yaw_d, rat_yaw_imax, rat_yaw_ff;
    float xc_fwd2yaw;       // XC_FWD2YAW   yaw torque for each unit of thrust ahead: what the pusher turns the bow by, met before it does
    float rat_yaw_fltd, rat_yaw_fltt;
    // Depth-hold PID
    float depth_p, depth_i, depth_d;
    // DEPTH_FLTE (Hz) low-pass on the measured depth the P and I terms see; 0 = raw.
    // DEPTH_SLEW (heave per second) limit on how fast the depth output may change; 0 = off.
    float depth_flte, depth_slew;
    // DEPTH_EST_W (rad/s): crossover of the pressure + ICM depth estimator; 0 = off.
    float depth_est_w;
    // BARO_JIT_MAX -- peak-to-peak mbar above which the baro is declared unhealthy.
    float baro_jit_max;
    float hull_ref_kpa;   // Stored ambient absolute pressure for the OLED gauge.
    // Model-based control (Phase 2a): angular drag feedforward, cross-coupling, CoB auto-trim.
    float atc_drag_rll, atc_drag_pit, atc_drag_yaw;
    float xc_yaw2rll, xc_yaw2pit;
    float trim_en, trim_leak, trim_max;
    float buzz_mask, thr_beep_en;   // indicator toggles
    float buzz_duty;                // BUZZ_DUTY (% drive duty; lower = less current/quieter)
    // Per-thruster direction (+1 normal / −1 reversed), ArduSub MOT_n_DIRECTION style.
    float mot_dir[8];
    // ArduSub-style joystick button function map (BTN0..15_FUNCTION).
    float btn_func[16];
    // Focused ArduSub-compatible params.
    float frame_config;     // FRAME_CONFIG (2 = vectored, informational)
    // FRAME_CLASS — which THRUST ALLOCATION the vehicle flies on. See control/frames.h.
    //   0 = the legacy +-1 vectored-8 matrix compiled into mixer.cpp (DEFAULT, unchanged)
    //   1 = arati-5, allocated from measured geometry
    //   2 = vectored-8 from geometry (placeholder arms — measure before use)
    //   3 = historical arati-7 order, 4 = owner-numbered Arati stern pusher
    // WARNING: Default 0 on purpose: adopting the geometric allocator must never be the reason
    // a vehicle that flies today stops flying. A class whose geometry will not solve is
    // refused at boot and the vehicle falls back to 0 with a STATUSTEXT saying so.
    float frame_class;
    // ALLOC_PRIO — how a saturating demand is given up (FRAME_CLASS != 0 only).
    //   0 = UNIFORM  scale the whole demand down, preserving every axis ratio (DEFAULT —
    //                this is what mixer::mix() does today, so handling is unchanged)
    //   1 = ATTITUDE meet roll/pitch/yaw in full, translation takes what is left
    // Both are correct and they handle differently; see control/allocator.h.
    float alloc_prio;
    // MOT_KEEP_TURN: the least each of the four upright thrusters turns, 0..1 of its thrust, by pushing a little against the others
    // (allocator::keepTurning). 0 = off. A frame with no spare thruster ignores it.
    float mot_keep_turn;
    // FRAME_REVERSE (0/1) — negate all six axis demands before the mixer. The right knob for
    // "every axis is backwards"; MOT_n_DIRECTION is for individual mis-wired thrusters and
    // using it for a whole-frame flip breaks the mixer's torque patterns. See config.h.
    float frame_reverse;
    float js_gain_default;  // JS_GAIN_DEFAULT (0..1 pilot gain)
    float lights_step;      // LIGHTS_STEP (fraction per brighter/dimmer press)
    float fs_gcs_enable;    // FS_GCS_ENABLE (GCS-loss failsafe on/off)
    // FS_GCS_SYSID / FS_GCS_COMPID — the COMPANION whose liveness is tracked in addition to
    // "any station is alive". Defaults 255/191 (MAV_COMP_ID_ONBOARD_COMPUTER = the Jetson).
    // Either field 0 = wildcard = the old any-non-self behaviour. Safe on a bench with no
    // Jetson: the failsafe only reacts to a companion that has actually been seen once.
    float fs_gcs_sysid;
    float fs_gcs_compid;
    float fs_bat_enable;    // FS_BAT_ENABLE
    // FS_BAT_VOLTAGE (V). THRUSTER-pack threshold, not PM1 — the electronics pack is a
    // different battery and this used to be compared against it, which meant the failsafe
    // guarded the wrong one. Source is the 2nd board over ESP-NOW; inert without it.
    float fs_bat_voltage;
    // FS_DEPTH_MAX (m, positive down). Deeper than this for FS_DEPTH_HOLD_MS while armed
    // surfaces the vehicle, whatever the mode or mission asked for. 0 = off.
    float fs_depth_max;
    // FS_ESC_TEMP (deg C). The hottest reporting ESC at or past this for
    // FS_ESC_TEMP_HOLD_MS while armed surfaces the vehicle. 0 = off.
    float fs_esc_temp;
    // FS_ESC_TEMP_ACT: 0 = warn only, 1 = warn and surface.
    float fs_esc_temp_act;
    float pilot_speed;      // PILOT_SPEED (0..1 forward/lateral scale for fine moves)
    float pilot_yaw_rate;   // PILOT_YAW_RATE (deg/s yaw at full stick — low = precise)
    float pilot_expo;       // PILOT_EXPO (0..1 stick expo for fine centre resolution)
    float arming_check;     // ARMING_CHECK (0 = skip pre-arm checks, 1 = enforce)
    float atune_axes;       // ATUNE_AXES bitmask: roll 1, pitch 2, yaw 4, depth 8
    float atune;            // ATUNE (set 1 to start relay auto-tune; auto-resets)
    // ESPNOW_EN — tri-state, because "0 = off" plus "PM2_SRC defaults to ESP-NOW" shipped a
    // board that could never report its thruster pack:
    //   -1 = force OFF (never start WiFi, whatever the sources ask for)
    //    0 = AUTO      — start iff some PMx_SRC actually wants the ESP-NOW aux voltage
    //   +1 = force ON
    // Existing boards hold 0, which now means auto, so the link comes up from the flash alone —
    // no NVS write, and no PARAM_DEFAULTS_VER bump (which would wipe CAL_*).
    float espnow_en;
    // KILL_ESC_WITNESS: 1 = while armed, a silent power board with every ESC still answering
    // reads as power on (control/power_witness.h); 0 = silence is unknown and inhibits.
    float kill_esc_witness;
    // MOT_REV_HYST: a demand opposite to a thruster's last direction stops it until it
    // passes this (normalised); 0 = off (control/reversal_gate.h).
    float mot_rev_hyst;
    // Autotune safety monitor — a tune that violates any of these auto-disarms.
    float st_angle_max;     // ST_ANGLE_MAX (deg)  tumbling guard
    float st_rate_max;      // ST_RATE_MAX (deg/s) spin-out guard
    float st_depth_delta;   // ST_DEPTH_DELTA (m)  depth-runaway guard
    float st_rpm_max;       // ST_RPM_MAX (rpm)    over-speed guard
    // Motor closed-loop RPM control (pushed to the Pico via the cfg frame).
    float rpm_kp, rpm_ki;   // RPM_KP / RPM_KI  PI gains
    float rpm_ff_a;         // RPM_FF_A         feedforward slope (norm-throttle per rpm)
    float rpm_idle;         // RPM_IDLE         dynamic-idle target rpm (0 = stop)
    float rpm_max;          // RPM_MAX          |rpm| mapped to full throttle
    float rpm_filt;         // RPM_FILT         measured-rpm IIR alpha (0..1)
    float rpm_slew;         // RPM_SLEW         max output-level change per cycle (0 = off)
    float rpm_min_tgt;      // RPM_MIN_TGT      |target| below this = stop at neutral (centre deadband)
    float rpm_loop;         // RPM_LOOP         0 = open-loop (feedforward) · 1 = closed-loop RPM (PI)
    float dshot_bidir;      // DSHOT_BIDIR      1 = bidirectional DShot (RPM telem) · 0 = normal DShot
    float mtune_en;         // MTUNE_EN         allow MOTOR_TUNE mode (spins motors in water)
    // AUTO-mode movement (Jetson-offloaded primitives; braking on the ESP32).
    float move_cruise_max;  // MOVE_CRUISE_MAX  cap on commanded translation speed (0..1)
    float move_accel;       // MOVE_ACCEL       speed ramp per second (smooth start/stop)
    float move_brake_gain;  // MOVE_BRAKE_GAIN  reverse-thrust fraction during braking
    float move_brake_k;     // MOVE_BRAKE_K     brake time (s) per unit cruise speed
    float move_depth_rate;  // MOVE_DEPTH_RATE  smooth dive rate (m/s target ramp — no splash)
    float move_depth_acc;   // MOVE_DEPTH_ACC   deceleration of the dive target into its goal (m/s^2, 0 = stop dead)
    float depth_vel_max;    // DEPTH_VEL_MAX    cascade: the fastest vertical speed depth error may ask (m/s, 0 = single loop)
    float depth_pos_p;      // DEPTH_POS_P      cascade: desired vertical speed per metre of depth error (1/s)
    float depth_vel_p;      // DEPTH_VEL_P      cascade: heave output per m/s of vertical speed error
    float depth_vel_i;      // DEPTH_VEL_I      cascade: integral gain on vertical speed error
    float depth_seat_m;     // DEPTH_SEAT_M     cascade: depth at which the hull is fully under (m, 0 = off)
    float depth_trim;       // DEPTH_TRIM       cascade: hold trim before a still hold teaches it (heave output)
    float turn_hold_i;      // TURN_HOLD_I      1: a board turn holds the yaw rate integrator until near its heading
    float move_yaw_rate;    // MOVE_YAW_RATE    default turn rate (deg/s)
    float move_hold_xy;     // MOVE_HOLD_XY     on fresh camera flow a move stays over its point: 1 dives, 2 dives and turns, 0 neither
    // ArduSub motor-config params QGC's Motors page reads (informational — our
    // output is DShot150 on dedicated RMT pins).
    float mot_pwm_type;     // MOT_PWM_TYPE (4 = DShot150)
    float mot_pwm_min;      // MOT_PWM_MIN (µs)
    float mot_pwm_max;      // MOT_PWM_MAX (µs)
    // Thrust shaping (ArduSub-standard) — the real micro-movement enablers.
    float mot_thst_expo;    // MOT_THST_EXPO (0=linear..1=quadratic thrust curve)
    float mot_spin_min;     // MOT_SPIN_MIN (0..1 min active output — crosses deadband)
    float mot_spin_arm;     // MOT_SPIN_ARM (0..1 armed idle output; 0 = off)
    // Slow RPM-based thrust normalisation (control/thrust_trim) — makes a timed command
    // travel the same distance regardless of battery state. NOT in the attitude path.
    float thr_trim_en;      // THR_TRIM_EN  0 = off (default; must be off with props in air)
    float thr_trim_tau;     // THR_TRIM_TAU seconds — learning time constant (slow on purpose)
    float thr_trim_max;     // THR_TRIM_MAX max +/- gain deviation (0.25 = +/-25%)
    // Thruster-battery voltage feedforward (open-loop thrust linearisation).
    float mot_bat_v_min;    // MOT_BAT_V_MIN clamp floor (V)
    float mot_bat_v_max;    // MOT_BAT_V_MAX pack full-charge voltage (V); 0 = disabled

    // One-shot magnetic yaw reference (control/yaw_ref). The mag is read ONCE at boot to
    // zero the yaw offset, then never again — attitude stays on the mag-free 6-axis fusion
    // so thruster currents cannot move it. Fixes the reference, not the drift.
    float mag_yaw_ref;      // MAG_YAW_REF  0 = off (yaw relative) · 1 = align once at boot
    float mag_decl;         // MAG_DECL     local magnetic declination (deg, E positive)
    float mag_field_min;    // MAG_FIELD_MIN uT — |B| sanity floor for the alignment
    float mag_field_max;    // MAG_FIELD_MAX uT — |B| sanity ceiling
    float mag_align;        // MAG_ALIGN    momentary: set 1 to re-align (auto-clears)
    // Runtime-configurable GPIO assignments (peripheral pins). Changing any of
    // these needs a reboot to take effect (bus pins stay compile-time for safety).
    float pin_buzzer, pin_rgb, pin_leak, pin_battvolt, pin_battcurr;
    float pin_sdcs, pin_loracs, pin_loradio;
    // Servo-output config for all 16 PCA9685 channels (SERVO1..16 = PCA ch 0..15;
    // motors are on separate DShot pins, so every PCA channel is a free output).
    float servo_func[16];   // SERVOn_FUNCTION (ArduSub-facing; 0 = disabled)
    float servo_min[16];    // µs
    float servo_max[16];    // µs
    float servo_trim[16];   // µs (output when uncommanded)
    float servo_role[16];   // SERVOn_ROLE: 0 = off, 1 = PWM servo, 2 = MOSFET/switch
};

extern Params g_params;

namespace params {

// Load from NVS (ns "srot_prm"); any missing key falls back to its config.h
// default. Call once in setup() before tasks start.
//
// NVS survives a firmware flash and a stored value beats its DEF_*, so changing a
// default in config.h does nothing on a board that already saved that key. To make a
// build's defaults authoritative, bump PARAM_DEFAULTS_VER: init() then rewrites every
// parameter from its default (discarding user tuning; calibration is untouched).
void init();

// True if this boot's init() found a PARAM_DEFAULTS_VER mismatch and reset everything
// to the compiled defaults. Reported to the GCS once, so the reset is never silent.
bool defaultsWereReset();

// True if init() found NVS unreadable and reformatted it — every parameter and the sensor
// calibration are then at their defaults. Expected exactly once, on the first boot after the
// NVS partition was enlarged; at any other time it means the flash storage failed. Reported
// to the GCS so it is never silent.
bool nvsWasReformatted();
uint16_t invalidStoredCount(); // invalid stored values replaced in RAM by their row defaults

// True if init() rewrote a stored PM2_VMULT from the old volts-per-ADC-count units to the new
// aux-voltage trim (1.0 = as reported by the 2nd board). One-shot and persisted, so the value
// shown in the param list is the value in force. Reported to the GCS because it changes a
// number the operator may have set by hand.
bool pm2VmultMigrated();

// True if init() rewrote a stored PM1_VMULT from the old volts-per-ADC-count units to the new
// divider ratio (~11.28). Same one-shot marker discipline as PM2. PM2 got this migration in R21
// and PM1 did not, which is why a board in the vehicle was still reporting 0.01 V a round later.
bool pm1VmultMigrated();

// True if init() turned MAG_YAW_REF on for a board that stored the old default of 0.
// Announced because it changes what `yaw` MEANS: it becomes an absolute compass heading
// rather than one relative to wherever the BNO booted, so any heading recorded against the
// old relative zero is no longer comparable.
bool magYawRefMigrated();

// True if init() applied the PM1 rework one-shot: the volt/curr PIN SWAP (36<->39) and the
// 9.8 multiplier. Announced because it silently moves which physical pin PM1 reads.
bool pm1PinsMigrated();

// Should the WiFi/ESP-NOW link to the 2nd board be running? THE single source of truth —
// every gate (link start, OLED "OFF" vs "--", the boot warning) must ask this, or they drift
// apart and the OLED explains a state the radio is not actually in.
bool espnowWanted();

// Restore every parameter to its config.h default and persist. Exposed via
// MAV_CMD_PREFLIGHT_STORAGE param1 = 2 (ArduPilot's "reset to defaults" convention).
void resetAllToDefaults();

// Table introspection for the MAVLink PARAM protocol.
uint16_t count();
// Fill name (17 bytes: 16 + NUL) and value for table index i. False if OOR.
bool getByIndex(uint16_t i, char* name_out, float& value_out);

// MAV_PARAM_TYPE for index i (INT32 for integer-like params, else REAL32) so QGC
// shows/edits them correctly like ArduSub. Returns REAL32 if OOR.
uint8_t paramType(uint16_t i);
// Look up by (≤16-char) name. Returns index or -1.
int  indexOf(const char* name);
bool getByName(const char* name, float& value_out);

// Apply a live value. Unknown/unsupported parameters return false. Scalar writes
// persist immediately when disarmed, otherwise the latest request per key is queued.
// CAL_* writes queue their separate calibration save. persisted reports an actual
// completed scalar save, deferred reports an accepted save still awaiting service.
bool set(const char* name, float value, bool* persisted = nullptr, bool* deferred = nullptr);

// Core-0 runtime persistence gate. A busy control lock defers the operation.
bool persistenceAllowed();
bool writesPending();
// Flush only queued PARAM_SET values. A deferred flush retains its requests.
// An attempted failed write is consumed and reported, so retries require a new request.
bool servicePendingWrites();

// Deferred save: requestSaveAll() sets a flag (safe from the flight loop);
// serviceSaveAll() performs the actual saveAll() if pending (call from Core 0).
// A deferred save returns false and remains pending. Once consumed, false means
// the attempted save failed. True means success or no pending request.
void requestSaveAll();
// True until serviced. Check after a false serviceSaveAll() result to distinguish
// a retained deferred request from an attempted failed save.
bool saveAllPending();
bool serviceSaveAll();

// Validate a GPIO param value: returns it if a usable ESP32 GPIO (0..39, not the
// flash pins 6..11), else the given fallback. Pass output=true for output-role pins
// to also reject the input-only pins 34..39. Use for runtime pin assignments.
int pinOr(float value, int fallback, bool output = false);

}  // namespace params
