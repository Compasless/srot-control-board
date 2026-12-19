// =============================================================================
//  pico_thruster — RP2350 (Pico 2) 8-channel bidirectional-DShot + RPM co-proc
//
//  Stage 1 (this file): a pure DShot + telemetry BRIDGE.
//    - core0: drive 8 bidirectional-DShot ESCs (PIO) and read back eRPM
//    - core1: UART link to the ESP32 (Serial1 @ 1 Mbaud) — parse commands, reply
//             with telemetry, using the shared `thruster_link_proto.h` framing.
//  The ESP32 computes the 8 DShot 3D values (its normal mixer output) and sends
//  them; this Pico just outputs them and returns RPM. Stage 2 will add a per-
//  motor closed-loop RPM controller here.
//
//  Failsafes (layered):
//    1. UART link timeout -> all thrusters to STOP within LINK_TIMEOUT_MS.
//    2. Hardware watchdog (rp2040.wdt) -> chip reset if core0 stalls.
//    3. Intrinsic ESC timeout (bidir DShot ESC stops if sendThrottle < 500 Hz).
//    + optional hardware e-stop line from the ESP32.
//
//  NOTE: this compiles against `bastian2001/pico-bidir-dshot`. The telemetry
//  enum names below (ERPM / NO_PACKET / CHECKSUM_ERROR) follow that library's
//  documented API; if a pinned version differs, adjust the two enum references.
//  (The ESP32 side of the link builds and is verified separately; this Pico
//  firmware must be built/flashed on the Pico 2 by the user.)
// =============================================================================

#include <Arduino.h>
#include <PIO_DShot.h>
#include <atomic>
#include <serial_comm.h>
#include <Global.h>
#include <4Way.h>
#include <BitBangSerial.h>
#include <ESC_Serial.h>
#include "hardware/watchdog.h"
#include "hardware/pio.h"
#include "hardware/structs/io_bank0.h"
#include "hardware/structs/pads_bank0.h"
#include "pico/mutex.h"
#include "pico/time.h"
#include "thruster_link_proto.h"
#include "thruster_startup.h"
#include "rpm_config_validation.h"

// ---- board config (edit to match your wiring / motors) ----------------------
#ifdef SROT_M1_GP13
// Logical indices stay in wire order. The final slot parks GP6, never an ESC.
static constexpr uint8_t DSHOT_PIN[TL_NUM_THRUSTERS] = {13, 7, 8, 9, 10, 11, 12, 6};
static_assert(NUM_ESC == 7 && ESC_PIN[0] == 13 && ESC_PIN[1] == 7 && ESC_PIN[2] == 8 &&
              ESC_PIN[3] == 9 && ESC_PIN[4] == 10 && ESC_PIN[5] == 11 && ESC_PIN[6] == 12,
              "4-way and boot restart must use the Mongla GP13 harness");
// X4 uses contiguous lanes. GP7..9 (fourth lane unused), GP10..13.
static constexpr uint8_t X4_MOTOR[] = {1, 2, 3, 7, 4, 5, 6, 0};
#else
// ESC1..8 signal → Pico GP6..GP13 (4 on PIO0, 4 on PIO1).
static constexpr uint8_t  DSHOT_PIN[TL_NUM_THRUSTERS] = { 6, 7, 8, 9,  10, 11, 12, 13 };
#endif
static const uint32_t DSHOT_SPEED_KBAUD = 300;   // DShot300 — margin for sub wiring
static const uint32_t LINK_BAUD         = 1000000;   // MUST match ESP32 PICO_LINK_BAUD (1 Mbaud)
static const int      PIN_ESTOP         = 15;    // input from ESP32: HIGH = hard stop
static const uint32_t LINK_TIMEOUT_MS   = 150;   // no valid frame this long -> stop
// motor poles/2. VERIFIED CORRECT for the Blue Robotics T200: Blue Robotics state the
// T200 has 14 poles ("runs at about 3800RPM at full throttle. Electrical RPM is thus
// 3800*7=22600"). Mechanical RPM = eRPM / THR_POLE_PAIRS — only change this for a
// different motor, and count the bell magnets to confirm.
static const uint8_t  THR_POLE_PAIRS    = 7;

// Onboard LED (no power LED on the Pico 2) — power + status indicator.
static const int      PIN_STATUS_LED    = LED_BUILTIN;

// ---- closed-loop RPM (Stage 2) — best control: feedforward + PI + dynamic idle + slew ----
// Tunable at runtime via the tl_cfg_t frame (MOTOR_TUNE writes them on the ESP32 side).
static float          g_rpm_max   = 4000.0f;  // |target| that maps to full throttle
static float          g_rpm_kp    = 0.60f;    // PI proportional (per normalized error)
static float          g_rpm_ki    = 0.02f;    // PI integral step per cycle
static float          g_rpm_ff_a  = 0.00025f; // feedforward: norm-throttle per rpm (~1/max)
static float          g_rpm_idle  = 0.0f;     // dynamic-idle target rpm (0 = stop when centred)
static float          g_rpm_filt  = 0.30f;    // measured-RPM IIR alpha (0..1, higher=faster)
static float          g_rpm_slew  = 0.0f;     // max output-level change per cycle (0 = off)
static uint8_t        g_rpm_loop  = 1;        // 0 = open-loop (feedforward) · 1 = closed-loop RPM (PI)
// Centre deadband and break-away floor. Both were compile-time constants (150 rpm and
// 0.10), which together threw away the bottom ~10 % of the thrust range and needed a
// rebuild to retune. They now arrive in the cfg frame from RPM_MIN_TGT and MOT_SPIN_MIN.
// These initialisers are only the pre-first-cfg fallback.
static float g_rpm_min_target = 30.0f;    // below this |target| -> idle/stop
static float g_rpm_spin_min   = 0.02f;    // min |level| once a target is commanded
static const int16_t  RPM_FAULT_RPM     = 100;     // "not spinning" threshold for a fault
static const uint32_t RPM_FAULT_MS      = 1000;    // allow motor/prop spin-up before warning
static const uint32_t PRESENT_TIMEOUT_MS = 500;    // no telemetry this long -> "not detected"
// Fixed output/telemetry cadence. This period is ALSO the settle time the ESC gets to
// answer, because bidir telemetry is read at the top of the NEXT cycle (see loop()).
// DShot300 needs ~200 us for frame + reply, and the library wants sends > 500 Hz.
static const uint32_t OUT_PERIOD_US = TL_OUT_PERIOD_US; // 2 kHz

// ---- DShot instances (created + used only on core0) -------------------------
// Two output modes, user-selectable at runtime (DSHOT_BIDIR param):
//   bidir (default) → BidirDShotX1 per channel, inverted DShot + RPM telemetry (RPM
//                     loop, detection, constant-distance). Needs a bidir-capable ESC.
//   normal          → DShotX4 (4 channels/PIO), standard DShot, NO telemetry — runs any
//                     DShot ESC (e.g. stock BLHeli_S) so you can spin/bench them.
static BidirDShotX1* s_esc[TL_NUM_THRUSTERS] = {0};   // used in bidir mode
static DShotX4*      s_esc4[2]               = {0};   // used in normal mode (pio0 GP6-9, pio1 GP10-13)
static bool          s_bidir        = true;           // current output mode (core0)
static volatile uint8_t s_desired_bidir = 1;          // requested mode (set by core1 from cfg)

// ---- per-motor closed-loop state (core0 only) -------------------------------
static float    s_integ[TL_NUM_THRUSTERS]    = {0};   // PI integrator (normalized throttle)
static float    s_prev_lvl[TL_NUM_THRUSTERS] = {0};   // last output level (for the slew limit)
static float    s_filt_rpm[TL_NUM_THRUSTERS] = {0};   // filtered signed RPM
static uint32_t s_rpm_sample_us[TL_NUM_THRUSTERS] = {0};
static uint32_t s_rpm_interval_us[TL_NUM_THRUSTERS] = {0};
static bool     s_rpm_new[TL_NUM_THRUSTERS] = {false};
static uint16_t s_raw_magnitude[TL_NUM_THRUSTERS]{}, s_raw_sequence[TL_NUM_THRUSTERS]{};
static uint64_t s_raw_stamp_us[TL_NUM_THRUSTERS]{};
static const uint32_t RPM_FEEDBACK_TIMEOUT_US = 50000; // same age budget as MOTOR_TUNE
static uint32_t s_nospin_ms[TL_NUM_THRUSTERS] = {0};  // start of a suspected no-spin
static uint32_t s_last_tlm_ms[TL_NUM_THRUSTERS] = {0}; // last valid telemetry -> "present"
static int      s_prev_dir[TL_NUM_THRUSTERS] = {1};   // direction of the frame we last SENT
// Free-running tallies. USB backpressure must not stretch the UART observation window.
// none counting up = nothing coming back (wiring/power/mode); crc = signal integrity;
// edt but no erpm = ESC answering with Extended DShot Telemetry only.
static uint16_t s_tc_erpm[TL_NUM_THRUSTERS] = {0};
static uint16_t s_tc_edt[TL_NUM_THRUSTERS]  = {0};
static uint16_t s_tc_crc[TL_NUM_THRUSTERS]  = {0};
static uint16_t s_tc_none[TL_NUM_THRUSTERS] = {0};

// Each reader keeps its own baseline. Unsigned differences tolerate rollover
// even at 2 kHz (the one-second UART window is well below 65536 polls).
static tl_esc_counts_t escDelta(int i, tl_esc_counts_t& last) {
    const tl_esc_counts_t current{s_tc_erpm[i], s_tc_edt[i], s_tc_crc[i], s_tc_none[i]};
    const tl_esc_counts_t delta{uint16_t(current.erpm - last.erpm),
                                uint16_t(current.edt - last.edt),
                                uint16_t(current.crc_error - last.crc_error),
                                uint16_t(current.none - last.none)};
    last = current;
    return delta;
}

// ESC beacon beep (Pixhawk-style chirp). DShot command 1..5 = BLHeli beacon tones;
// sendRaw11Bit() sets the telemetry bit as commands require. Only while disarmed.
static const uint16_t BEACON_CMD = 2;   // DShot beacon tone #2 (BLHeli)
static uint32_t s_beep_end_ms = 0;
static bool     s_beep_prev   = false;

// ---- cross-core shared state (guarded by an auto-initialised mutex) ---------
auto_init_mutex(s_mtx);
static volatile uint32_t s_last_cmd_ms = 0;
struct Shared {
    uint16_t raw_magnitude[TL_NUM_THRUSTERS], raw_sequence[TL_NUM_THRUSTERS];
    uint64_t raw_stamp_us[TL_NUM_THRUSTERS];
    int8_t direction[TL_NUM_THRUSTERS];
    int16_t cmd[TL_NUM_THRUSTERS];      // raw DShot 3D value (0 | 48..2047) from ESP32
    uint8_t flags;
    uint8_t active_mask;
    uint8_t seq;
    int16_t rpm[TL_NUM_THRUSTERS];      // signed mechanical RPM back to ESP32
    uint8_t status[TL_NUM_THRUSTERS];
    uint8_t fault_mask;
    tl_edt_t edt;
    tl_esc_stats_t esc_stats;           // window_ms is zero until a full window is ready
};
static Shared s_sh = {};
static tl_edt_t s_edt_window{};

// Bluejay v0.21.0 starts a new command at count zero (Isrs.asm:219-229)
// and requires six repeats (DShot.asm:98-103). Use ten consecutive frames
// per answering ESC so the command clears that threshold before stop resumes.
struct EdtEnable {
    uint32_t since_ms = 0;
    uint8_t sent = 0;
    bool next(uint32_t now, bool present, bool allowed) {
        if (!present) { *this = {}; return false; }
        if (sent == 10) return false;
        if (!allowed) { *this = {}; return false; }
        if (!since_ms) since_ms = now;
        if (now - since_ms < 1000) return false;
        ++sent;
        return true;
    }
};

// Core 0, inside the existing publication lock. Discard partial windows on
// mode or link changes. Core 1 handles framing and writes outside the lock.
static void captureEscStats(uint32_t now, bool enabled) {
    static tl_esc_counts_t previous[TL_NUM_THRUSTERS]{};
    static uint32_t start_ms = 0;
    static bool started = false;
    if (!enabled) {
        started = false;
        s_edt_window = {};
        s_sh.esc_stats.window_ms = 0;
        return;
    }
    const uint32_t elapsed = now - start_ms;
    if (started && elapsed < TL_ESC_WINDOW_MS) return;
    for (int i = 0; i < TL_NUM_THRUSTERS; ++i)
        s_sh.esc_stats.counts[i] = escDelta(i, previous[i]);
    s_sh.esc_stats.window_ms = started && elapsed <= TL_ESC_MAX_WINDOW_MS ? elapsed : 0;
    s_sh.esc_stats.uptime_ms = now;
    s_sh.edt = s_edt_window;
    s_sh.edt.uptime_ms = now;
    s_edt_window = {};
    start_ms = now;
    started = true;
}

static tl_cfg_t s_pending_cfg{};
static bool s_config_pending = false;
static volatile uint32_t s_config_rejected = 0;

static void acceptConfig(const tl_cfg_t& cfg) {
    if (cfg.crc != tl_cfg_crc(&cfg) || !rpm_config_valid(cfg)) {
        ++s_config_rejected;
        return;
    }
    mutex_enter_blocking(&s_mtx);
    s_pending_cfg = cfg;
    s_config_pending = true;
    mutex_exit(&s_mtx);
}

// Map our protocol raw DShot value (0 stop | 48..2047 in 3D bands) -> the
// library's sendThrottle() range (0 stop | 1..2000, it internally adds 47).
static inline uint16_t rawToThrottle(int16_t d) {
    if (d <= 0) return 0;                 // stop
    if (d < 48)   d = 48;
    if (d > 2047) d = 2047;
    int v = (int)d - 47;                  // library re-adds 47 -> original DShot cmd
    if (v < 1)    v = 1;
    if (v > 2000) v = 2000;
    return (uint16_t)v;
}

// Direction is inferred from low-speed eRPM plus the applied command. Command edges
// and sample gaps invalidate it. Unknown samples carry positive magnitude.
static const int32_t RPM_SIGN_FLIP_MAX = 60;      // below this the prop may have reversed
static int8_t s_rpm_sign[TL_NUM_THRUSTERS] = {1}; // last reported sign, per motor
static int8_t s_direction_cmd[TL_NUM_THRUSTERS] = {0};
static bool s_rpm_known[TL_NUM_THRUSTERS] = {false};
static bool s_rpm_reversing[TL_NUM_THRUSTERS] = {false};

static void setRpmDirection(int idx, int8_t want) {
    if (want != s_direction_cmd[idx]) {
        s_rpm_reversing[idx] = want && s_direction_cmd[idx] && want != s_direction_cmd[idx];
        s_rpm_known[idx] = false;
        s_rpm_sample_us[idx] = 0;
        s_direction_cmd[idx] = want;
    }
}

static inline int16_t signedRpm(int idx, int dir, uint32_t erpm) {
    int32_t mag = (int32_t)(erpm / THR_POLE_PAIRS);
    if (mag > 32000) mag = 32000;
    if (!s_rpm_sample_us[idx] || micros() - s_rpm_sample_us[idx] >= RPM_FEEDBACK_TIMEOUT_US)
        s_rpm_known[idx] = false;
    const int8_t want = dir < 0 ? -1 : (dir > 0 ? 1 : 0);
    setRpmDirection(idx, want);
    if (want && mag < RPM_SIGN_FLIP_MAX) {
        if (!s_rpm_known[idx]) s_rpm_sample_us[idx] = 0;
        s_rpm_sign[idx] = want;
        s_rpm_known[idx] = true;
        s_rpm_reversing[idx] = false;
    }
    return s_rpm_known[idx] && s_rpm_sign[idx] < 0 ? (int16_t)(-mag) : (int16_t)mag;
}

// A signed throttle level (-1..1) -> raw DShot 3D value (0 | 48..2047), 1048 = neutral.
// BOTH bands run low->high WITHIN themselves: forward 1049 (min) .. 2047 (max), reverse
// 48 (min) .. 1047 (max) — the reverse band is NOT mirrored about the 1048 neutral gap.
// Mapping reverse backwards makes a hair of negative demand ~full reverse from standstill:
// the ESC stalls, the loop backs off, and it slams again -> wobble, never a real spin.
static inline int16_t levelToDshotRaw(float lv) {
    if (lv >  1.0f) lv =  1.0f;
    if (lv < -1.0f) lv = -1.0f;
    if (lv > -0.003f && lv < 0.003f) return 1048;             // neutral / stop
    if (lv > 0.0f) return (int16_t)(1049.0f + lv * (2047.0f - 1049.0f));   // fwd: 1049..2047
    return (int16_t)(48.0f - lv * (1047.0f - 48.0f));                      // rev: 48..1047 (lv<0)
}

static bool rpmFeedbackFresh(int motor, uint32_t now_us) {
    return s_rpm_sample_us[motor] && now_us - s_rpm_sample_us[motor] < RPM_FEEDBACK_TIMEOUT_US;
}

static void observeRpm(int motor, float measurement, uint32_t now_us) {
    const bool continuous = rpmFeedbackFresh(motor, now_us);
    s_rpm_interval_us[motor] = continuous ? now_us - s_rpm_sample_us[motor] : 0;
    s_filt_rpm[motor] = continuous ? s_filt_rpm[motor] + g_rpm_filt * (measurement - s_filt_rpm[motor])
                                 : measurement;
    s_rpm_sample_us[motor] = now_us;
    s_rpm_new[motor] = true;
}

static float shapeRpmLevel(float level, float previous, int16_t target) {
    level = constrain(level, -1.0f, 1.0f);
    if (g_rpm_slew > 0.0f)
        level = constrain(level, previous - g_rpm_slew, previous + g_rpm_slew);
    if (g_rpm_spin_min > 0.0f && fabsf(level) < g_rpm_spin_min)
        level = target < 0 ? -g_rpm_spin_min : g_rpm_spin_min;
    return level;
}

static float rpmLevel(int motor, int16_t target, uint32_t now_us) {
    const bool feedback = s_rpm_known[motor] && rpmFeedbackFresh(motor, now_us);
    if (!g_rpm_loop || !feedback) s_integ[motor] = 0;
    const float error = feedback ? ((float)target - s_filt_rpm[motor]) / g_rpm_max : 0;
    const float base = g_rpm_ff_a * target + (g_rpm_loop ? g_rpm_kp * error : 0);
    if (g_rpm_loop && feedback && s_rpm_new[motor]) {
        // Preserve Ki's per-output-cycle units without integrating a held sample.
        const float increment = g_rpm_ki * error * ((float)s_rpm_interval_us[motor] / OUT_PERIOD_US);
        const float candidate = constrain(s_integ[motor] + increment, -1.0f, 1.0f);
        const float requested = base + candidate;
        const float delivered = shapeRpmLevel(requested, s_prev_lvl[motor], target);
        if ((requested - delivered) * increment > 0)
            s_integ[motor] = constrain(delivered - base, fminf(s_integ[motor], candidate),
                                      fmaxf(s_integ[motor], candidate));
        else s_integ[motor] = candidate;
    }
    s_rpm_new[motor] = false;
    return shapeRpmLevel(base + s_integ[motor], s_prev_lvl[motor], target);
}

// Driver recreation resets pin policy even if the frame stays the same.
static bool s_pins_configured = false;
static uint8_t s_pin_mask = 0;

// Even a DShot stop requests a reply on the bidirectional backend. Release
// the output enable on unused pads in both modes. Do not drive against an
// external pull-up. Keep the physical pin and state-machine order unchanged.
static void selectDshotPad(uint8_t pin, bool active, bool bidir) {
    if (!active) {
        gpio_set_oeover(pin, GPIO_OVERRIDE_LOW);
        // gpio_init sets SIO direction to input before selecting SIO. The
        // function change clears overrides, so lock OE off again afterwards.
        gpio_init(pin);
        gpio_set_oeover(pin, GPIO_OVERRIDE_LOW);
        // RP2350-E9 on A2: an enabled input can source more current than
        // the pull-down sinks. gpio_init above re-enables the input buffer.
        gpio_set_input_enabled(pin, false);
        gpio_put(pin, true);  // high latch like the isolated probe, never driven
        gpio_pull_down(pin);
    } else {
        // Reconnect a parked pad when its existing driver becomes active again.
        bool use_pio0 = pin < DSHOT_PIN[4];
#ifdef SROT_M1_GP13
        // Bidirectional M1 still owns PIO0. X4 uses the physical PIO1 group.
        if (bidir && pin == DSHOT_PIN[0]) use_pio0 = true;
#endif
        pio_gpio_init(use_pio0 ? pio0 : pio1, pin);
        gpio_set_input_enabled(pin, true);
        gpio_set_pulls(pin, bidir, false);
        gpio_set_oeover(pin, GPIO_OVERRIDE_NORMAL);
    }
}

// Driver recreation is gated on disarm by the caller. Constructors select
// PIO and immediately drive the pin, clearing any earlier OE override.
static uint8_t s_driver_mask = 0;
static void initDrivers(bool bidir, uint8_t mask) {
#ifdef SROT_M1_GP13
    // Reject other frames before any constructor can claim the spare pad.
    if (mask != 0x7f) mask = 0;
#endif
    for (int i = 0; i < TL_NUM_THRUSTERS; ++i) {
        s_rpm_sample_us[i] = s_rpm_interval_us[i] = 0;
        s_raw_stamp_us[i] = 0;
        s_rpm_new[i] = false;
        s_rpm_known[i] = s_rpm_reversing[i] = false;
        s_direction_cmd[i] = 0;
        s_integ[i] = s_prev_lvl[i] = s_filt_rpm[i] = 0;
    }
    for (int i = 0; i < TL_NUM_THRUSTERS; i++) if (s_esc[i])  { delete s_esc[i];  s_esc[i]  = nullptr; }
    for (int g = 0; g < 2; g++)               if (s_esc4[g]) { delete s_esc4[g]; s_esc4[g] = nullptr; }
    for (int i = 0; i < TL_NUM_THRUSTERS; ++i) {
        if (!(mask & (1u << i))) selectDshotPad(DSHOT_PIN[i], false, bidir);
        else if (bidir) s_esc[i] = new BidirDShotX1(DSHOT_PIN[i], DSHOT_SPEED_KBAUD, i < 4 ? pio0 : pio1);
    }
    if (!bidir) {
#ifdef SROT_M1_GP13
        if (mask) {
            s_esc4[0] = new DShotX4(7, 3, DSHOT_SPEED_KBAUD, pio0);
            s_esc4[1] = new DShotX4(10, 4, DSHOT_SPEED_KBAUD, pio1);
        }
#else
        // Frame masks are contiguous from M1. X4 still consumes four packed
        // lanes, but its pin count limits which pads actually become outputs.
        for (int g = 0; g < 2; ++g) {
            const int base = g * 4;
            int width = 0;
            while (width < 4 && (mask & (1u << (base + width)))) ++width;
            if (width) s_esc4[g] = new DShotX4(DSHOT_PIN[base], width, DSHOT_SPEED_KBAUD, g ? pio1 : pio0);
        }
#endif
    }
    s_driver_mask = mask;
    s_bidir = bidir;
    s_pins_configured = false;
}

// Only core 0 can latch maintenance. Reboot is the only way back to DShot.
static std::atomic<bool> servicing{false};
static bool usbQuiet = false;
static uint32_t lastMspMs = 0;

static bool canService() {
    mutex_enter_blocking(&s_mtx);
    const uint8_t flags = s_sh.flags;
    const uint8_t mask = s_sh.active_mask;
    const uint32_t stamp = s_last_cmd_ms;
    mutex_exit(&s_mtx);
    return stamp && millis() - stamp < LINK_TIMEOUT_MS && mask == 0x7f &&
           !(flags & (TL_FLAG_ARMED | TL_FLAG_BEEP));
}

static bool claimEscPins() {
    static_assert(NUM_ESC == 7, "Only the seven vehicle ESCs are exposed");
    for (unsigned i=0; i<NUM_ESC; ++i) if (ESC_PIN[i] != DSHOT_PIN[i]) return false;
    if (!canService()) return false;
    servicing.store(true);
    // Both DShot backends own these PIO blocks. Stop every state machine
    // before switching any pad to SIO. Only logical M1..7 enter 4-way.
    pio_set_sm_mask_enabled(pio0, 0x0f, false);
    pio_set_sm_mask_enabled(pio1, 0x0f, false);
    for (uint8_t pin : DSHOT_PIN) {
#ifdef SROT_M1_GP13
        if (pin == 6) continue;  // retain the output override and disabled input
#endif
        gpio_init(pin);
        // Keep the unused pad clear of E9.
        if (pin == DSHOT_PIN[7]) gpio_set_input_enabled(pin, false);
        gpio_set_outover(pin, GPIO_OVERRIDE_NORMAL);
        gpio_set_inover(pin, GPIO_OVERRIDE_NORMAL);
        gpio_set_oeover(pin, GPIO_OVERRIDE_NORMAL);
        gpio_pull_down(pin);
    }
    // Withhold the host ACK until the old ESP32 telemetry lease has expired.
    // A concurrent arm request or loss of commands must never grant access.
    const uint32_t start = millis();
    while (millis() - start < 550) {
        rp2040.wdt_reset();
        if (!canService()) return false;
        delay(1);
    }
    return true;
}

static void serviceUsb() {
    rp2040.wdt_reset();
    process_serial();
    if (!Enable4Way) {
        // InterfaceExit was acknowledged, or admission lost the disarm race.
        // Do not replay any UART commands received during the session.
        delay(40);
        watchdog_reboot(0, 0, 1);
        while (true) tight_loop_contents();
    }
}

// ================= core0: DShot output + eRPM telemetry ======================
// Save the pre-command GP13 state for the disarmed USB diagnostics.
static uint32_t bootCtrl13, bootStatus13, bootPad13;
// A passthrough session that connects to an ESC and ends without restarting it
// leaves that ESC in its bootloader's command loop. The loop has no timeout and
// DShot cannot end it, so the thruster stays silent until its power is cycled.
// Every Pico reboot ends such a session, so restart every ESC here, before the
// first DShot frame. Three frames, in case one lands inside a half-read command.
// A running ESC, or one already waiting for a connection, ignores them.
static void restartEscsAtBoot() {
#ifdef SROT_M1_GP13
    selectDshotPad(6, false, false);  // parked even during the seven boot restarts
#endif
    for (uint8_t esc = 0; esc < NUM_ESC; ++esc) {
        bbInit(ESC_PIN[esc]);
        selectEsc(esc);
        delay(2);
        for (int frame = 0; frame < 3; ++frame) {
            uint8_t restart[2] = {RestartBootloader, 0};
            SendESC(restart, 2);
            delay(3);
        }
        selectDshotPad(ESC_PIN[esc], false, false);
    }
}

void setup() {
    Serial.begin(115200);                          // USB debug
    pinMode(PIN_ESTOP, INPUT_PULLDOWN);            // floats LOW = run; ESP32 HIGH = stop
    restartEscsAtBoot();
    initDrivers(true, 0);                          // input only until the first command mask
    bootCtrl13 = io_bank0_hw->io[13].ctrl;
    bootStatus13 = io_bank0_hw->io[13].status;
    bootPad13 = pads_bank0_hw->io[13];
    rp2040.wdt_begin(250);                          // 250 ms hardware watchdog (margin vs a
                                                    // loop() spike spuriously resetting the Pico
                                                    // → a "SILENT" link gap. Still << the ESP32's
                                                    // 500 ms link timeout.)
}

void loop() {
    if (servicing.load()) { serviceUsb(); return; }
    // Run the output + telemetry + control loop at a FIXED cadence. This used to free-run,
    // which (a) gave the ESC no time to answer before we read telemetry and (b) left
    // g_rpm_ki ("integral step per cycle") without a defined meaning. The period doubles as
    // the ESC's reply window, since telemetry is read at the top of the next cycle.
    static uint32_t next_out_us = 0;
    if ((int32_t)(micros() - next_out_us) < 0) { rp2040.wdt_reset(); return; }
    next_out_us = micros() + OUT_PERIOD_US;

    // Snapshot the latest command.
    int16_t cmd[TL_NUM_THRUSTERS];
    uint8_t flags, active_mask;
    mutex_enter_blocking(&s_mtx);
    memcpy(cmd, s_sh.cmd, sizeof(cmd));
    flags = s_sh.flags;
    active_mask = s_sh.active_mask;
    if (s_config_pending) {
        g_rpm_kp = s_pending_cfg.kp; g_rpm_ki = s_pending_cfg.ki;
        g_rpm_ff_a = s_pending_cfg.ff_a; g_rpm_idle = s_pending_cfg.idle_rpm;
        g_rpm_filt = s_pending_cfg.filt; g_rpm_slew = s_pending_cfg.slew;
        g_rpm_loop = s_pending_cfg.loop_mode; s_desired_bidir = s_pending_cfg.dshot_bidir;
        g_rpm_max = s_pending_cfg.max_rpm;
        g_rpm_spin_min = s_pending_cfg.spin_min; g_rpm_min_target = s_pending_cfg.min_target_rpm;
        s_config_pending = false;
    }
    mutex_exit(&s_mtx);

    // Snapshot the other core's stamp before sampling its age.
    const uint32_t last_cmd_ms = s_last_cmd_ms;
    uint32_t now = millis();
    bool link_ok  = (now - last_cmd_ms) < LINK_TIMEOUT_MS && last_cmd_ms != 0;
    bool estop    = (digitalRead(PIN_ESTOP) == HIGH) || (flags & TL_FLAG_ESTOP);
    bool armed    = (flags & TL_FLAG_ARMED) && link_ok && !estop;
    bool rpm_mode = (flags & TL_FLAG_MODE_RPM);
    if (Serial.available()) {
        if (!link_ok || (flags & (TL_FLAG_ARMED | TL_FLAG_BEEP))) {
            for (int budget = 64; budget && Serial.available(); --budget) Serial.read();
        } else if (process_serial(claimEscPins)) {
            lastMspMs = millis();
            usbQuiet = true;
            if (servicing.load()) return;
        }
    }
    if (usbQuiet && millis() - lastMspMs > 10000) usbQuiet = false;
    // Latch a beacon-beep request (rising edge, disarmed only) into a short window.
    bool beep_flag = (flags & TL_FLAG_BEEP);
    if (beep_flag && !s_beep_prev && !armed) s_beep_end_ms = now + 140;
    s_beep_prev = beep_flag;
    bool beeping = (now < s_beep_end_ms) && !armed;

    // Apply a DSHOT_BIDIR mode switch only while DISARMED (recreates the PIO drivers —
    // never mid-flight). The user picks the mode in Bondor; it arrives via the cfg frame.
    // A recovering Pico may first hear an already armed peer. Allow the
    // initial allocation, then defer any expansion or mode change to disarm.
    if ((!s_driver_mask && active_mask) ||
        (!armed && (active_mask != s_driver_mask || bool(s_desired_bidir) != s_bidir))) {
        initDrivers(armed ? s_bidir : bool(s_desired_bidir), active_mask);
    }
    active_mask &= s_driver_mask;

    static ThrusterStartupNeutral startup_neutral;
    static bool previously_armed = false, output_seen = false;
    static uint32_t last_output_ms = 0;
    const uint32_t neutral_now = millis();
    if ((previously_armed && !armed) ||
        (output_seen && neutral_now - last_output_ms >= TL_OUTPUT_GAP_MS))
        startup_neutral.ready(false, neutral_now);
    const bool startup_ready = startup_neutral.ready(active_mask != 0 && !beeping, neutral_now);
    const bool starting = armed && !startup_ready;
    previously_armed = armed;
    last_output_ms = neutral_now;
    output_seen = true;

    int16_t rpm[TL_NUM_THRUSTERS];
    uint8_t status[TL_NUM_THRUSTERS];
    uint8_t fault = 0;

    // ---- decide the raw DShot 3D value per channel (mode-independent) ----
    int16_t rv[TL_NUM_THRUSTERS];       // 3D DShot raw: 0 stop | 48..2047 | -1 = beacon
    int     dr[TL_NUM_THRUSTERS];       // commanded direction (telemetry sign)
    for (int i = 0; i < TL_NUM_THRUSTERS; i++) {
        if (!(active_mask & (1u << i))) {
            rv[i] = 0; dr[i] = 0; s_nospin_ms[i] = 0;
            s_integ[i] = s_prev_lvl[i] = 0; s_rpm_new[i] = false;
            continue;
        }
        if (beeping) {
            rv[i] = -1; dr[i] = 1; s_nospin_ms[i] = 0;
            s_integ[i] = s_prev_lvl[i] = 0; s_rpm_new[i] = false;
            continue;
        }
        int16_t rawval;
        int     dir;
        if (!armed) {                                   // disarm/link-loss/estop -> stop
            rawval = 0; dir = 0; s_integ[i] = s_prev_lvl[i] = 0; s_rpm_new[i] = false;
        } else if (starting) {
            rawval = 1048; dir = 0; s_integ[i] = s_prev_lvl[i] = 0; s_rpm_new[i] = false;
        } else if (rpm_mode) {                          // Stage 2: FF + PI + dynamic idle + slew
            int16_t target = cmd[i];                    // signed target RPM
            bool centred = (fabsf((float)target) < g_rpm_min_target);
            if (centred && g_rpm_idle >= 1.0f) target = (int16_t)g_rpm_idle;   // dynamic idle (fwd)
            if (centred && g_rpm_idle < 1.0f) {
                rawval = 1048; dir = 0; s_integ[i] = s_prev_lvl[i] = 0; s_rpm_new[i] = false;
            } else {
                const float lvl = rpmLevel(i, target, micros());
                s_prev_lvl[i] = lvl;
                rawval = levelToDshotRaw(lvl);
                // Sign the telemetry by the direction we are ACTUALLY driving (lvl), not
                // by the target. When the PI drives lvl negative to brake a positive
                // target, the ESC really does run in reverse — labelling that measurement
                // positive made the error grow instead of shrink, i.e. a runaway.
                dir = (lvl < 0.0f) ? -1 : 1;
            }
        } else {                                        // Stage 1: raw DShot passthrough
            s_integ[i] = s_prev_lvl[i] = 0; s_rpm_new[i] = false;
            rawval = cmd[i];
            dir = rawval == 0 || rawval == 1048 ? 0 : ((rawval >= 48 && rawval <= 1047) ? -1 : 1);
        }
        // 1048 is the Hengla link's logical neutral. Some installed ESCs
        // start on that boundary value; DShot motor-stop is unambiguously 0.
        rv[i] = rawval == 1048 ? 0 : rawval;
        dr[i] = dir;
    }

    // ---- output + telemetry, per mode ----
    static EdtEnable edt_enable[TL_NUM_THRUSTERS];
    const uint8_t changed = s_pins_configured ? uint8_t(active_mask ^ s_pin_mask) : 0xff;
    if (changed) {
        for (int i = 0; i < TL_NUM_THRUSTERS; ++i) {
            if (!(changed & (1u << i))) continue;
            selectDshotPad(DSHOT_PIN[i], active_mask & (1u << i), s_bidir);
            s_last_tlm_ms[i] = s_raw_magnitude[i] = s_raw_sequence[i] = 0;
            s_raw_stamp_us[i] = 0;
            s_rpm_sample_us[i] = s_rpm_interval_us[i] = 0;
            s_direction_cmd[i] = s_prev_dir[i] = 0;
            s_rpm_known[i] = s_rpm_reversing[i] = s_rpm_new[i] = false;
            s_filt_rpm[i] = 0;
            edt_enable[i] = {};
        }
        s_pins_configured = true;
        s_pin_mask = active_mask;
    }
    if (s_bidir) {
        for (int i = 0; i < TL_NUM_THRUSTERS; i++) {
            status[i] = 0;

            // ---- 1. READ the answer to the frame we sent LAST cycle ----------------
            // This MUST come before this cycle's send: the ESC only begins replying ~30 us
            // after the frame ends, so reading straight after a send always yields
            // NO_PACKET and the ESC would never be seen as present.
            // "ESC is answering" and "we got an RPM" are different things — any valid
            // frame type proves the ESC is alive (Bluejay interleaves Extended DShot
            // Telemetry frames), but only ERPM updates the measured speed.
            const uint8_t bit = 1u << i;
            if (!(active_mask & bit)) {
                // One unavailable slot maintains the equal poll totals checked
                // by the peer. No FIFO read, speed/EDT update or stop request.
                ++s_tc_none[i];
                rpm[i] = 0;
                continue;
            }
            uint32_t tval = 0;
            const auto received = s_esc[i]->getTelemetryPacket(&tval);
            // Drain any old FIFO word on reactivation. The first command for
            // this mask has not gone out yet, so there cannot be a reply.
            const auto packet = (changed & bit) ? BidirDshotTelemetryType::NO_PACKET : received;
            const bool request_edt = link_ok && (flags & TL_FLAG_EDT) && (active_mask & bit);
            if (request_edt) {
                if (packet == BidirDshotTelemetryType::VOLTAGE) {
                    s_edt_window.voltage_qv[i] = tval;
                    s_edt_window.voltage_valid |= bit;
                } else if (packet == BidirDshotTelemetryType::TEMPERATURE) {
                    s_edt_window.temperature_c[i] = tval;
                    s_edt_window.temperature_valid |= bit;
                } else if (packet == BidirDshotTelemetryType::STATUS) {
                    s_edt_window.status[i] = tval;
                    s_edt_window.status_valid |= bit;
                }
            }
            switch (packet) {
            case BidirDshotTelemetryType::ERPM: {
                s_raw_magnitude[i] = (uint16_t)min(tval / THR_POLE_PAIRS, (uint32_t)32000);
                ++s_raw_sequence[i];
                s_raw_stamp_us[i] = time_us_64();
                int16_t meas = signedRpm(i, s_prev_dir[i], tval);   // sign from the frame it answers
                observeRpm(i, meas, micros());
                status[i] |= TL_ST_RPM_VALID;
                s_last_tlm_ms[i] = now;
                s_tc_erpm[i]++;
                break;
            }
            case BidirDshotTelemetryType::VOLTAGE:
            case BidirDshotTelemetryType::CURRENT:
            case BidirDshotTelemetryType::TEMPERATURE:
            case BidirDshotTelemetryType::STATUS:
            case BidirDshotTelemetryType::STRESS:
            case BidirDshotTelemetryType::DEBUG_FRAME_1:
            case BidirDshotTelemetryType::DEBUG_FRAME_2:
                s_last_tlm_ms[i] = now;                 // not RPM, but the ESC IS answering
                s_tc_edt[i]++;
                break;
            case BidirDshotTelemetryType::CHECKSUM_ERROR:
                s_tc_crc[i]++;                          // answered but corrupt — don't trust it
                break;
            default:                                    // NO_PACKET / OTHER_VALUE
                s_tc_none[i]++;
                break;
            }
            setRpmDirection(i, rv[i] == -1 ? 0 : dr[i]);
            rpm[i] = s_rpm_known[i] ? (int16_t)s_filt_rpm[i] : (int16_t)fabsf(s_filt_rpm[i]);

            // ---- 2. SEND this cycle's frame ---------------------------------------
            const bool answering = s_last_tlm_ms[i] && now - s_last_tlm_ms[i] < PRESENT_TIMEOUT_MS;
            const bool enable = edt_enable[i].next(now, request_edt && answering,
                !(flags & (TL_FLAG_ARMED | TL_FLAG_BEEP)) && !estop && !beeping && rv[i] == 0);
            if (rv[i] == -1) {                          // beacon chirp
                s_esc[i]->sendRaw11Bit(BEACON_CMD);
                s_prev_dir[i] = 1;
                continue;
            }
            if (enable) {
                // sendRaw11Bit appends the telemetry request bit. Volatile only.
                s_esc[i]->sendRaw11Bit(13);
                rv[i] = 13; // report the actual wire command on the debug console
            } else {
                s_esc[i]->sendThrottle(rawToThrottle(rv[i]));
            }
            s_prev_dir[i] = dr[i];

            bool present = answering;
            if (present) status[i] |= TL_ST_PRESENT;
            else {
                // s_filt_rpm only moves when an eRPM frame arrives, so a silent ESC would
                // otherwise keep reporting its last value forever ("rpm=182" for a motor we
                // have heard nothing from). Unknown must read as 0, not as stale data.
                s_filt_rpm[i] = 0.0f;
                rpm[i] = 0;
            }
            status[i] |= TL_ST_DIR_TRACKED;
            if (s_rpm_known[i] && rpmFeedbackFresh(i, micros())) status[i] |= TL_ST_DIR_KNOWN;
            if (s_rpm_reversing[i]) status[i] |= TL_ST_REVERSING;
            if (armed && rpm_mode && g_rpm_loop && (!s_rpm_known[i] || !rpmFeedbackFresh(i, micros())))
                status[i] |= TL_ST_WARNING;
            // fault: PRESENT but commanded to spin and effectively stopped.
            const float meas_mag = fabsf(s_filt_rpm[i]);
            // "Commanded" must mean REAL thrust, not merely off-neutral: while
            // stabilising, the mixer hands out tiny corrections that are below the ESC's
            // break-away, and calling those a stall produced constant false alarms.
            // Each band's magnitude grows from its own minimum, including reverse.
            const int16_t STALL_MARGIN = 60;    // ~6% of a band
            int16_t command_magnitude = 0;
            if (rv[i] >= 1049 && rv[i] <= 2047) command_magnitude = rv[i] - 1049;
            else if (rv[i] >= 48 && rv[i] <= 1047) command_magnitude = rv[i] - 48;
            const bool commanded = armed && present && rpmFeedbackFresh(i, micros()) &&
                                   command_magnitude >= STALL_MARGIN;
            if (commanded && meas_mag < RPM_FAULT_RPM) {
                if (s_nospin_ms[i] == 0) s_nospin_ms[i] = now;
                else if (now - s_nospin_ms[i] > RPM_FAULT_MS) { fault |= (1 << i); status[i] |= TL_ST_ALERT; }
            } else {
                s_nospin_ms[i] = 0;
            }
        }
    } else {
        for (auto& channel : edt_enable) channel = {};
        // Normal DShot: 4 channels per PIO, NO telemetry (present stays clear → "not
        // detected" is expected here; the motor still runs). raw12 = data<<1 | telem-bit.
        for (int g = 0; g < 2; g++) {
            uint16_t raw12[4];
            for (int j = 0; j < 4; j++) {
#ifdef SROT_M1_GP13
                int16_t r = rv[X4_MOTOR[g * 4 + j]];
#else
                int16_t r = rv[g * 4 + j];
#endif
                if (r == -1) raw12[j] = (uint16_t)((BEACON_CMD << 1) | 1);    // beacon cmd (telem bit set)
                else {
                    uint16_t dv = (r <= 0) ? 0 : (uint16_t)(r < 48 ? 48 : (r > 2047 ? 2047 : r));
                    raw12[j] = (uint16_t)(dv << 1);                           // throttle (telem bit 0)
                }
            }
            if (s_esc4[g]) s_esc4[g]->sendRaw12Bit(raw12);
        }
        for (int i = 0; i < TL_NUM_THRUSTERS; i++) { rpm[i] = 0; status[i] = TL_ST_DIR_TRACKED; s_nospin_ms[i] = 0; }
    }

    if (!startup_ready) {
        for (int i = 0; i < TL_NUM_THRUSTERS; ++i)
            if (active_mask & (1u << i)) status[i] |= TL_ST_STARTING;
    }

    // Publish telemetry for core1 to send.
    mutex_enter_blocking(&s_mtx);
    memcpy(s_sh.rpm, rpm, sizeof(rpm));
    memcpy(s_sh.status, status, sizeof(status));
    for (int i = 0; i < TL_NUM_THRUSTERS; ++i) {
        s_sh.raw_magnitude[i] = s_raw_magnitude[i];
        s_sh.raw_sequence[i] = s_raw_sequence[i];
        s_sh.raw_stamp_us[i] = s_raw_stamp_us[i];
        s_sh.direction[i] = s_rpm_known[i] ? s_rpm_sign[i] : 0;
    }
    s_sh.fault_mask = fault;
    captureEscStats(now, !changed && s_bidir && link_ok && (flags & TL_FLAG_ESC_STATS));
    mutex_exit(&s_mtx);

    // --- USB debug (~2 Hz): open the Pico's USB serial @115200. Reading it:
    //     bidir=0        -> normal DShot, NO telemetry exists; "not detected" is expected.
    //                       Set the DSHOT_BIDIR param to 1 (applied while disarmed).
    //     e=<n>          -> eRPM frames decoded. Non-zero = everything works.
    //     d=<n>          -> Extended DShot Telemetry frames (ESC alive, just not RPM).
    //     c=<n>          -> replies arriving but failing checksum: signal integrity.
    //     n=<n> only     -> nothing coming back at all: wiring / common ground / ESC power.
    //     pres=1 rpm=0 with no motor attached is the correct healthy bench result. ---
    static uint32_t dbg_ms = 0;
    static tl_esc_counts_t debug_previous[TL_NUM_THRUSTERS]{};
    static char dbg_line[1024];
    static size_t dbg_size = 0, dbg_sent = 0;
    if (now - dbg_ms >= 500 && dbg_sent == dbg_size) {
        dbg_ms = now;
        dbg_size = snprintf(dbg_line, sizeof(dbg_line),
                            "link=%d armed=%d bidir=%d rpm_mode=%d loop=%d cfg_bad=%lu | ",
                            link_ok, armed, s_bidir, rpm_mode, g_rpm_loop, (unsigned long)s_config_rejected);
        dbg_sent = 0;
        for (int i = 0; i < TL_NUM_THRUSTERS; i++) {
            // cmd = what the ESP32 asked for (raw DShot in test/raw mode, target RPM in RPM
            // mode); out = the DShot value actually clocked out (-1 = beacon chirp).
            // A steady healthy `out` while the motor only judders means the firmware is
            // doing its job and the fault is in the ESC settings or motor wiring.
            const auto delta = escDelta(i, debug_previous[i]);
            const int length = snprintf(dbg_line + dbg_size, sizeof(dbg_line) - dbg_size,
                "M%d[cmd=%d out=%d rpm=%d pres=%d e=%u d=%u c=%u n=%u] ",
                i + 1, cmd[i], rv[i], rpm[i], (status[i] & TL_ST_PRESENT) ? 1 : 0,
                delta.erpm, delta.edt, delta.crc_error, delta.none);
            if (length < 0 || static_cast<size_t>(length) >= sizeof(dbg_line) - dbg_size) {
                dbg_size = 0;
                break;
            }
            dbg_size += length;
        }
#ifdef PICO_RP2350
        if (!armed && !(active_mask & 0x80) && dbg_size && dbg_size + 80 < sizeof(dbg_line)) {
            dbg_size += snprintf(dbg_line + dbg_size, sizeof(dbg_line) - dbg_size,
                "GP13boot=%08x/%08x/%08x GP13=%08x/%08x/%08x",
                unsigned(bootCtrl13), unsigned(bootStatus13), unsigned(bootPad13),
                unsigned(io_bank0_hw->io[13].ctrl), unsigned(io_bank0_hw->io[13].status),
                unsigned(pads_bank0_hw->io[13]));
        }
#endif
        if (dbg_size && dbg_size < sizeof(dbg_line)) dbg_line[dbg_size++] = '\n';
    }
    // SerialUSB::write waits up to a second if its FIFO fills. One writer sends only room available.
    if (!usbQuiet && dbg_sent < dbg_size) {
        const int room = Serial.availableForWrite();
        if (room > 0) {
            const size_t count = min(dbg_size - dbg_sent, static_cast<size_t>(room));
            dbg_sent += Serial.write(reinterpret_cast<const uint8_t*>(dbg_line + dbg_sent), count);
        }
    }

    rp2040.wdt_reset();
}

// Onboard-LED status (the Pico 2 has no power LED). Patterns:
//   solid ON      = powered, link up, ARMED
//   heartbeat     = powered, link up, disarmed  (brief blink ~1 Hz)
//   slow blink    = powered but NO link from the ESP32 (0.5 Hz)
//   fast blink    = a thruster fault is latched (5 Hz)
static void updateStatusLed() {
    uint8_t flags, fault;
    mutex_enter_blocking(&s_mtx);
    flags = s_sh.flags; fault = s_sh.fault_mask;
    mutex_exit(&s_mtx);
    const uint32_t last_cmd_ms = s_last_cmd_ms;
    uint32_t now = millis();
    bool link_ok = (now - last_cmd_ms) < LINK_TIMEOUT_MS && last_cmd_ms != 0;
    bool armed   = (flags & TL_FLAG_ARMED);

    bool on;
    if (fault)          on = (now % 200) < 100;               // fast blink 5 Hz
    else if (!link_ok)  on = (now % 2000) < 1000;             // slow blink 0.5 Hz
    else if (armed)     on = true;                            // solid
    else                on = (now % 1000) < 80;               // heartbeat
    digitalWrite(PIN_STATUS_LED, on ? HIGH : LOW);
}

// ================= core1: UART link to the ESP32 =============================
void setup1() {
    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, HIGH);             // ON at boot = powered
    // The earlephilhower default Serial1 FIFO is only 32 B — at 1 Mbaud that overflows in
    // ~160 us, so any loop1() delay (mutex wait / blocking reply write) dropped commands →
    // the Pico stopped replying → ESP32 saw a telemetry gap ("link restored" flap). 1024 B
    // RX + TX gives plenty of headroom. Must be set BEFORE begin().
    Serial1.setFIFOSize(1024);
    Serial1.begin(LINK_BAUD);                       // GP0 = TX, GP1 = RX
}

extern "C" const uint32_t __pico_build_note[];

// SerialUART reports 0/1 writability. Whole-frame writes stay on comms core 1.
static void sendBuildIdentity(uint32_t now, bool requested = false) {
    static uint32_t last_identity_ms = 0;
    if (now - last_identity_ms < (requested ? 200u : 1000u) || Serial1.availableForWrite() <= 0) return;
    tl_identity_t identity{};
    identity.magic0 = TL_MAGIC_TLM_0;
    identity.magic1 = TL_MAGIC_ID_1;
    if (__pico_build_note[0] == 4 && __pico_build_note[1] == 20 &&
        __pico_build_note[2] == 3 && __pico_build_note[3] == 0x00554E47) {
        identity.schema = TL_ID_SCHEMA;
        identity.protocol_rev = TL_PROTOCOL_REV;
        identity.target = 2;
        identity.backend = 1;
        memcpy(identity.build_id, __pico_build_note + 4, sizeof(identity.build_id));
    }
    identity.uptime_ms = now;
    identity.crc = tl_identity_crc(&identity);
    if (Serial1.write((const uint8_t*)&identity, sizeof(identity)) == sizeof(identity))
        last_identity_ms = now;
}

static void sendRpmEvidence(uint32_t now) {
    static uint32_t last_evidence_ms = 0;
    if (now - last_evidence_ms < 20 || Serial1.availableForWrite() <= 0) return;
    tl_rpm_evidence_t frame{};
    uint64_t stamp_us[TL_NUM_THRUSTERS];
    frame.magic0 = TL_MAGIC_TLM_0;
    frame.magic1 = TL_MAGIC_RPM_1;
    frame.schema = TL_RPM_SCHEMA;
    mutex_enter_blocking(&s_mtx);
    for (int i = 0; i < TL_NUM_THRUSTERS; ++i) {
        if (!(s_sh.active_mask & (1u << i))) {
            stamp_us[i] = 0;
            continue;
        }
        frame.sample[i].magnitude = s_sh.raw_magnitude[i];
        frame.sample[i].sequence = s_sh.raw_sequence[i];
        frame.sample[i].direction = s_sh.direction[i];
        frame.sample[i].flags = s_sh.status[i] & (TL_ST_DIR_TRACKED | TL_ST_DIR_KNOWN | TL_ST_REVERSING);
        stamp_us[i] = s_sh.raw_stamp_us[i];
    }
    mutex_exit(&s_mtx);
    frame.boot_us = time_us_64();
    for (int i = 0; i < TL_NUM_THRUSTERS; ++i) {
        const uint64_t age = stamp_us[i] ? frame.boot_us - stamp_us[i] : UINT64_MAX;
        frame.sample[i].age_us = age < UINT32_MAX ? (uint32_t)age : UINT32_MAX;
        if (age < RPM_FEEDBACK_TIMEOUT_US) frame.sample[i].flags |= TL_ST_RPM_VALID;
        else {
            frame.sample[i].flags &= ~TL_ST_DIR_KNOWN;
            frame.sample[i].direction = 0;
        }
    }
    frame.crc = tl_rpm_evidence_crc(&frame);
    if (Serial1.write((const uint8_t*)&frame, sizeof(frame)) == sizeof(frame))
        last_evidence_ms = now;
}

// Lowest priority on the link. At 1 Mbaud a frame takes 750 us. Skip
// expired observations and wait for space after the regular telemetry.
static void sendEscStats(uint32_t now, tl_esc_stats_t& pending) {
    if (!pending.window_ms) return;
    if (now - pending.uptime_ms >= TL_ESC_SEND_MS) {
        pending.window_ms = 0;
        return;
    }
    if (Serial1.availableForWrite() <= 0) return;
    pending.magic0 = TL_MAGIC_TLM_0;
    pending.magic1 = TL_MAGIC_ESC_1;
    pending.schema = TL_ESC_SCHEMA;
    pending.crc = tl_esc_stats_crc(&pending);
    if (Serial1.write((const uint8_t*)&pending, sizeof(pending)) == sizeof(pending))
        pending.window_ms = 0;
}

static void sendEdt(uint32_t now, tl_edt_t& frame) {
    if (!(frame.voltage_valid | frame.temperature_valid | frame.status_valid)) return;
    if (now - frame.uptime_ms >= TL_ESC_SEND_MS) { frame = {}; return; }
    if (Serial1.availableForWrite() <= 0) return;
    frame.magic0 = TL_MAGIC_TLM_0;
    frame.magic1 = TL_MAGIC_EDT_1;
    frame.schema = TL_EDT_SCHEMA;
    frame.crc = tl_edt_crc(&frame);
    if (Serial1.write((const uint8_t*)&frame, sizeof(frame)) == sizeof(frame)) frame = {};
}

void loop1() {
    static const uint16_t BUFCAP = sizeof(tl_cmd_t) > sizeof(tl_cfg_t) ? sizeof(tl_cmd_t)
                                                                       : sizeof(tl_cfg_t);
    static uint8_t  buf[BUFCAP];
    static uint16_t idx = 0;
    static uint16_t expect = 0;      // frame length once the type is known
    static bool     is_cfg = false;  // cmd (0x55) vs cfg (0x57) frame
    static uint32_t last_tlm_ms = 0;
    static tl_esc_stats_t pending_stats{};
    static tl_edt_t pending_edt{};

    updateStatusLed();

    // --- Read commands + config (no reply here). Both frames share magic0=0xAA; the 2nd
    //     magic byte selects type + length (cmd 0x55, cfg 0x57). ---
    while (Serial1.available()) {
        uint8_t b = (uint8_t)Serial1.read();
        if (idx == 0)      { if (b == TL_MAGIC_CMD_0) buf[idx++] = b; }   // 0xAA (both types)
        else if (idx == 1) {
            if      (b == TL_MAGIC_CMD_1) { buf[idx++] = b; expect = sizeof(tl_cmd_t); is_cfg = false; }
            else if (b == TL_MAGIC_CFG_1) { buf[idx++] = b; expect = sizeof(tl_cfg_t); is_cfg = true;  }
            else idx = 0;
        } else {
            buf[idx++] = b;
            if (idx >= expect) {
                idx = 0;
                if (!is_cfg) {
                    tl_cmd_t c; memcpy(&c, buf, sizeof(c));
                    if (c.crc != tl_cmd_crc(&c)) continue;   // corrupt -> drop, resync
#ifdef SROT_M1_GP13
                    if (c.active_mask != 0x7f) c.active_mask = 0;
#endif
                    mutex_enter_blocking(&s_mtx);
                    memcpy(s_sh.cmd, c.cmd, sizeof(c.cmd));
                    s_sh.flags = c.flags;
                    if (s_sh.active_mask != c.active_mask) {
                        s_sh.esc_stats.window_ms = pending_stats.window_ms = 0;
                        pending_edt = {};
                    }
                    s_sh.active_mask = c.active_mask;
                    s_sh.seq   = c.seq;
                    s_last_cmd_ms = millis();
                    mutex_exit(&s_mtx);
                } else {
                    tl_cfg_t cfg; memcpy(&cfg, buf, sizeof(cfg));
                    acceptConfig(cfg);
                }
            }
        }
    }

    if (servicing.load()) {
        // Protocol zero with an empty build ID invalidates the cached identity.
        // Withhold all normal telemetry as a second, independent arming gate.
        const uint32_t now = millis();
        if (now - last_tlm_ms >= 40 && Serial1.availableForWrite() > 0) {
            tl_identity_t offline{};
            offline.magic0 = TL_MAGIC_TLM_0;
            offline.magic1 = TL_MAGIC_ID_1;
            offline.uptime_ms = now;
            offline.crc = tl_identity_crc(&offline);
            Serial1.write((const uint8_t*)&offline, sizeof(offline));
            last_tlm_ms = now;
        }
        return;
    }

    // --- Stream telemetry on a timer (~200 Hz), DECOUPLED from commands ---
    // A brief ESP32 hiccup (skipped command / late poll) no longer stops telemetry, so the
    // link can't flap on an ESP32-side stall. Only a real Pico stop can end the stream.
    uint32_t now = millis();
    static bool id_requested = false;
    if (now - last_tlm_ms >= 5) {
        last_tlm_ms = now;
        tl_tlm_t t;
        t.magic0 = TL_MAGIC_TLM_0;
        t.magic1 = TL_MAGIC_TLM_1;
        mutex_enter_blocking(&s_mtx);
        t.seq        = s_sh.seq;                       // last accepted command's seq
        memcpy(t.rpm, s_sh.rpm, sizeof(t.rpm));
        memcpy(t.status, s_sh.status, sizeof(t.status));
        // A fresh command may change the mask between core 0 publications.
        for (int i = 0; i < TL_NUM_THRUSTERS; ++i) {
            if (!(s_sh.active_mask & (1u << i))) {
                t.status[i] = 0;
                t.rpm[i] = 0;
            }
        }
        t.fault_mask = s_sh.fault_mask & s_sh.active_mask;
        if (s_sh.esc_stats.window_ms) {
            pending_stats = s_sh.esc_stats;
            pending_edt = s_sh.edt;
            s_sh.esc_stats.window_ms = 0;
        }
        id_requested = s_sh.flags & TL_FLAG_ID_REQUEST;
        if (!(s_sh.flags & TL_FLAG_ESC_STATS)) pending_stats.window_ms = 0;
        if (!(s_sh.flags & TL_FLAG_EDT)) pending_edt = {};
        mutex_exit(&s_mtx);
        t.uptime_ms  = now;                            // Pico uptime (reset detector)
        t.crc = tl_tlm_crc(&t);
        Serial1.write((const uint8_t*)&t, sizeof(t));
    }
    sendBuildIdentity(now, id_requested);
    sendRpmEvidence(now);
    if (pending_stats.window_ms) sendEscStats(millis(), pending_stats);
    else if (pending_edt.voltage_valid | pending_edt.temperature_valid | pending_edt.status_valid)
        sendEdt(millis(), pending_edt);
}
