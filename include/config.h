#pragma once

// =============================================================================
//  HENGLA — HARDWARE & TUNING CONFIGURATION
//  MAVLink-native AUV/ROV flight-control firmware for the SROT control board.
//  ESP32 DevKit V1 + RP2350 thruster co-processor | dual-core FreeRTOS | 500 Hz.
//
//  This is the SINGLE source of truth for pin assignments, bus parameters,
//  FreeRTOS task allocation, and default tuning constants.
//  Nothing in the firmware should hardcode a pin or bus — it lives here.
// =============================================================================

// -----------------------------------------------------------------------------
// SECTION 0 — IDENTITY
//
//  The BOARD is "SROT". The FIRMWARE is "Hengla". Both names are load-bearing and
//  they are not interchangeable: SROT names the hardware (and the NVS namespaces,
//  the repos, and MAV_CMD_SROT_MOVE, all of which stay as they are), while Hengla
//  names this software.
//
//  Hengla is NOT ArduSub and does not pretend to be. The heartbeat reports
//  MAV_AUTOPILOT_GENERIC on a MAV_TYPE_SUBMARINE frame, so a GCS sees an honest
//  generic autopilot. The consequence is deliberate and accepted: QGroundControl's
//  and BlueOS's ArduPilot-gated setup pages stay empty, because they key off an
//  ArduPilot autopilot id. Bondor is the ground station. See docs/BLUEOS.md.
//
//  (Historical note: an APM_COMPAT_* block used to spoof "ArduSub V4.1.0" here to
//  unlock those QGC pages. It was already dead code — nothing referenced it — and
//  has been removed rather than left to mislead.)
//
//  Parameter IDs still follow the ArduPilot naming convention (ATC_*, MOT_*, FS_*).
//  That is descriptive, widely understood, and keeps existing .params backups
//  valid; it is not a claim of lineage. See PARAMETERS.md.
// -----------------------------------------------------------------------------
#define HENGLA_FW_NAME            "Hengla"
#define HENGLA_FW_VERSION_MAJOR   0
#define HENGLA_FW_VERSION_MINOR   2
#define HENGLA_FW_VERSION_PATCH   0
#define HENGLA_FW_VERSION_STR     "Hengla v0.2.0"
#define HENGLA_BUILD_DATE         __DATE__ " " __TIME__

// AUTOPILOT_VERSION identity fields.
#define HENGLA_MAV_VENDOR_ID      0x5352      // 'SR' — the SROT board
#define HENGLA_MAV_PRODUCT_ID     0x4847      // 'HG' — Hengla firmware
#define HENGLA_MAV_CUSTOM_VER     "HENGLA"    // ASCII → flight_custom_version[8] (max 8)
#define SROT_BUILD_ID_SCHEMA      1
#define SROT_RPM_EVIDENCE_ARRAY_ID 1

// packed 32-bit software version for AUTOPILOT_VERSION.flight_sw_version
#define HENGLA_FW_VERSION_PACKED  ( (uint32_t)HENGLA_FW_VERSION_MAJOR << 24 | \
                                    (uint32_t)HENGLA_FW_VERSION_MINOR << 16 | \
                                    (uint32_t)HENGLA_FW_VERSION_PATCH <<  8 )

// -----------------------------------------------------------------------------
// SECTION 1 — MAVLINK LINK IDENTITY
// -----------------------------------------------------------------------------
#define MAV_SYSTEM_ID           1           // this vehicle's system id
#define MAV_COMPONENT_ID        1           // MAV_COMP_ID_AUTOPILOT1
#define MAVLINK_SERIAL          Serial      // UART0 (TX0/RX0) to companion computer / BlueOS
// Existing BNO fused-attitude freshness budget, also enforced per gyro report.
#define IMU_STALE_MS 500u
#define MAVLINK_BAUD            115200      // Standard USB MAVLink profile.
#define MAVLINK_BAUD_FAST       1000000     // Optional direct-USB bench profile.
#if defined(SROT_USB_BAUD_VALUE) && !defined(SROT_ICM_USB_LOG)
#if SROT_USB_BAUD_VALUE != 115200 && SROT_USB_BAUD_VALUE != 460800 && SROT_USB_BAUD_VALUE != 1000000
#error "Unsupported direct USB baud"
#endif
#define MAVLINK_USB_BAUD        SROT_USB_BAUD_VALUE
#elif defined(SROT_USB_1MBAUD)
#define MAVLINK_USB_BAUD        MAVLINK_BAUD_FAST
#else
#define MAVLINK_USB_BAUD        MAVLINK_BAUD
#endif

// Additional detail on SROT_MOVE failures in COMMAND_ACK.result_param2.
#define SROT_MOVE_DETAIL_TIMED_OUT     1
#define SROT_MOVE_DETAIL_NOT_STARTED   2
#define SROT_MOVE_DETAIL_REACHED       4
#define SROT_MOVE_DETAIL_VELOCITY_LOST 3
#define SROT_MOVE_DETAIL_TARGET_LOST   5
#define SROT_MOVE_DETAIL_TOUCHED       6   // past the thing, with a jolt while the bow was at it (control/touch.h)
// SROT_MOVE param6 is an optional request token (include/move_token.h). A tokened
// request's ACKs carry it in result_param2 above the detail byte. MOVE_CAP is sent
// once a second so a client can tell this firmware from one that ignores param6.
#define SROT_MOVE_DETAIL_MASK          0xFF
#define SROT_MOVE_TOKEN_SHIFT          8
#define SROT_MOVE_TOKEN_MAX            0x7FFFFF
#define SROT_MOVE_CAP_TOKEN            1
#define SROT_MOVE_MAX_STANDARD_WIRE    9
#define SROT_MOVE_DIST_WIRE            10
// Fly to where the thing in LANDING_TARGET stands (control/target_leg.h): p2 the standoff in metres,
// p3 the speed in m/s, p4 the axes (1 turn to it, 2 aside, 4 ahead), p5 the time allowed, p7 its number.
#define SROT_MOVE_TARGET_WIRE          11
// Swim the line uploaded over the mission protocol (control/path_leg.h): p2 how many points, p3 the speed in m/s, p4 the bow (0 held,
// 1 along the line, 2 as each point says; 4 more: keep clear of what must not be touched, else it is swum as drawn), p5 the time allowed, p7 the line's check (comms/mission.h, pathCheck): another line than the
// one meant is refused. Items: NAV_WAYPOINT in MAV_FRAME_LOCAL_FRD, x ahead and y right in 1e-4 m, z depth in m, param4 the bow in deg
// (NaN: as before), param2 the speed at most on the way to it (0: the line's).
#define SROT_MOVE_PATH_WIRE            12
// Match Arati's one-command envelope; these bounds are admission limits.
#define SROT_MOVE_MAX_DURATION_S       600.0f
#define SROT_MOVE_MAX_DEPTH_M          10.0f
#define SROT_MOVE_MAX_TURN_DEG         360.0f
#define SROT_MOVE_MAX_YAW_RATE_DPS     360.0f
#define SROT_MOVE_MAX_STYLE_COUNT      150  // 600 s at the fixed 90 deg/s
#ifdef SROT_DISTANCE_CONTROL
#define SROT_DIST_MAX_M                20.0f
#define SROT_DIST_MAX_SPEED_MPS        0.5f
#define SROT_DIST_MAX_TIMEOUT_S        300.0f
#define SROT_DIST_MAX_CURVE_DPS        45.0f   // turn * speed / metres: MOVE_YAW_RATE as shipped
#endif

// -----------------------------------------------------------------------------
// SECTION 2 — HARDWARE PINS  (strictly mapped to avoid flash/boot conflicts)
//
//  ! STRAPPING-PIN WARNINGS (matches the actual assignments below) !
//    GPIO2  (WS2812B RGB) : strap must be LOW/floating at boot. WS2812B DIN idles LOW &
//                           is high-Z, so run-time drive is fine; never light at boot.
//    GPIO4  (BNO_INT)     : normal (non-strapping) GPIO — clean choice for the INT input.
//    GPIO0  : FREE (BOOT strap). Expansion pin in the default PICO backend; only a DShot
//             output (THR1) in the RMT fallback — keep hi-Z/HIGH at boot then.
//    GPIO12 (MTDI)        : MTDI selects flash voltage — MUST idle LOW at boot. FREE in the
//             PICO backend; a DShot output (THR2) only in RMT fallback (forced LOW at boot).
//    GPIO15 (MTDO)        : strapping pin; FREE in PICO backend, DShot output (THR5) in RMT.
//    GPIO34/35/36/39      : INPUT-ONLY (LoRa DIO0 / leak / batt-V / batt-I). Never outputs.
// -----------------------------------------------------------------------------

// --- Serial / MAVLink (UART0) ---
#define PIN_UART0_TX            1           // → companion computer / BlueOS
#define PIN_UART0_RX            3           // ← companion computer / BlueOS

// --- I2C Bus 0 : Primary navigation sensors (Wire, 400 kHz, serviced on Core 1) ---
#define PIN_I2C0_SDA            21          // BNO085 IMU + Bar30 depth
#define PIN_I2C0_SCL            22
// 400 kHz. Needed for the 400 Hz IMU (rotation + gyro) — at 200 kHz the dual-report
// SHTP reads saturate the bus. Reliability at this speed comes from the wired INT
// pin (INT-gated reads, see bno085.cpp) + the trimmed report set. If resets return
// (`rN` climbs), suspect wiring and drop back to 200000 (IMU then caps ~200-250 Hz).
#define I2C0_FREQ              400000

// --- I2C Bus 1 : Display & aux peripherals (Wire1, 100 kHz, serviced on Core 0) ---
#define PIN_I2C1_SDA            25          // OLED + PCA9685 servo/MOSFET expander
#define PIN_I2C1_SCL            26
#define I2C1_FREQ             100000

// --- SPI bus (VSPI) : LoRa radio + future SD card ---
#define PIN_SPI_SCK            18
#define PIN_SPI_MISO           19
#define PIN_SPI_MOSI           23
#define PIN_LORA_CS             5           // LoRa pulls high; GPIO5 high at boot OK
#define PIN_LORA_DIO0          34           // input-only — IRQ
#define PIN_LORA_RST           -1           // wired to ESP32 EN pin (no GPIO); LoRa reset = board reset
#define PIN_SD_CS              33            // SD chip select

// --- 8x DShot thruster outputs — RMT FALLBACK ONLY -------------------------------
// In the default THRUSTER_PICO backend the ESP32 drives NO thruster pins (all 8 ESCs
// hang off the Pico 2, GP6..13), so GPIO 0/12/13/14/15 are free for expansion sensors.
// These pins are used only if THRUSTER_BACKEND == THRUSTER_RMT. THR1 sits on GPIO0
// (was GPIO4, moved so BNO_INT can own GPIO4). GPIO0/12/15 are strapping pins — the ESC
// signal lines are hi-Z at boot so run-time DShot is fine.
#define PIN_THR1                0
#define PIN_THR2               12
#define PIN_THR3               13
#define PIN_THR4               14
#define PIN_THR5               15
#define PIN_THR6               16
#define PIN_THR7               17
#define PIN_THR8               27

#define NUM_THRUSTERS           8
// Aggregate array for iteration (index 0 == Thruster 1). Compile-time DEFAULT;
// runtime pins come from g_params.pin_thr[] (dshot_out fills its array at begin).
#define THRUSTER_PINS { PIN_THR1, PIN_THR2, PIN_THR3, PIN_THR4, \
                        PIN_THR5, PIN_THR6, PIN_THR7, PIN_THR8 }

// --- Status indicators & audio ---
#define PIN_WS2812B             2           // addressable RGB LED; <32 for bit-bang. GPIO2 strap: DIN is high-Z so run boot is fine.
#define PIN_BUZZER             32           // passive buzzer (LEDC tone)
#define WS2812B_COUNT           1

// --- Analog inputs (input-only ADC1) ---
#define PIN_LEAK               35           // digital leak input (LEAK_EN; needs external bias)
// SWAPPED 2026-08-06 at the operator's request: the divider is physically on 39 and the
// current shunt on 36, the opposite of the original assignment. Both are ADC1 and input-only,
// so the swap is electrically symmetric. NOTE these are also PARAMETERS (PIN_BATTVOLT /
// PIN_BATTCURR, params.cpp) and a stored value beats a changed default -- see the one-shot
// migration in params::init(), without which this swap would not reach a board already in
// service. That is the same trap PM1_VMULT fell into for two rounds.
#define PIN_BATT_VOLT          39           // battery voltage ADC (PM1 when PM1_SRC=1)
#define PIN_BATT_CURR          36           // battery current ADC
#define LEAK_ACTIVE_HIGH        1           // 1: HIGH = leak detected
#define BATT_CURR_MULT          0.0f        // A per raw LSB (set once you have a current sensor)

// The thruster kill switch arrives from the second board over ESP-NOW. Treat its
// state as unknown when its shared packet freshness expires.

// -----------------------------------------------------------------------------
// SECTION 3 — BUS DEVICE ADDRESSES (no collisions across the two buses)
//   Bus0 (Wire) : BNO085 0x4A/0x4B, MS5837 0x76
//   Bus1 (Wire1): SH1106 0x3C, PCA9685 0x40
// -----------------------------------------------------------------------------
#define I2C_ADDR_BNO085         0x4A        // 0x4B if SA0/ADR strapped high
// BNO085 RESET is not wired (-1). INT (H_INTN) is on GPIO4: the Adafruit I2C API
// ignores INT (SPI-only), so the driver does its OWN INT-gated polling — it reads
// only when GPIO4 is LOW (packet ready), which is what makes 400 Hz over I2C
// reliable. GPIO4 is a normal (non-strapping) GPIO, so it never interferes with boot.
#define PIN_BNO_RESET           -1
#define PIN_BNO_INT              4
#define PIN_ICM_INT              13
#define ICM_GYRO_FRESHNESS_US     20000u
// Swap the BNO085 roll and pitch axes (and their gyro rates) to match how the
// sensor is physically mounted on this board.
#define BNO_SWAP_ROLL_PITCH     1
// Enable the BNO085's calibrated-magnetic-field REPORT. This does NOT put the mag
// into the attitude fusion — attitude is always the 6-axis GAME rotation vector, so
// thruster/metal fields can never move roll/pitch/yaw. It only makes the raw field
// vector available to (a) the MAG calibration routine and (b) control/yaw_ref, which
// reads it ONCE at boot to give yaw an absolute earth reference (MAG_YAW_REF).
// With this 0, yaw is purely RELATIVE: it holds short-term and drifts slowly, and the
// pilot steers heading. Costs one extra 50 Hz report on the INT-gated SHTP link.
#define BNO_USE_MAG             1
#define I2C_ADDR_BAR30          0x76        // MS5837
#define I2C_ADDR_OLED           0x3C        // SH1106
#define OLED_DEPTH_FULL         10.0f       // depth (m) that fills the OLED depth bucket bar
#define I2C_ADDR_PCA9685        0x40

// -----------------------------------------------------------------------------
// SECTION 4 — DSHOT
// The RMT fallback backend only (THRUSTER_BACKEND 0): 8 thrusters on RMT ch 0..7 at
// DShot150. The vehicle's outputs come from the Pico at DShot300 (src/pico/main.cpp).
// Throttle range: 0 = disarmed/idle, 48..2047 = active (per DShot spec).
// -----------------------------------------------------------------------------
#define DSHOT_MODE_150          1           // informational; DShotRMT selects DSHOT150
#define DSHOT_THROTTLE_MIN      48
#define DSHOT_THROTTLE_MAX      2047
#define DSHOT_DISARMED          0

// --- Thruster backend --------------------------------------------------------
// THRUSTER_RMT  = on-board ESP32 RMT DShot on PIN_THR1..8 (standalone, no RPM).
// THRUSTER_PICO = offload to a Pico 2 co-processor over UART2: the ESP32 sends the
//   8 DShot values it already computes and gets per-thruster RPM back (bidir DShot
//   on the Pico). Frees all 8 RMT channels; see shared/thruster_link_proto.h.
#define THRUSTER_RMT            0
#define THRUSTER_PICO          1
#ifndef THRUSTER_BACKEND
#define THRUSTER_BACKEND       THRUSTER_PICO
#endif
#if THRUSTER_BACKEND != THRUSTER_RMT && THRUSTER_BACKEND != THRUSTER_PICO
#error "THRUSTER_BACKEND must be THRUSTER_RMT or THRUSTER_PICO"
#endif
#if defined(SROT_ICM42605) && THRUSTER_BACKEND != THRUSTER_PICO
#error "ICM data ready uses GPIO13, an RMT thruster pin"
#endif
#if defined(SROT_ICM_CONTROL) && (!defined(SROT_ICM42605) || !defined(SROT_ICM_ROLL_DEG) || \
    !defined(SROT_ICM_PITCH_DEG) || !defined(SROT_ICM_YAW_DEG))
#error "ICM control requires a qualified sensor-to-body mounting rotation"
#endif
#if defined(SROT_ICM_ACCEL_BIAS_X) || defined(SROT_ICM_ACCEL_BIAS_Y) || defined(SROT_ICM_ACCEL_BIAS_Z)
#if !defined(SROT_ICM_CONTROL) || !defined(SROT_ICM_ACCEL_BIAS_X) || \
    !defined(SROT_ICM_ACCEL_BIAS_Y) || !defined(SROT_ICM_ACCEL_BIAS_Z)
#error "The ICM accelerometer offset requires control and all three chip axes"
#endif
#elif defined(SROT_ICM_CONTROL)
#define SROT_ICM_ACCEL_BIAS_X 0.0f
#define SROT_ICM_ACCEL_BIAS_Y 0.0f
#define SROT_ICM_ACCEL_BIAS_Z 0.0f
#endif
#if defined(SROT_ICM_VIBRATION_LOG) && !defined(SROT_ICM42605)
#error "SROTICM1 vibration logging needs ICM acquisition"
#endif
#if defined(SROT_ICM_OUTPUT_ISOLATED) && !defined(SROT_ICM_CONTROL)
#error "ICM output-isolated validation requires the ICM control profile"
#endif
#if defined(SROT_ICM_NOTCH_MOTOR) || defined(SROT_ICM_NOTCH_ORDER)
#if !defined(SROT_ICM_CONTROL) || !defined(SROT_ICM_NOTCH_MOTOR) || !defined(SROT_ICM_NOTCH_ORDER) || \
    SROT_ICM_NOTCH_MOTOR < 1 || SROT_ICM_NOTCH_MOTOR > 8 || SROT_ICM_NOTCH_ORDER < 1 || SROT_ICM_NOTCH_ORDER > 5
#error "The qualified ICM notch needs control, motor 1-8 and harmonic order 1-5"
#endif
#if defined(SROT_ICM_NOTCH_SOURCES)
#error "Select either the single ICM notch or an ICM notch source list"
#endif
#define SROT_ICM_NOTCH_SOURCES {SROT_ICM_NOTCH_MOTOR,SROT_ICM_NOTCH_ORDER}
#endif
#if defined(SROT_ICM_NOTCH_SOURCES) && !defined(SROT_ICM_CONTROL)
#error "ICM notch sources need ICM control"
#endif

// ESP32 <-> Pico 2 link (UART2; pins are freed former-DShot GPIOs, non-strapping).
#define PIN_PICO_TX            17           // ESP32 UART2 TX -> Pico GP1 (Serial1 RX)
#define PIN_PICO_RX            16           // ESP32 UART2 RX <- Pico GP0 (Serial1 TX)
#define PIN_PICO_ESTOP         27           // ESP32 -> Pico GP15: HIGH = hard-stop
#define PICO_LINK_BAUD         1000000      // 1 Mbaud (was 2M): more signal-integrity margin on
                                            // the 2-board wired link; still <20% utilised. MUST
                                            // match the Pico's LINK_BAUD. Re-flash BOTH on change.
#define PICO_LINK_TIMEOUT_MS   500          // no telemetry this long -> link flagged down.
// 500 (was 200) rides through a brief Pico blip (e.g. a 5 V dip that resets the Pico) so it
// doesn't flap the status/log. Safety is unaffected: the Pico self-stops its thrusters on its
// own 150 ms link timeout — this only governs the ESP32's status/failsafe view.

// Thruster command mode. THIS IS ONLY THE BOOT DEFAULT for the RPM_LOOP parameter — the
// live switch is `RPM_LOOP`, editable from the GCS, and both the ESP32's command mode and
// the Pico's loop enable now read that one param. (They used to disagree: this #define
// gated the ESP32 while RPM_LOOP gated the Pico, so setting RPM_LOOP=1 silently did
// nothing on this side.)
//   0 = raw DShot (stabilisation drives throttle directly)
//   1 = send signed target RPM and let the Pico close a per-motor RPM loop
//
// **0 is the recommended default.** Putting an RPM setpoint loop inside the attitude path
// made the vehicle oscillate: a 1 degree disturbance produced spin-up / stop / spin-up
// cycling. That is not a tuning problem, it is the architecture — thruster dynamics are a
// slow nonlinear lag (Yoerger/Cooke/Slotine 1990) and shaft-speed control is known to
// induce thrust oscillation in dynamic conditions (Smogeli/Sorensen 2009). No mainstream
// flight or ROV firmware closes a thrust loop on RPM; they all use bidirectional-DShot RPM
// for the notch filter, telemetry and health only.
//
// Voltage-independent thrust — the actual reason RPM was wanted — is delivered OUTSIDE the
// fast path instead: a slow per-thruster RPM trim (control/thrust_trim) plus battery
// feedforward. See docs/T200_PROFILE.md.
#define THR_RPM_CLOSED_LOOP    0
#define THR_MAX_RPM            4000         // signed target RPM at full |norm| (per your thruster)

// Pixhawk-style ESC beacon beep: a short chirp through the thrusters at power-up and
// on the first arm ("connected"). BLHeli only plays its 5 fixed beacon tones over
// DShot commands — this is a chirp, not a melody (melodies play on the buzzer).
#define THR_BEEP_EN            1            // 1 = ESC beacon chirp at power-up (param DEF_THR_BEEP_EN)

// --- Buzzer per-situation enable bitmask (param BUZZ_MASK) --------------------
// Each bit gates one situation; BUZZ_MASK=0 silences everything, 255 = all on.
#define BUZZ_BIT_STARTUP        0x01        // bit0: power-up melody (Rick & Morty riff)
#define BUZZ_BIT_ARM            0x02        // bit1: arm rising chirp
#define BUZZ_BIT_DISARM         0x04        // bit2: disarm falling chirp
#define BUZZ_BIT_PICO_LINK      0x08        // bit3: Pico link lost / restored
#define BUZZ_BIT_GCS_LOST       0x10        // bit4: GCS/telemetry link lost
#define BUZZ_BIT_LEAK           0x20        // bit5: leak detected
#define BUZZ_BIT_FAULT          0x40        // bit6: thruster fault
#define BUZZ_BIT_CALIB          0x80        // bit7: calibration step ticks

// -----------------------------------------------------------------------------
// SECTION 5 — PCA9685 AUX EXPANDER (Bus1)
// 16 channels. Each channel has a role:
//   PCA_DISABLED : unused
//   PCA_SERVO    : PWM servo output (SERVO_MIN_US..SERVO_MAX_US)
//   PCA_SWITCH   : digital HIGH/LOW to drive a payload MOSFET or relay ON/OFF
// Driven by Task_UI_Status (Core 0) from AuxState. Controllable from QGC via
// MAV_CMD_DO_SET_SERVO (servo) and MAV_CMD_DO_SET_RELAY (switch).
//
// Caution: ROLES ARE PER-CHANNEL PARAMS, NOT A COMPILE-TIME MAP. Set SERVOn_ROLE (Bondor
// or PARAM_SET); the default is (channel < 8) ? SERVO : SWITCH, applied in
// params.cpp buildTable(). PCA_CH_ROLE_INIT below has NO consumer -- see the note
// on it. An earlier version of this comment said "edit PCA_CH_ROLE to match how
// your expander is wired", which sent two teams looking for a wiring map that does
// not exist and hardened a "1-8 servo / 9-16 switch" folklore that is only a
// default. Every channel is independently re-rolable at runtime.
// -----------------------------------------------------------------------------
#define PCA9685_NUM_CH          16
#define PCA9685_PWM_FREQ        50          // Hz — 50 for standard servos
#define SERVO_MIN_US            1000
#define SERVO_MID_US            1500
#define SERVO_MAX_US            2000
#define SWITCH_ACTIVE_HIGH      1           // 1: switch_on → channel full-ON (HIGH)

// Role codes (mirror PcaChannelRole in state_types.h — kept as ints for the macro array)
#define PCA_DISABLED            0
#define PCA_SERVO               1
#define PCA_SWITCH              2

// Joystick-button → PCA channel mapping (ArduSub-style relays/lights).
//   relay N (1-based) → SWITCH channel PCA_RELAY_BASE_CH + (N-1)  [MOSFET/relay]
//   lights1/2 (dimmable) → SERVO channels below
#define PCA_RELAY_BASE_CH       8    // first switch/MOSFET channel
#define PCA_LIGHTS1_CH          6    // servo-role channel for lights 1 (payload light)
#define PCA_LIGHTS2_CH          7    // servo-role channel for lights 2
#define PCA_PAYLOAD_SERVO_CH    0    // servo-role channel for payload-release servo

// Caution: DEAD -- no consumer anywhere in src/ or include/. The real defaults come from
// the param table row `(c < 8) ? 1.0f : 2.0f` in params.cpp buildTable(). Kept only
// because it documents the intended shipping layout; do NOT edit it expecting an
// effect, and do not treat it as a description of the harness.
#define PCA_CH_ROLE_INIT { PCA_SERVO,  PCA_SERVO,  PCA_SERVO,  PCA_SERVO,  \
                           PCA_SERVO,  PCA_SERVO,  PCA_SERVO,  PCA_SERVO,  \
                           PCA_SWITCH, PCA_SWITCH, PCA_SWITCH, PCA_SWITCH, \
                           PCA_SWITCH, PCA_SWITCH, PCA_SWITCH, PCA_SWITCH }

// -----------------------------------------------------------------------------
// SERVOn_FUNCTION — WHAT is wired to a channel (identity), as opposed to
// SERVOn_ROLE which is HOW the board drives it (electrical behaviour).
//
// The two are orthogonal and the distinction is load-bearing:
//   ROLE     decides whether a channel can be actuated at all, and the firmware
//            enforces it (task_ui_status.cpp, mav_commands.cpp DO_SET_SERVO).
//   FUNCTION decides what a companion/GCS CALLS it. The firmware deliberately
//            does NOT read servo_func -- it is storage, served by the ordinary
//            param protocol, for the ROS workspace to read and Bondor to write.
// Setting a FUNCTION never makes a channel fireable; only ROLE=PCA_SWITCH does.
//
// WHY THIS LIVES ON THE BOARD. The alternative is a host-side table mapping
// channel -> device, which goes stale silently the moment someone re-wires or
// re-roles a channel -- and the failure mode of a stale payload map is firing the
// manipulator arm during a drop. Stored here, the identity travels with the hull.
//
// ⚠ APPEND-ONLY, for the same reason movement::Type is: these numbers are mirrored
// by hand in the ROS workspace (fc/srot_protocol.py) and Bondor (src/shared/protocol.ts).
// Inserting a value silently renames every payload after it. 0 must stay NONE so an
// unconfigured board (param default 0.0f) reads "unassigned" rather than a device.
#define SROT_SERVO_FUNC_NONE      0   // unassigned / not a payload
#define SROT_SERVO_FUNC_TORPEDO   1   // spring or solenoid launcher
#define SROT_SERVO_FUNC_DROPPER   2   // marker dropper
#define SROT_SERVO_FUNC_GRIPPER   3   // manipulator / claw
#define SROT_SERVO_FUNC_LIGHT     4   // lamp
#define SROT_SERVO_FUNC_CAMERA    5   // camera tilt / trigger
#define SROT_SERVO_FUNC_AUX       6   // anything else the operator wants named
#define SROT_SERVO_FUNC_MAX       6   // highest defined value; bump when appending

// -----------------------------------------------------------------------------
// SECTION 6 — FREERTOS TASK ALLOCATION
//   Core 0 (comms / display / filesystem, low priority)
//   Core 1 (deterministic real-time flight loop, high priority)
// Rates: control loop 500 Hz; sensor read 500 Hz; DShot output 500 Hz (the defines below).
// -----------------------------------------------------------------------------
#define CORE_COMMS              0
#define CORE_FLIGHT             1

// --- Core 0 tasks ---
#define TASK_MAVLINK_CORE       CORE_COMMS
#define TASK_MAVLINK_PRIO       2
#define TASK_MAVLINK_STACK      8192        // builds mavlink_message_t locals + deep lib frames
#define TASK_MAVLINK_HZ         100         // drain RX promptly for QGC bursts

#define TASK_LORA_SD_CORE       CORE_COMMS
#define TASK_LORA_SD_PRIO       1
#define TASK_LORA_SD_STACK      6144
#define TASK_LORA_SD_HZ         20

#define TASK_UI_CORE            CORE_COMMS
#define TASK_UI_PRIO            1
#define TASK_UI_STACK           6144        // headroom for the dashboard render + float printf
#define TASK_UI_HZ              30

// Dedicated buzzer task: 200 Hz gives 5 ms tone resolution so beep lengths stay
// uniform (the UI task at 30 Hz jittered them). It owns the buzzer entirely.
#define TASK_BUZZER_CORE        CORE_COMMS
#define TASK_BUZZER_PRIO        1
#define TASK_BUZZER_STACK       2560
#define TASK_BUZZER_HZ          200

// --- Core 1 tasks ---
#define TASK_SENSOR_CORE        CORE_FLIGHT
#ifdef SROT_ICM42605
// Below the thruster output: the sensor task spends most of a tick on the shared bus and
// parsing SH-2, and at an equal priority its slice delayed DShot past its 2 ms release
// (DSH_SKIP 8/s with the ICM at 500 Hz). The ICM worker outranks both, and the bus
// pieces bound how long it waits for the port.
#define TASK_SENSOR_PRIO        4
#define TASK_ICM_PRIO           7
#define TASK_CONTROL_PRIO       6           // no equal-priority slices inside the attitude cascade
#define TASK_ICM_STACK          4096
#else
#define TASK_SENSOR_PRIO        6           // above control/dshot so a transient overrun can't pile up
#endif
#define TASK_SENSOR_STACK       8192        // deep Adafruit/sh2 stack + VLA I2C buffer
// 500 Hz task (2 ms, tick-exact) polling the BNO's 400 Hz rotation/gyro reports —
// oversamples cleanly with INT-gating so no read is wasted. 400 Hz isn't a whole-ms
// tick, so the task runs at 500 Hz; the sensor's 400 Hz fused output is the ceiling.
#define TASK_SENSOR_HZ          500

#define TASK_CONTROL_CORE       CORE_FLIGHT
#ifndef SROT_ICM42605
#define TASK_CONTROL_PRIO       5
#endif
#define TASK_CONTROL_STACK      6144
// 500 Hz (2 ms, tick-exact — the fastest whole-ms rate on the 1 kHz FreeRTOS tick;
// "400 Hz" would run at 2 ms anyway but with a mismatched dt). CONTROL_LOOP_DT
// auto-derives, so PID integ/derivative stay correct.
#define CONTROL_LOOP_HZ         500
#define CONTROL_LOOP_DT         (1.0f / (float)CONTROL_LOOP_HZ)

// How recently depth::update() must have run for DEPTH_ERR / DEPTH_OUT to be publishable.
// The control loop is 500 Hz (2 ms), so 50 ms is ~25 periods -- far enough above scheduling
// jitter that a running loop never flaps to "stale", and far below any interval a human or
// a consumer would mistake for live. Disarmed, the gap is seconds and is caught instantly.
#define DEPTH_OUT_FRESH_MS      50

// Derivative low-pass cutoff (Hz) for every PID (control/pid.h). A raw difference at
// 500 Hz multiplies gyro noise by 500, which is why D could not be raised during tuning:
// the term was mostly noise and buzzed the motors long before it damped anything. 20 Hz is
// well above sub-scale rigid-body dynamics (a few Hz) and well below the noise floor.
// Lower it if D still sounds harsh; 0 disables the filter (old raw behaviour).
// Compile-time on purpose — the parameter table is deliberately left untouched, so
// changing this needs a rebuild.
#define PID_D_FILT_HZ           20.0f

#define TASK_DSHOT_CORE         CORE_FLIGHT
#define TASK_DSHOT_PRIO         5
#define TASK_DSHOT_STACK        4096
#define TASK_DSHOT_HZ           500         // match the 500 Hz control loop
// Software age limit at the final output boundary, not a measured physical stop
// bound. A producer/authority fault latches until a fresh disarmed publication.
#define CTRL_OUTPUT_MAX_AGE_MS   20

// -----------------------------------------------------------------------------
// SECTION 7 — DEFAULT TUNING CONSTANTS (NVS fallbacks; live-editable via QGC)
// The authoritative runtime values come from NVS (Preferences); these are the
// defaults used when NVS is empty. See PARAMETERS.md for the parameter table.
// -----------------------------------------------------------------------------
// Stunt / pattern
#define DEF_STUNT_SPIN_CNT      1.0f        // number of 360° rotations
#define DEF_STUNT_RATE          90.0f       // deg/s rotation speed
#define DEF_HEADROOM_DEPTH      0.5f        // m clearance offset for complex pattern

// Indicators
#define DEF_RGB_BRIGHTNESS      64          // 0..255 WS2812B brightness

// Battery ADC calibration (V per raw LSB) — from 2nd_board_firmware reference
// PM1_VMULT is the resistor-divider RATIO: battery volts per volt measured at the pin.
// (It used to be volts-per-ADC-count, ~0.009. The reading now comes from
// analogReadMilliVolts(), which applies this chip's factory ADC calibration and removes the
// 11 dB attenuation non-linearity that no single linear multiplier could compensate — the
// reason the reported pack voltage was wrong. A value below ~0.5 is reported over STATUSTEXT
// as probably-stale, but it is APPLIED — silently substituting the default made the parameter
// impossible to calibrate, because nothing on screen responded to a value being typed.)
//
// 11.28 reproduces the old full-scale (0.009088 V/count x 4095 counts = 37.2 V) against a
// 3.3 V input, so it is the closest equivalent starting point — but it is a STARTING POINT.
// Calibrate: PM1_VMULT_new = PM1_VMULT_now x (multimeter reading / reported reading).
// 9.8 set by the operator 2026-08-06 from a multimeter comparison on the real divider.
// 11.28 was only ever a STARTING POINT derived from the old full-scale, never a measurement.
#define DEF_PM1_VMULT           9.8f
// PM2 arrives pre-scaled (in volts) from the 2nd board over ESP-NOW, so this is a TRIM, not a
// divider ratio: 1.0 = report exactly what the 2nd board sends. Use it to correct the thruster
// pack reading from the GCS without reflashing the 2nd board —
//   PM2_VMULT_new = PM2_VMULT_now x (multimeter reading / reported reading).
// It was previously left at the old volts-per-ADC-count value and read by nothing; a board
// carrying that stored value is migrated to 1.0 once at boot (see params::init).
#define DEF_PM2_VMULT           1.0f
// Below this, a stored PM2_VMULT cannot be a display trim (it would report ~0 V on any pack)
// and is certainly the pre-change volts-per-count value. Migrated, not silently ignored.
#define PM2_VMULT_LEGACY_MAX    0.05f
// Below this, a stored PM1_VMULT cannot be a divider ratio AT ALL.
//
// This is a physical bound, not a heuristic: PM1_VMULT is battery-volts per pin-volt across a
// resistive divider, and a resistive divider ATTENUATES. The pin can never see more than the
// pack, so the ratio is >= 1 by construction. Anything below 1 describes hardware that cannot
// exist, and is either the pre-R16 volts-per-count value (~0.009) or a bad calibration attempt.
//
// Found in the field at 0.08 on the vehicle's own board on 2026-08-02 — which is why the bound
// is the physical one and not "a bit under the legacy value". 0.08 is not the legacy number, it
// is somebody's calibration attempt in the wrong units, and any threshold tuned to catch 0.009
// specifically would have sailed straight past it.
#define PM1_VMULT_LEGACY_MAX    1.0f

// Cascaded angle→rate PID starting gains (per axis; tuned later — see ARCHITECTURE.md §4)
// 6.0, not 4.5. 4.5 is ArduCOPTER's angle-P default; ArduSUB ships 6.0, and the
// operator's own Pixhawk running ArduSub 4.5.3 flew THIS hull smoothly at 6.0.
// Shipping the Copter value on a sub is a straight transcription error and it left
// the attitude loop a third weaker than the configuration known to work here.
#define DEF_ANG_RLL_P           4.0f        // flown 2026-12-15 (was 6)
#define DEF_ANG_PIT_P           4.0f        // flown 2026-12-15 (was 6)
#define DEF_ANG_YAW_P           6.0f
// ICM attitude command acceleration, degrees per second squared.
#define DEF_ATC_ACC_MAX         171.88734f  // 3 rad/s² from the commissioning controller
// Flown 2026-12-15: gentler angle-command shaping, yaw a little quicker than roll/pitch.
#define DEF_ATC_ACC_R_MAX       70.0f
#define DEF_ATC_ACC_P_MAX       70.0f
#define DEF_ATC_ACC_Y_MAX       90.0f
#define ATC_ACC_MIN             10.0f
#define ATC_ACC_MAX             720.0f
// Arati, frame 4, as flown untethered for the SAUVC video on 2026-12-18 (arati_ws
// srot-integration.md, Third water; measured-bars 129; the bringup_check water set). Roll and
// pitch P 0.035 / 0.045 flew on 2026-12-15; once the depth loop's 1.7 Hz heave buzz was taken
// out (DEPTH_VEL_P, DEPTH_SLEW below), 0.13 / 0.12 held +-0.9 / +-0.7 deg at 0.3 m.
// yaw I 0.05 held heading through untethered legs (0.0-0.4 deg drift over 5-7 s).
#define DEF_RAT_RLL_P           0.13f       // pool 2026-12-18: roll +-0.9 deg in a 0.3 m hold
#define DEF_RAT_RLL_I           0.05f       // 0.015 left the pusher torque rolling each leg -2..-4 deg; 0.05: -0.7..-1.5
#define DEF_RAT_RLL_D           0.0006f
#define DEF_RAT_PIT_P           0.12f       // pool 2026-12-18: pitch +-0.7 deg in the same hold
#define DEF_RAT_PIT_I           0.018f
#define DEF_RAT_PIT_D           0.0015f
#define DEF_RAT_YAW_P           0.180f
#define DEF_RAT_YAW_I           0.050f
#define DEF_RAT_YAW_D           0.001f
#define DEF_ICM_RATE_SMAX       4.0f        // normalized torque/s
#define DEF_ICM_RATE_PDMX       1.0f        // normalized torque
#define DEF_ICM_RATE_YAW_PDMX   0.3f        // flown 2026-12-15: yaw P+D bounded to 0.3

// Rate feedforward (per axis), output per rad/s of rate target. Yaw is fitted on the
// 2026-12-15 AUTO turns: a steady turn took 0.109 of yaw output per rad/s (R2 0.87,
// 97 steady samples). 0.08 keeps a 90 deg turn within 1 deg of its target across
// +-30 % of that fit (test/host/fixtures/auto_turn.cpp); 0.11 does not. Roll and
// pitch have no turns to fit from yet, and showed no yaw coupling (R2 under 0.05).
#define DEF_RAT_RLL_FF          0.0f
#define DEF_RAT_PIT_FF          0.0f
#define DEF_RAT_YAW_FF          0.08f

// Thrust shaping (precision low-speed control).
#define DEF_MOT_THST_EXPO       0.65f       // inverse-quadratic thrust curve
// Min active output. 0.10 was a quadcopter-ish value that fought the ESC: with Bluejay's
// Minimum Startup Power at 1060 the ESC breaks away at ~1.1 % of the band, but a 0.10
// floor forced DShot 1173 for a 1 % command — measured at 941 rpm on a T200, i.e. ~26 %
// of full speed from the smallest possible input, with nothing usable below it. Let the
// ESC's own startup power handle break-away and keep the firmware floor just above zero.
// 0.15, matching the operator's ArduSub config for this hull. At 0.02 the mixer issued
// commands too small to break stiction: the water test logged repeated
// "Thruster N STALLED: dshot=146 rpm=0". This is the floor for a NON-ZERO command only --
// DEF_MOT_SPIN_ARM stays 0, so nothing turns on arm or at neutral stick.
#define DEF_MOT_SPIN_MIN        0.0f        // min active output; 0.15 kicked every idle motor, 0.03 flew 12-15, 0 flew 12-18 with the reversal gate
#define DEF_MOT_SPIN_ARM        0.0f        // armed idle (0 = props stopped at neutral)

// Slow RPM-based thrust normalisation (control/thrust_trim). This is how "20 % for 5 s
// travels the same distance on a full or flat pack" is achieved — NOT by putting RPM in
// the attitude loop (that oscillates; see THR_RPM_CLOSED_LOOP above).
// Default OFF: a prop in AIR has almost no load and spins far faster for the same duty,
// so learning on the bench would drive every gain to its clamp. Turn on in water.
#define DEF_THR_TRIM_EN         0.0f        // 0 = off, 1 = learn
#define DEF_THR_TRIM_TAU        4.0f        // s — slow on purpose (~100x slower than attitude)
#define DEF_THR_TRIM_MAX        0.25f       // max +/-25% gain deviation

// Battery-voltage feedforward for the THRUSTER pack (ArduPilot-style thrust
// linearisation). throttle commands volts, so scaling duty by 1/V keeps duty*V — and
// therefore thrust — constant as the pack sags. This is open-loop: it closes no loop, adds
// no lag, and cannot oscillate. Inert unless a FRESH thruster voltage exists (ESP-NOW),
// so a vehicle without the 2nd board behaves exactly as if it were disabled.
// Set MOT_BAT_V_MAX to the pack's full-charge voltage (4S LiPo = 16.8) and V_MIN to the
// lowest you will fly it at; 0 disables the compensation entirely.
#define DEF_MOT_BAT_V_MIN       13.2f       // V — clamp floor (also stops the gain blowing up)
#define DEF_MOT_BAT_V_MAX       16.8f       // V, full 4S pack as flown; 0 = compensation OFF

// One-shot magnetic yaw reference (control/yaw_ref). Attitude stays on the mag-FREE
// 6-axis GAME rotation vector; the magnetometer is read ONCE at boot (disarmed, still) to
// work out where north is, and never consulted again — so thruster currents can never move
// the attitude solution, but heading is absolute from the first second.
// This fixes the yaw REFERENCE, not the drift: the 6-axis yaw still creeps ~0.5-3 deg/min,
// so absolute heading degrades over a long dive. That is the accepted trade for immunity.
// Default OFF: needs a mag calibration done IN THE HULL with electronics powered first, and
// the tilt-compensation axis signs verified against a real compass (see docs).
// 1 = take the one-shot magnetic earth reference at boot (control/yaw_ref), so heading is
// an ABSOLUTE compass angle instead of restarting at 0 wherever the BNO happened to boot.
// Was 0, which meant the whole feature never ran and absolute MOVE_TURN (p4=1) was silently
// turning relative to an arbitrary zero. Fails safe: a refused alignment leaves offset 0 and
// behaves exactly as before, and it is announced either way.
#define DEF_MAG_YAW_REF         1.0f        // 0 = yaw relative · 1 = align once at boot
// Plausibility band for |B| during the one-shot alignment. Deliberately WIDE: inside a
// hull the earth field is attenuated and distorted, and the measured magnitude says much
// less about heading quality than the sample-agreement test does. Measured 14.7 uT raw on
// the vehicle's own board, which a 25 uT floor rejected outright.
// FRAME_REVERSE — negate ALL SIX axis demands (roll/pitch/yaw/throttle/forward/lateral)
// immediately before the mixer. 0 = normal, 1 = reversed.
//
// This exists because the correct place to fix "every axis is backwards" is the AXIS layer,
// not MOT_n_DIRECTION. Flipping all eight motor directions looks equivalent -- and
// algebraically it is, for a UNIFORM flip -- but in practice an operator fixes it by
// flipping the motors that LOOK wrong, which lands on a non-uniform set like
// [+1,-1,-1,-1 / -1,-1,-1,+1]. That destroys the mixer's per-axis patterns: the yaw column
// [+1,-1,-1,+1] becomes [+1,+1,+1,-1], i.e. three thrusters pushing the same way, which is
// not a torque at all. Observed on this hull as "manual is fixed but now it spins in
// STABILIZE".
//
// Negating the demands is the clean equivalent: it flips every axis while leaving each
// mixer pattern -- and therefore every torque -- intact. MOT_n_DIRECTION then keeps its real
// job, which is compensating individual thrusters that are physically wired backwards.
#define DEF_FRAME_REVERSE       0.0f

// FRAME_CLASS / ALLOC_PRIO — geometric thrust allocation (control/allocator).
// 0 keeps the compiled +-1 vectored-8 matrix in mixer.cpp, bit for bit: the old
// eight-thruster vehicle, and the default of every image but the vehicle's own. 1 is the arati-5
// hull, whose roll axis is unactuated. 3 retains the historical proposed order.
// 4 is the owner's seven-thruster Arati order, with the axial unit at the stern.
// See src/control/frames.h and docs/THRUSTER_MAP.md.
// The selector is compiled into every build. -DSROT_ENABLE_GEOMETRIC_FRAMES=0
// builds without it, and then every stored class flies the legacy matrix.
#ifndef SROT_ENABLE_GEOMETRIC_FRAMES
#define SROT_ENABLE_GEOMETRIC_FRAMES 1
#endif
#if defined(SROT_ICM_ARATI_MOUNT) && (!defined(SROT_ICM_CONTROL) || !SROT_ENABLE_GEOMETRIC_FRAMES)
#error "The measured Arati ICM mount requires ICM control and geometric frames"
#endif
// The vehicle's image starts as the hull it is built for: class 4 with the motor
// directions read off the board on 2026-12-14 and driven in water that day (#48).
// A reset to defaults used to leave the old hull's class, which will not arm, and
// motor 4 turning the wrong way.
#ifdef SROT_ICM_ARATI_MOUNT
#define DEF_FRAME_CLASS         4.0f
// Of 0.02, 0.04 and 0.07 all did the same: roll swings 0.35 degrees instead of 1.46 on its point and 0.7 instead of 2.0 on a
// leg, pitch a third, 12 runs each (simulated board). At rest every thruster stopped or turned round 2 to 3 times a second.
#define DEF_MOT_KEEP_TURN       0.04f
#define DEF_MOT_DIRECTIONS      { -1, 1, 1, -1, 1, 1, 1, 1 }
// The pusher draws the bow to port: on twelve legs ahead at 20 % the yaw loop gave -0.0276 to hold it, 0.022 to 0.034 (the pool, 2026-12-18, CTRL_TRACE).
#define DEF_XC_FWD2YAW          (-0.14f)
#else
#define DEF_FRAME_CLASS         0.0f
#define DEF_MOT_KEEP_TURN       0.0f
#define DEF_MOT_DIRECTIONS      { -1, 1, 1, 1, 1, 1, 1, -1 }
#define DEF_XC_FWD2YAW          0.0f
#endif
static constexpr float DEF_MOT_DIR[8] = DEF_MOT_DIRECTIONS;
#define DEF_ALLOC_PRIO          0.0f

// Air is at most this at any pool; the depth zero is taken by itself only below it.
// The highest sea-level pressure ever recorded is 1085 mbar, but 1050 is already past
// any normal weather and is 0.4 m of water over a standard day: a board that restarts
// at swimming depth keeps the 1013.25 default instead of calling that depth zero.
#define BARO_AUTOZERO_MAX_MBAR  1050.0f

// Pulse widths a hobby servo or ESC can be asked for, us. Wider than any fitted here
// (1100 to 1900); it refuses a number that is not a pulse width at all.
#define SERVO_US_MIN            500.0f
#define SERVO_US_MAX            2500.0f

#define DEF_MAG_FIELD_MIN       8.0f        // uT — below this the sensor is dead/shielded
#define DEF_MAG_FIELD_MAX       120.0f      // uT — above this something local dominates
#define DEF_MAG_DECL            0.4f        // deg, E positive (~0.4 E for Bangladesh)

// Pilot command shaping (micro-movements).
#define DEF_PILOT_YAW_RATE      45.0f       // deg/s at full yaw stick (lower = finer)
#define DEF_PILOT_EXPO          0.30f       // stick expo for fine centre resolution
#define DEF_PILOT_SPEED         1.0f        // forward/lateral scale (1 = full)

// Model-based control (Phase 2a) — all default OFF/neutral (behaviour unchanged until
// tuned in the pool). See ALGORITHMS.md §5.
#define DEF_ATC_DRAG_RLL        0.0f        // angular drag feedforward K (torque per rad²/s²)
#define DEF_ATC_DRAG_PIT        0.0f
#define DEF_ATC_DRAG_YAW        0.0f
#define DEF_XC_YAW2RLL          0.0f        // cross-coupling: yaw-rate → counter-roll torque
#define DEF_XC_YAW2PIT          0.0f        // cross-coupling: yaw-rate → counter-pitch torque
#define DEF_TRIM_EN             0.0f        // CoB auto-trim on/off
#define DEF_TRIM_LEAK           0.002f      // per-cycle bleed of the rate I-term into trim
#define DEF_TRIM_MAX            0.30f       // trim clamp (fraction of full torque)

// Indicators
#define DEF_BUZZ_MASK           255.0f      // per-situation buzzer enables (see BUZZ_BIT_*)
#define DEF_THR_BEEP_EN         1.0f        // ESC beacon chirp at power-up (0=off)
#define DEF_BUZZ_DUTY           30.0f       // buzzer drive duty % (lower = less current draw)

// Autotune safety monitor (auto-disarm on a dangerous state during a tune)
#define DEF_ST_ANGLE_MAX        70.0f       // deg — tumbling guard
#define DEF_ST_RATE_MAX         360.0f      // deg/s — spin-out guard
#define DEF_ST_DEPTH_DELTA      2.0f        // m — depth-runaway guard
#define DEF_ST_RPM_MAX          4500.0f     // rpm — over-speed guard. Must sit ABOVE the
                                            // reachable maximum (RPM_MAX default 3600 for a
                                            // T200) or a tune trips its own guard.

// Motor closed-loop RPM control (defaults; MOTOR_TUNE overwrites, cfg frame pushes to Pico)
#define DEF_RPM_KP              0.60f
#define DEF_RPM_KI              0.02f
#define DEF_RPM_FF_A            0.000278f   // norm-throttle per rpm (≈ 1/RPM_MAX); 0 disables FF
#define DEF_RPM_IDLE            0.0f        // dynamic-idle target rpm (0 = stop when centred)
// Blue Robotics T200 tops out near 3600 rpm at 16 V (3075 @ 12 V, 3800 @ 20 V). Asking
// for 4000 made full stick chase an RPM the motor can never reach, so the loop sat
// saturated. Keep DEF_RPM_FF_A ≈ 1/DEF_RPM_MAX when changing this.
#define DEF_RPM_MAX             3600.0f
#define DEF_RPM_FILT            0.30f
#define DEF_RPM_SLEW            0.0f        // max level change/cycle (0 = no slew limit)
// Centre deadband for the RPM loop: |target| below this stops the motor at 3D neutral.
// Was hard-coded at 150 rpm on the Pico, which at RPM_MAX 3600 threw away the first
// 4.2 % of stick travel. 30 rpm keeps a genuine "stopped at centre" without eating the
// usable low end. Pushed to the Pico in the cfg frame.
#define DEF_RPM_MIN_TGT         30.0f       // rpm
// The LIVE open-vs-closed-loop switch, and the operator's call to make. Both the ESP32's
// command mode (task_dshot_rmt) and the Pico's loop enable (pushed in the cfg frame) read
// this one param, so setting it to 1 genuinely switches the whole path. Its boot default is
// THR_RPM_CLOSED_LOOP above.
// The PI's sign bugs are fixed, but the architecture is still wrong for stabilisation —
// prefer THR_TRIM_EN for repeatable thrust. See the note at THR_RPM_CLOSED_LOOP.
#define DEF_RPM_LOOP            ((float)THR_RPM_CLOSED_LOOP)   // 0 = open-loop · 1 = closed-loop RPM (PI)
#define DEF_DSHOT_BIDIR         1.0f        // 1 = bidirectional DShot (RPM telem) · 0 = normal DShot
#define DEF_MTUNE_EN            0.0f        // MOTOR_TUNE disabled until explicitly enabled

// AUTO-mode movement (Jetson-offloaded, RPM-braked)
#define DEF_MOVE_CRUISE_MAX     0.80f       // cap on commanded translation speed
#define DEF_MOVE_ACCEL          1.25f       // speed ramp /s (0→full in 0.8 s), flown 2026-12-15
#define DEF_MOVE_BRAKE_GAIN     0.55f       // reverse-thrust fraction while braking
#define DEF_MOVE_BRAKE_K        0.60f       // brake seconds per unit cruise speed
#define DEF_MOVE_DEPTH_RATE     0.10f       // m/s dive-target ramp: 0.2 overshot 12 cm, 0.1 3.7 cm (2026-12-15)
#define DEF_MOVE_DEPTH_ACC      0.10f       // m/s^2 braking of the dive target into its goal (depth_ramp.h)
// Depth cascade (depth_control.cpp), scored on the depth_dive host case against the
// 2026-12-15 dives. DEPTH_VEL_MAX 0 returns to the single loop (DEPTH_P/I/D).
#define DEF_DEPTH_VEL_MAX       0.10f       // m/s
#define DEF_DEPTH_POS_P         1.0f        // 1/s: 10 cm of error asks 0.1 m/s
#define DEF_DEPTH_VEL_P         1.0f        // pool 2026-12-18 (owner): 2.0 buzzed the heave output at 1.7 Hz into roll/pitch; 1.0 held 1.1 cm sd
#define DEF_DEPTH_VEL_I         0.8f
#define DEF_DEPTH_SEAT_M        0.10f       // m: the hull is 171 mm tall, its centre is the depth
#define DEF_DEPTH_TRIM          0.05f       // heave held at 0.2 m on 2026-12-15 (+0.044 to +0.066)
#define DEF_MOVE_YAW_RATE       45.0f       // default turn rate (deg/s)
#define DEF_MOVE_HOLD_XY        2.0f        // dives and turns hold their point on camera flow; a camera whose place is known 32 cm wrong is still better held (COMPANION_COMMS)
#define DEF_TURN_HOLD_I         1.0f        // board turns hold the yaw rate integrator (auto_turn host case)

// Depth hold maps metre error to normalized heave. D damps the filtered
// vertical rate from timestamped pressure samples.
// Arati 60-case simulation (Compasless/arati_ws#720, 20 Hz Bar30) reported
// worst overshoot of 0.04-0.21 m across ramp/step and lag cases, down
// from 0.38-0.66 m. Confirm in water before treating this as a wet tune.
// Rollback to the earlier water-test gains of P=0.5, I=0.1 and D=0.01.
// Flown 2026-12-15 untethered, holding 0.19-0.22 m (sd 0.8-1.3 cm): D 1.0 x the noisy
// pressure rate reversed the verticals 5-6 times a second; I 0.3 carries the hull's trim.
#define DEF_DEPTH_P             1.2f
#define DEF_DEPTH_I             0.3f
#define DEF_DEPTH_D             0.2f
// Pool 2026-12-15: single 20 Hz pressure samples stepped ~4 cm before each
// roll/pitch jerk, and DEPTH_OUT followed every step (corr 0.99). Both 2, as flown.
#define DEF_DEPTH_FLTE          2.0f
#define DEF_DEPTH_SLEW          0.3f        // pool 2026-12-18: 2.0 -> 0.5 -> 0.3 took the 1-3 Hz heave share from 59 % to 6 %
// Pressure + ICM depth estimator crossover (rad/s), 0 = the differentiated pressure.
// 3: replayed on the 2026-12-15 pool trace, damping noise 0.0111 -> 0.0042 and rate
// tracking 0.056 -> 0.034 m/s with no added lag (src/control/depth_estimator.h).
// Built only with SROT_ICM_CONTROL; elsewhere the parameter has no effect.
#define DEF_DEPTH_EST_W         3.0f

// Depth sensor (Bar30/MS5837) health. Standard samples arrive at ~20 Hz; if none arrives for
// this long the depth reading is treated as INVALID, which blocks DEPTH_HOLD/AUTO and
// switches the SURFACE failsafe to a fixed open-loop ascent (see task_control_loop).
#define DEPTH_STALE_MS          1500
// Open-loop ascent used by the SURFACE failsafe when depth is unavailable — enough to
// surface the vehicle without a depth loop, gentle enough not to breach hard.
#define DEPTH_LOST_ASCENT       0.35f       // 0..1 heave command

// Low-thruster-battery failsafe hold time. The voltage must stay below FS_BAT_VOLTAGE
// continuously for this long before surfacing; any sample above it resets the timer.
// A 4S LiPo driving eight T200s sags well over a volt under load, so an instantaneous
// test would surface the vehicle mid-burst on a perfectly healthy pack. The 2nd board
// already averages its ADC over 500 ms and sends at 4 Hz, so 3 s is ~12 consecutive low
// readings — far too long for a transient, still early enough that a genuinely flat pack
// surfaces with reserve. Leak and GCS-loss are NOT debounced: neither is analogue.
#define FS_BAT_HOLD_MS          3000
// Depth floor. The default is the deepest target any move may command
// (SROT_MOVE_MAX_DEPTH_M), so out of the box only a runaway trips it; set it to the
// venue's depth less a margin. One second of debounce rides out a pressure glitch.
#define DEF_FS_DEPTH_MAX        SROT_MOVE_MAX_DEPTH_M
#define FS_DEPTH_HOLD_MS        1000
// ESC overheat. 2026-12-15, 19.5 deg C water, 30 min armed: the port roll ESC reached
// 83 deg C and still rising, the rest 43-72. The limit sits 17 deg C above that; the
// warning 10 below it. Five seconds rides out a single bad EDT sample.
#define DEF_FS_ESC_TEMP         100.0f
#define FS_ESC_TEMP_WARN_C      10.0f
#define FS_ESC_TEMP_HOLD_MS     5000
// What the limit does. 0 warns and keeps flying (the owner's choice, 2026-12-16: a hot ESC
// must not end a run); 1 also surfaces. Past the limit the warning repeats every
// FS_ESC_TEMP_REPEAT_MS, so it cannot scroll away.
#define DEF_FS_ESC_TEMP_ACT     0.0f
#define FS_ESC_TEMP_REPEAT_MS   30000
// Each ESC's temperature crosses LoRa at most this often (mavlink_bridge.cpp); Bondor
// keeps one 7 s, so every ESC stays shown on the radio alone.
#define LORA_ESC_TEMP_MS        5000

// Failsafe
#define GCS_FAILSAFE_MS         5000        // no GCS HEARTBEAT for this long → failsafe
// Pilot-stick (MANUAL_CONTROL) staleness. Full authority until MANUAL_FRESH_MS, then a linear
// ramp to neutral by MANUAL_DECAY_MS. A ramp, not a cliff: a cliff would make normal piloting
// lurch on a single dropped packet, and the point is to stop driving on stale intent, not to
// punish jitter. Both well inside GCS_FAILSAFE_MS so the sticks are already neutral by the
// time the link failsafe fires. Any real teleop sends at >=10 Hz, so this never engages in
// normal use — it engages exactly when the sender has stopped.
#define MANUAL_FRESH_MS         1000
#define MANUAL_DECAY_MS         1500
// Failsafe end state. A SURFACE failsafe does not disarm, so without this the vehicle sits
// armed and station-keeping at 0 m for ever after a permanent link loss. Disarm once the
// depth has stayed above FS_SURFACE_DEPTH_M continuously for FS_SURFACE_HOLD_MS — the hold
// is what stops a wave slapping the sensor from disarming a vehicle that is still deep.
// Only applies with a working depth sensor; the blind open-loop ascent keeps pushing.
#define FS_SURFACE_DEPTH_M      0.25f       // m — "at the surface" (positive-down)
#define FS_SURFACE_HOLD_MS      5000
// SURFACE raises its depth target at this rate rather than stepping it to 0. A step
// saturated the vertical pair in water (2026-12-14): 3-4.5 cm/s up, nose up to 31 deg.
// Disarmed, the same hull rose ~10 cm/s; this is faster than either.
#define SURFACE_ASCENT_M_S      0.25f
#define SURFACE_TOP_MS          1500        // near the surface and no shallower for this long: it is up
#define SURFACE_UNDER_M         0.06f       // m: held this far under the shallowest it reached
// It aims this far above zero until it rises no further. Zero is where the sensor was zeroed: in the hands of somebody at the edge, some centimetres
// under. Zeroed 12 cm deep, 3 of 10 surfacings brought the hull's back out of the water with 0 here, and 10 of 10 with this (arati_sim, 2026-12-26).
#define SURFACE_PAST_M          0.15f       // m
                                            // (5 s tolerates a few missed beats over lossy LoRa;
                                            //  USB/UDP heartbeat at 1 Hz reliably, so still safe)

// -----------------------------------------------------------------------------
// SECTION 8 — NVS NAMESPACES (Preferences)
// -----------------------------------------------------------------------------
#define NVS_NS_PARAMS           "srot_prm"  // MAVLink parameters
#define NVS_NS_CAL              "srot_cal"  // sensor calibration offsets/scales

// Parameter DEFAULTS schema version. NVS survives a firmware flash (the upload only
// rewrites the app partition), and a stored value always beats its DEF_* default — so
// editing a DEF_* in this file does NOTHING on a board that already has that key saved.
// BUMP THIS to declare "this build's defaults win": on boot, params::init() sees the
// mismatch, rewrites EVERY parameter from its DEF_*, and stores the new version.
//
// WARNING: a bump DISCARDS all user-set parameter values (tuning, pin assignments,
// servo config). Sensor calibration is NOT affected — it lives in NVS_NS_CAL.
//
// BEFORE YOU BUMP THIS: export the parameters from Bondor (Parameters -> Export). Four
// bumps have already silently thrown away a pool tuning session. A bump is the ONLY
// reason to lose params on a reflash — a plain upload preserves NVS.
//
// ADDING a parameter does NOT need a bump: a key that isn't in NVS yet falls back to its
// DEF_*, so new params get their defaults while existing ones keep their stored values.
// Only bump when an EXISTING default must override what boards already have saved.
//
// Bumped to 2: T200 thruster defaults (RPM_MAX/RPM_FF_A) + clearing a stale stored
// RPM_LOOP=0 that MOTOR_TUNE's saveAll() had frozen in.
// Bumped to 3: low-end resolution — MOT_SPIN_MIN 0.10 -> 0.02 and the new RPM_MIN_TGT,
// so a 1% command is a crawl instead of ~26% of full speed.
// Bumped to 4: RPM removed from the attitude path (RPM_LOOP default 0) and replaced by
// the slow thrust normalisation + battery feedforward (THR_TRIM_*, MOT_BAT_V_*).
// NOT bumped for the CAL_*/MAG_* params: they are additions, so existing tuning survives.
#define PARAM_DEFAULTS_VER      4
#define NVS_KEY_DEFAULTS_VER    "p_defver"

// -----------------------------------------------------------------------------
// FIRMWARE BEHAVIOUR REVISION — the cross-repo coordination signal
// -----------------------------------------------------------------------------
// INCREMENT whenever a change alters OBSERVABLE BEHAVIOUR that a partner repo has
// written a workaround for. This is what the ROS workspace should assert on.
//
// Why this exists: their `test_srot_protocol_drift.py` detects our fixes by pattern-matching
// our C++ source — e.g. it greps the `Type::STOP` case for `abort()` to decide whether
// MOVE_STOP still coasts. We fixed MOVE_STOP a different (and necessary) way, so their
// tripwire stayed green while the behaviour changed underneath it. A companion trusting it
// would have kept its host-side brake and braked the hull twice.
//
// Source text is a brittle proxy for behaviour. A number we bump deliberately is not.
//
//   1  Pre-2026-08-01. MOVE_STOP coasts (applies zero braking thrust). A move can be
//      stranded on IN_PROGRESS for ever when a failsafe or mode change displaces AUTO.
//      No SET_MESSAGE_INTERVAL. ESC_STATUS only. DIVE target not clamped.
//   2  2026-08-01 (AUDIT.md R35-R44). MOVE_STOP brakes along the outgoing leg's axis —
//      REMOVE any host-side brake workaround. Every move reaches exactly one terminal ACK,
//      sent ONCE. SET_MESSAGE_INTERVAL/GET_MESSAGE_INTERVAL implemented. ESC_TELEMETRY_1_TO_4
//      and _5_TO_8 emitted alongside ESC_STATUS. DIVE clamped >= 0. TURN/DIVE report real
//      progress. SURFACE zeroes pilot translation/yaw; MANUAL_CONTROL ages out to neutral.
//
// ON THE WIRE: this number is reported in AUTOPILOT_VERSION.middleware_sw_version (we have
// no middleware, so the field was free). Request it with MAV_CMD_REQUEST_MESSAGE(148). A
// companion MUST read it at connect and fail closed, because the alternative -- grepping
// this repo's source from the companion -- both misses behaviour changes and does not work
// at all on a vehicle that has no copy of this repo. 0 means "older than 2026-08-01",
// not "unknown".
//   3  2026-08-02 (AUDIT.md R46-R50). Depth/temperature can now be ABSENT rather than wrong:
//      the Bar30's calibration PROM is validated (CRC-4) and its coefficients are no longer
//      read in a race, so a bad sensor reports itself absent instead of supplying fabricated
//      pressure, depth and temperature. Consequences on the wire:
//        * NAMED_VALUE_FLOAT("WTEMP") is SUPPRESSED when the baro is unhealthy or stale.
//        * SCALED_PRESSURE2 is SUPPRESSED under the same condition (it has no validity field).
//        * SCALED_IMU2.temperature sends 0, MAVLink's "not provided" sentinel.
//        * A board whose PROM fails CRC now REFUSES DEPTH_HOLD / AUTO / PATTERN.
//      Also: SYS_STATUS carries the EXTENDED health bitfield, with LEAK on
//      MAV_SYS_STATUS_SENSOR_LEAK (health bit clear = leak). NAMED_VALUE_FLOAT("LEAK") is
//      DEPRECATED but still sent this release. FS_GCS_SYSID/FS_GCS_COMPID (default 255/191)
//      scope the GCS failsafe to a named companion, in addition to "any station is alive".
//      ESPNOW_EN is tri-state (-1 off / 0 auto / +1 on), so Battery 2 starts populating and
//      the low-thruster-battery failsafe + mixer voltage linearisation become live.
//   4  2026-08-02 (AUDIT.md R51-R54). YAW IS NOW ABSOLUTE BY DEFAULT: MAG_YAW_REF defaults
//      to 1 and is migrated on for boards storing the old 0, so ATTITUDE.yaw / VFR_HUD.heading
//      are a magnetic compass heading rather than relative to wherever the BNO booted. A
//      companion comparing a heading across a vehicle reset will see different numbers than
//      before -- that is the fix, not a regression. Absolute MOVE_TURN (p4=1) now actually
//      turns to the heading it is given. The BNO085's own calibration is persisted to sensor
//      flash, so mag accuracy survives a power cycle instead of restarting at 0; and the mag
//      REPORT stops once the one-shot reference locks (it never fed attitude).
//   5  2026-08-03. BARO JITTER GATE: the barometer is now judged on the VARIANCE of the
//      stream, not only on per-sample plausibility. A failing Bar30 produced 317-874 mbar
//      sample-to-sample on a stationary bench and every reading sat INSIDE the wide
//      plausibility bands, so depth stayed "healthy" while wandering six metres -- and that
//      phantom depth saturated the depth PID and drove all four verticals to full on arming.
//      Peak-to-peak > 15 mbar over an 8-sample window now marks the baro unhealthy, which
//      suppresses WTEMP/SCALED_PRESSURE2 and refuses DEPTH_HOLD/AUTO. Published as BARO_P2P
//      (ungated, so it can explain WHY depth withdrew). Finding and fix requested by
//      the ROS workspace -- BENCH_FINDINGS_FROM_ROS_WORKSPACE_2026-08-02.md.
//   6  2026-08-06. MOTOR_DETECT NOW CONVERGES, AND CANNOT WIPE A GOOD CALIBRATION.
//      Two faults, both found on the 4.5 hull after an in-water session where every axis
//      was reversed and STABILIZE flipped. (a) The detect pulse is driven THROUGH in.dir[],
//      so what it measures is an AGREEMENT, not an absolute direction — storing it as the
//      new absolute cal discarded the correction it was measured through, and the routine
//      converged only when CAL_MDIRn was already +1. A thruster that started inverted
//      stayed inverted through any number of detect runs. It now COMPOSES
//      (cal *= agreement), which is correct from any starting state in one pass and is
//      idempotent. (b) An inconclusive detect defaulted to +1 and STORED it, so a run in
//      air — where 0.30 throttle never crosses the 0.05 rad/s gate — silently reset all
//      eight thrusters to +1, reported SUCCESS and was persisted to flash. It now leaves
//      the stored value untouched and finishes FAIL, which also keeps persist_pending
//      clear so a failed detect can never reach flash. Reported by the ROS workspace.
// Rev 8: DEPTH_ERR / DEPTH_OUT are SUPPRESSED when the depth controller is not running,
// instead of streaming a frozen register. Consumers that gate on them (the ROS workspace refuses to
// arm while |DEPTH_OUT| >= 0.90) must treat absence as "loop not running", not as zero.
// Also adds the repeating CFG config banner and the FS_GCS_COMPID=0 wildcard warning.
//
// Bumped per the ROS workspace Round 8 §8.3: bump when a vehicle in service will FEEL the change,
// even if the code is additive. Suppressing a field is felt.
//
// Rev 9: publishes YAW_REF (yaw_ref::State) so a consumer can tell an ABSOLUTE heading from
// a boot-relative one and gate absolute MOVE_TURN on it (Round 8 §8.8). MAGACC is not a
// proxy for this and must not be used as one.
//
// Rev 8 is a separate number even though it NEVER REACHED HARDWARE -- the ROS workspace already
// adopted "rev 8" in their docs as the DEPTH_ERR/DEPTH_OUT suppression release, and quietly
// widening what that number means is the precise failure §8.3 was written about.
// Rev 10: YAW SENSE IS CORRECTED. BNO_SWAP_ROLL_PITCH was an improper transform (swap x/y,
// keep z = determinant -1), which left the frame left-handed and SILENTLY INVERTED YAW while
// roll and pitch read correctly. Measured in water 2026-08-07: turning right made yaw
// DECREASE; MANUAL was fine (open loop) and STABILIZE/DEPTH_HOLD span the hull.
//
// Caution: ANY HEADING RECORDED AGAINST REV <= 9 HAS THE OPPOSITE SENSE, including absolute
// MOVE_TURN targets. Re-run the mag alignment after flashing.
//
// Also: MOTOR_DETECT decides on the projection of the gyro onto the expected angular
// direction instead of one "dominant" axis (which was degenerate for M5-M8 and produced a
// wrong vertical result), and it now ends DISARMED in MANUAL instead of armed in STABILIZE.
// Rev 11: autotune's limit-cycle validity test is now median + consensus instead of
// min-vs-max, which are the two most outlier-prone values in the sample -- ONE spurious
// crossing used to veto an otherwise clean phase, which is what aborted RollRate in water.
// Sub-physical half-cycles are rejected before sampling, PHASE_TIMEOUT 8 s -> 20 s, and every
// phase now reports n / amplitude / Tu / consensus% (also live as AT_*).
// Rev 12: autotune HOLDS DEPTH through the rate/angle phases (out_thr was left at 0 outside
// the depth phase, so a neutrally buoyant hull surfaced mid-measurement and the relay measured
// a ventilating wallow), adds an amplitude CEILING to reject that class of measurement outright,
// and stops reporting a false CLAMP on the P-only angle families.
// Rev 13: SROT_MOVE REQUIRES ARMED. The movement state machine never consulted the arm
// state, so a move sent while disarmed ran its whole profile with the thrusters silent and
// finished MAV_RESULT_ACCEPTED at 100%. Measured: a 3 m FORWARD "completed" in 3.5 s having
// moved nothing. Consumers that sequence legs on those ACKs (the ROS workspace) would advance an
// entire mission on a dead hull. Now MAV_RESULT_TEMPORARILY_REJECTED + "arm first".
//
// Also adds per-axis ATC_RAT_*_FLTD and the previously absent ATC_RAT_*_FLTT target filter.
// Rev 14: the depth refusal names WHY (jitter / read failures / not initialised) instead of
// one identical "No depth sensor" for three different faults, publishes BARO_HEALTH so an
// INTERMITTENT unhealthy spell is readable from a recording after the fact, and makes the
// jitter threshold a parameter (BARO_JIT_MAX) so it can be raised over UDP at the water
// instead of needing a USB flash mid-session.
// Rev 15: explicit correlated MOTOR_DETECT start/result markers (run ID and
// valid-motor mask); movement reached/timeout/cancel outcomes with sequence-bound
// terminal ACKs; no heartbeat/result fabricated from a missing control snapshot.
// Also: encoder-fault power latch/reason, disarmed output gates and cold RMT stop
// frames, CoB transfer in output units, corrected MS5837 compensation, one command
// dispatch owner for persistence, requester-addressed mission transfers, and
// integer/range validation before motor/servo/relay selector casts.
// See docs/history/BEHAVIOUR_REV_15.md for compatibility and remaining validation limits.
// Rev 16: signed ARC selector, full signed relative TURN, AUTOTUNE rollback,
// disarmed persistence, camera handoff retry and fresh Hall-cut pre-arm refusal.
// Paired with arati_ws #619's native ARC revision gate. See COMPANION_COMMS.md.
// Rev 17 stores PID integral effort in output units and honors zero IMAX.
// Positive Ki changes retain effort. Existing tuning requires wet requalification.
// Rev 18 identifies the propulsion pack in SYS_STATUS and battery functions.
// Both Bar30 profiles now advance conversions/recovery across sensor ticks.
// Rev 19 qualifies the Pico path at arm time and recovers Pico faults through
// acknowledged SURFACE demand and neutral output. Requires paired Pico protocol 2.
// Companion loss applies to AUTO/companion-owned sticks. Bondor manual is independent.
// Revision 20 adds FRAME_CLASS 4 and paired Pico protocol 3 active-output masks.
// Revision 21 runs a velocity model on the board (control/velocity_model.h): thrust
// from measured RPM through the frame, learnt from the downward camera, streamed as
// VM_V / VM_STAT; a fused DIST leg carried by it through a camera gap of up to 3 s
// where it used to end VELOCITY_LOST 400 ms after the last capture.
// Revision 22 carries an axis nothing pushes without a learnt model (source COAST,
// 4): drag can only slow the hull, so the velocity is held and its sigma grows by
// the axis's measured disturbance level and a drag doubt capped at its speed. On
// forward legs and turns the sway axis is never pushed, so rev 21 carried no gap.
// VM_STAT now packs source_x + 8 * source_y + 64 * flags (rev 21: 4 and 16).
// Revision 23 adds POS_HOLD (custom_mode 16, ArduSub's POSHOLD number): DEPTH_HOLD
// plus the point over the floor, held on the downward camera (control/pos_hold.h),
// refused without fresh flow. The HOLD move holds its point on flow too, where it
// used to hold depth and heading only and drift.
// Revision 24 scales only a pilot's MANUAL_CONTROL by the live gain. The companion
// (255/191) is taken as sent: it computed that thrust, and at the power-on gain of
// 0.5 every one of its demands was halved. A host that divides its demand by GAIN
// must stop doing so from this revision.
// Revision 25 puts every vector of SCALED_IMU2 in the body frame (control/body_frame.h).
// Gravity and the magnetic field were in the BNO's own axes while the linear acceleration
// added to gravity was already turned, so motion reached the host on the wrong axes. The
// magnetic yaw reference is taken in the body frame too: before, it was right only at the
// heading where it was taken.
// Revision 26 flies DIST with a turn in p7 as a curve, closed on the camera all the way,
// and a timed leg (FWD, BACK, LEFT, RIGHT, ARC) keeps the effort a hold or a measured leg
// learnt against the current. Before it p7 was ignored: a curve was flown straight, so the
// companion must not send one to an older board.
// Revision 27 reads LANDING_TARGET and flies to it: SROT_MOVE type 11 turns to, lines up with or
// closes on the thing Arati's cameras see, by the place it stands (control/target_track.h,
// control/target_leg.h). Before it the message was parsed and dropped. TGT_REC says every place kept.
// Revision 28 is a measured leg that sets off ahead at 0.25 m/s2 and ends in moving water (#270). The
// wire is as it was. Early builds of it still said 27, so 27 does not tell which legs a board flies.
// Revision 29: SROT_MOVE type 11 takes a stop below zero, to go that far past the thing (into a flare, through a gate) in one
// move, and ends with detail 6 when it felt a touch; and the place of a thing seen counts the hull's own way from the first
// dive, not only once the board has learnt its hull. MOT_KEEP_TURN keeps the four upright thrusters from stopping and starting.
// Revision 30 stops above a thing on the floor that the camera ahead lost metres before: right above it no direction to it is
// asked for, and the move ends REACHED, for the camera below to go on; on the way there it gives up only past 1 m of doubt. 29 gave it up there or never ended.
// Revision 31: the velocity model is used where it was only learnt. It got the motors' speeds 22 % of the time and was trusted in
// none of 18 simulated runs when the camera went; three causes. The Pico forgot a motor's direction each time it was let go for a
// moment or sent the other way, though it turns as it did until it was slow (setRpmDirection); a motor measured standing still counted as unknown (dead_reckoning.cpp, STILL_RPM); and the fit's doubt
// followed what the camera claims and not what the residuals show (velocity_model.h, relSigma). After two minutes of swimming, 10 s
// without the camera are 0.20 m off in the median and 0.39 in 95 of 100, where they were 2.70 and 4.46. Flash the Pico as well: one of the three is there.
// Revision 32: SROT_MOVE type 12 swims a line drawn elsewhere (control/path_leg.h, docs/TRAJECTORY.md): up to 32 points over the
// mission protocol, in the plane or in depth, the bow held, along the line or as each point says, round what must not be touched only
// when asked. A leg leans on the hull's model only when two camera samples are missing: it did so for every sample, on a board that had
// learnt its hull, and the place was 15 cm out with a perfect camera. A leg whose bow is thrown off its heading waits 2 s for it.
// Revision 33 goes on without the camera by everything on board: one filter that never stops (control/inertial_way.h) holds the speed by the
// accelerometer on the gyro's own level, the thrust model and what it learnt of both from the camera. The BNO's level wandered by 0.3 degrees and took
// the ICM's with it, which is 0.03 m/s2; navigation takes that pull back out, control flies as before. A leg takes that filter's speed in a gap, and VM_V tells it.
// SURFACE aims 15 cm past zero, so that a hull zeroed under water still shows its back (SURFACE_PAST_M).
#define SROT_FW_BEHAVIOUR_REV   33
// Marker for the one-shot PM2_VMULT units migration (volts-per-count -> aux trim). A marker,
// not a value test: re-testing the value on every boot would overwrite a small trim the
// operator set deliberately, which is the failure this round removed from PM1_VMULT.
#define NVS_KEY_PM2_MIGRATED    "p_pm2mig"
// Same one-shot mechanism for PM1_VMULT's units change (volts-per-count -> divider ratio, R16).
// PM2 got this migration in R21 and PM1 did not, which is the entire reason a board in the
// vehicle was still reporting 0.01 V a round later. Same marker discipline: run once per board,
// then never touch the operator's value again.
#define NVS_KEY_PM1_MIGRATED    "p_pm1mig"
// Second one-shot for PM1: the volt/curr PIN swap and the 9.8 multiplier. A separate marker
// from p_pm1mig because that one already ran on boards in service -- reusing it would make
// this migration a no-op exactly where it is needed.
#define NVS_KEY_PM1_PINS_MIG    "p_pm1pin"
// One-shot migration for MAG_YAW_REF 0 -> 1. Needed because a PARAM_DEFAULTS_VER boot WRITES
// every row to NVS, so boards already in service hold a stored 0 and would never see the new
// default. Marker-gated like the others: runs once, then the operator's value is theirs.
#define NVS_KEY_MAGREF_MIGRATED "p_mgrmig"
// The same for MOVE_HOLD_XY 1 -> 2 (2026-12-27): a turn holds its point too. Four simulated finals flew the new default on a
// board that had kept the old 1, and nothing said so.
#define NVS_KEY_HOLDXY_MIGRATED "p_hxymig"

// -----------------------------------------------------------------------------
// SECTION 8b — ESP-NOW LINK (P11, receive-only from the 2nd board)
// The 2nd board sends thruster-kill state + an aux voltage; the main board
// displays them (OLED) and streams kill via telemetry. WiFi runs in STA mode on
// Core 0 only. The channel MUST match the 2nd board (its firmware uses ch 1).
// We use ADC1 only, so WiFi does not disturb the battery/leak reads.
// -----------------------------------------------------------------------------
// ESP-NOW is now COMPILED IN (so it can be toggled at runtime via the ESPNOW_EN
// param) but WiFi is only STARTED when ESPNOW_EN=1. Off by default → WiFi never
// starts → no MAVLink contention. Enable ESPNOW_EN once the 2nd board is ready.
// (Setting PMx_SRC=2 only *selects* ESP-NOW as the voltage source; ESPNOW_EN is
// what actually brings the link up.)
#define ESPNOW_ENABLE           1
#define ESPNOW_CHANNEL          1
#define ESPNOW_STALE_MS         2000        // older kill state is UNKNOWN, never CLEAR
#define ESPNOW_AUX_VOLT_MAX     60.0f       // V. Above any pack here (4S is 16.8): a corrupt float

// -----------------------------------------------------------------------------
// SECTION 9 — DEBUG
// NOTE: UART0 is the MAVLink link. Do NOT print human text to Serial in normal
// operation or it corrupts the MAVLink stream. SROT_DEBUG is for bench bring-up
// only, when no GCS is attached.
// -----------------------------------------------------------------------------
#define SROT_DEBUG              0           // 1 = plain-text debug on UART0 (no MAVLink)
