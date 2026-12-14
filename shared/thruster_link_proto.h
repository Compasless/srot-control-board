#pragma once
// =============================================================================
//  thruster_link_proto — ESP32 <-> RP2350 (Pico 2) co-processor wire protocol
//
//  ONE definition shared by BOTH firmwares (ESP32 `src/` and `pico_thruster/`)
//  so the command/telemetry frame format can never drift. Fixed-length,
//  little-endian, header + CRC16 framed over UART @ 1 Mbaud, request/response
//  at the 500 Hz control rate:
//     ESP32 --Command--> Pico    (8 thruster setpoints + flags)
//     Pico  --Telemetry-> ESP32  (8 RPMs + per-ESC status + fault mask)
//
//  Framing is self-synchronizing: scan for the 2-byte magic, validate CRC16,
//  drop and resync on any garbage. `__attribute__((packed))` guarantees the
//  same layout on both the Xtensa (ESP32) and Cortex-M33 (RP2350) toolchains.
// =============================================================================

#include <stdint.h>

#define TL_NUM_THRUSTERS   8
#define TL_OUT_PERIOD_US  500  // Pico RPM_KI is an integral step per output cycle.

#define TL_MAGIC_CMD_0     0xAA
#define TL_MAGIC_CMD_1     0x55
#define TL_MAGIC_TLM_0     0xAA
#define TL_MAGIC_TLM_1     0x56
#define TL_MAGIC_CFG_0     0xAA
#define TL_MAGIC_CFG_1     0x57
#define TL_MAGIC_ID_1      0x58
#define TL_MAGIC_RPM_1     0x59
#define TL_MAGIC_ESC_1     0x5A
#define TL_MAGIC_EDT_1     0x5B
#define TL_EDT_SCHEMA      1
#define TL_FLAG_EDT        0x40   // request volatile EDT + optional observation frames
#define TL_ESC_SCHEMA      1
#define TL_ESC_WINDOW_MS   1000u
#define TL_ESC_MAX_WINDOW_MS 1100u
#define TL_ESC_SEND_MS     50u
#define TL_ESC_STALE_MS    1250u
#define TL_RPM_SCHEMA      1
#define TL_ID_SCHEMA       1
#define TL_PROTOCOL_REV    3
#define TL_NEUTRAL_START_MS 400u // Continuous neutral, including disarmed output.
#define TL_OUTPUT_GAP_MS     50u // An interrupted Pico output cadence restarts qualification.
#define TL_ID_TIMEOUT_MS   2500u

// Command flags
#define TL_FLAG_ARMED      0x01   // thrusters live (else Pico sends DShot 0 = stop)
#define TL_FLAG_MODE_RPM   0x02   // 0 = raw DShot value in cmd[]; 1 = signed target RPM (Stage 2)
#define TL_FLAG_ESTOP      0x04   // hard stop request from the ESP32
#define TL_FLAG_BEEP       0x08   // one-shot: play a beacon chirp on the ESCs (disarmed only)
#define TL_FLAG_ID_REQUEST 0x20   // optional fast build-ID retry, ignored by older protocol 3 Picos
#define TL_FLAG_ESC_STATS  0x10   // optional reply counters, ignored by older protocol 3 Picos

// Per-ESC status byte (mirrors bidir-DShot extended-telemetry flags where available)
#define TL_ST_RPM_VALID    0x01   // a fresh valid eRPM was decoded this window
#define TL_ST_PRESENT      0x02   // ESC seen recently (any valid telemetry) => connected.
                                  // Clear = no telemetry at all: ESC absent, OR an ESC
                                  // without bidirectional DShot enabled ("not detected").
#define TL_ST_DIR_KNOWN    0x04   // direction inferred from low-speed receipt + applied command
#define TL_ST_REVERSING    0x08   // command direction changed; awaiting low-speed evidence
#define TL_ST_DIR_TRACKED  0x10   // sender implements explicit direction validity
#define TL_ST_STARTING     0x20   // protocol 2: continuous neutral interval still pending
#define TL_ST_WARNING      0x40
#define TL_ST_ALERT        0x80

// --- ESP32 -> Pico : thruster command -----------------------------------------
typedef struct __attribute__((packed)) {
    uint8_t  magic0;                        // TL_MAGIC_CMD_0
    uint8_t  magic1;                        // TL_MAGIC_CMD_1
    uint8_t  seq;                           // rolling sequence (wraps)
    uint8_t  flags;                         // TL_FLAG_*
    int16_t  cmd[TL_NUM_THRUSTERS];         // raw: DShot 3D value 0|48..2047; rpm: signed RPM
    uint8_t  active_mask;                   // protocol 3: disabled outputs always emit DShot 0
    uint16_t crc;                           // CRC16 over all preceding bytes
} tl_cmd_t;
static_assert(sizeof(tl_cmd_t) == 23, "protocol 3 command layout");

// --- Pico -> ESP32 : thruster telemetry ---------------------------------------
typedef struct __attribute__((packed)) {
    uint8_t  magic0;                        // TL_MAGIC_TLM_0
    uint8_t  magic1;                        // TL_MAGIC_TLM_1
    uint8_t  seq;                           // echoes the last command seq acted on
    uint8_t  fault_mask;                    // bit i set = thruster i faulted
    int16_t  rpm[TL_NUM_THRUSTERS];         // mechanical RPM; sign usable only with TL_ST_DIR_KNOWN
    uint8_t  status[TL_NUM_THRUSTERS];      // TL_ST_* per thruster
    uint32_t uptime_ms;                     // Pico millis() — ESP32 detects a Pico reset if this
                                            // jumps backward (definitive "did the Pico reboot?")
    uint16_t crc;                           // CRC16 over all preceding bytes
} tl_tlm_t;

// Identity advertises the required paired command protocol revision.
typedef struct __attribute__((packed)) {
    uint8_t magic0, magic1;
    uint8_t schema, protocol_rev;
    uint8_t target, backend;                // target 2 = RP2350, backend 1 = PIO DShot
    uint8_t build_id[16];                   // first 128 bits of GNU linker SHA-1 build ID
    uint32_t uptime_ms;
    uint16_t crc;
} tl_identity_t;

typedef struct __attribute__((packed)) {
    uint16_t magnitude, sequence;
    uint32_t age_us;                        // age at frame construction on Pico
    int8_t direction;                      // -1/+1 inferred, 0 unknown
    uint8_t flags;                         // DIR_* plus RPM_VALID when age < 50 ms
} tl_rpm_sample_t;

typedef struct __attribute__((packed)) {
    uint8_t magic0, magic1, schema;
    uint64_t boot_us;
    tl_rpm_sample_t sample[TL_NUM_THRUSTERS];
    uint16_t crc;
} tl_rpm_evidence_t;

// One outcome per physical DShot input poll, including unused outputs. This
// optional frame never substitutes for tl_tlm_t or changes output permissions.
typedef struct __attribute__((packed)) {
    uint16_t erpm, edt, crc_error, none;
} tl_esc_counts_t;

typedef struct __attribute__((packed)) {
    uint8_t magic0, magic1, schema;
    uint32_t uptime_ms;                     // end of the Pico observation window
    uint16_t window_ms;
    tl_esc_counts_t counts[TL_NUM_THRUSTERS];
    uint16_t crc;
} tl_esc_stats_t;
static_assert(sizeof(tl_esc_stats_t) == 75, "ESC reply counter schema 1");
static_assert(sizeof(tl_esc_stats_t) <= sizeof(tl_rpm_evidence_t), "UART parser buffer");

// One sample per field per output, tied to the counter window by uptime_ms.
// Zero is a valid measurement. Missing fields have their mask bit clear.
typedef struct __attribute__((packed)) {
    uint8_t magic0, magic1, schema;
    uint32_t uptime_ms;
    uint8_t voltage_valid, temperature_valid, status_valid;
    uint8_t voltage_qv[TL_NUM_THRUSTERS], temperature_c[TL_NUM_THRUSTERS], status[TL_NUM_THRUSTERS];
    uint16_t crc;
} tl_edt_t;
static_assert(sizeof(tl_edt_t) == 36 && sizeof(tl_edt_t) <= sizeof(tl_rpm_evidence_t), "EDT schema 1");

// --- ESP32 -> Pico : RPM closed-loop config (sent on boot + on change) --------
// Lets the ESP32 (and MOTOR_TUNE) set the Pico's per-motor RPM control gains without
// reflashing. Applied when a CRC-valid cfg frame arrives.
typedef struct __attribute__((packed)) {
    uint8_t  magic0;                        // TL_MAGIC_CFG_0
    uint8_t  magic1;                        // TL_MAGIC_CFG_1
    float    kp, ki;                        // PI gains
    float    ff_a;                          // feedforward slope (norm-throttle per rpm)
    float    idle_rpm;                      // dynamic-idle target (0 = stop when centred)
    float    max_rpm;                       // |rpm| that maps to full throttle
    float    filt;                          // measured-rpm IIR alpha (0..1)
    float    slew;                          // max output-level change per cycle (0 = off)
    uint8_t  loop_mode;                     // 0 = open-loop (feedforward), 1 = closed-loop RPM (PI)
    uint8_t  dshot_bidir;                   // 1 = bidirectional DShot (RPM telemetry), 0 = normal DShot
    // Low-end shaping — was hard-coded on the Pico, so retuning meant a rebuild.
    float    spin_min;                      // min |output level| once a target is commanded (MOT_SPIN_MIN)
    float    min_target_rpm;                // |target| below this = stop at neutral (RPM_MIN_TGT)
    uint16_t crc;                           // CRC16 over all preceding bytes
} tl_cfg_t;

// CRC16-CCITT (0x1021, init 0xFFFF) — small, no table, identical on both MCUs.
static inline uint16_t tl_crc16(const uint8_t* d, uint32_t n) {
    uint16_t crc = 0xFFFF;
    for (uint32_t i = 0; i < n; ++i) {
        crc ^= (uint16_t)d[i] << 8;
        for (int b = 0; b < 8; ++b)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

// CRC covers every byte except the trailing 2-byte crc field itself.
static inline uint16_t tl_cmd_crc(const tl_cmd_t* c) {
    return tl_crc16((const uint8_t*)c, sizeof(tl_cmd_t) - sizeof(uint16_t));
}
static inline uint16_t tl_tlm_crc(const tl_tlm_t* t) {
    return tl_crc16((const uint8_t*)t, sizeof(tl_tlm_t) - sizeof(uint16_t));
}
static inline uint16_t tl_cfg_crc(const tl_cfg_t* c) {
    return tl_crc16((const uint8_t*)c, sizeof(tl_cfg_t) - sizeof(uint16_t));
}
static inline uint16_t tl_identity_crc(const tl_identity_t* t) {
    return tl_crc16((const uint8_t*)t, sizeof(tl_identity_t) - sizeof(uint16_t));
}
static inline uint16_t tl_rpm_evidence_crc(const tl_rpm_evidence_t* t) {
    return tl_crc16((const uint8_t*)t, sizeof(tl_rpm_evidence_t) - sizeof(uint16_t));
}
static inline uint16_t tl_edt_crc(const tl_edt_t* t) {
    return tl_crc16((const uint8_t*)t, sizeof(tl_edt_t) - sizeof(uint16_t));
}

static inline uint16_t tl_esc_stats_crc(const tl_esc_stats_t* t) {
    return tl_crc16((const uint8_t*)t, sizeof(tl_esc_stats_t) - sizeof(uint16_t));
}
