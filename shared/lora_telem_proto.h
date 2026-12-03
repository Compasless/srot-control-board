#pragma once
// =============================================================================
//  SROT LoRa telemetry frame — shared by the control board (TX) and the ground
//  station ESP32 (RX → MAVLink bridge). Compact fixed-size black-box downlink.
//  Version 2. Update both radios together. This framing is internal to LoRa.
//  MAVLink framing, IDs and units on the USB ports are unchanged.
// =============================================================================

#include <stdint.h>
#include <stddef.h>

#define LORA_TELEM_MAGIC0 0xC5
#define LORA_TELEM_MAGIC1 0x54
#define LORA_UPLINK_MAGIC 0xC6

// Radio config — MUST match on both the control board and the ground station.
// 250 kHz BW halves airtime vs the 125 kHz default → fewer half-duplex collisions
// and dropped frames on the bidirectional link (slightly less range; tunable).
#define LORA_FREQ_HZ 433000000L
#define LORA_BW      250000L
#define LORA_SF      7
#define LORA_CR      5

constexpr uint16_t LORA_SLOT_MS = 125;
constexpr uint16_t LORA_SLOT_GUARD_MS = 8; // RX/TX turnaround and software timing margin
constexpr uint16_t LORA_LINK_STALE_MS = 500;
constexpr uint16_t LORA_USB_STALE_MS = 1600;
constexpr uint16_t LORA_UPLINK_MAX = 64;
constexpr uint8_t LORA_REPLY_CHUNK = 37;

// SX127x airtime for the configured SF7/BW250/CR4:5, 8-symbol preamble,
// explicit header and PHY CRC. Round up to a whole millisecond.
static constexpr uint16_t lora_airtime_ms(uint16_t bytes) {
    return (static_cast<uint32_t>(81 + 20 * ((8 * bytes + 43) / 28)) * 128 + 999) / 1000;
}

static constexpr bool lora_fits_slot(uint16_t downlink_bytes, uint16_t uplink_bytes) {
    return lora_airtime_ms(downlink_bytes) + lora_airtime_ms(uplink_bytes) + LORA_SLOT_GUARD_MS
        <= LORA_SLOT_MS;
}

// flags bitmask
#define LT_FLAG_ARMED    (1 << 0)
#define LT_FLAG_LEAK     (1 << 1)
#define LT_FLAG_KILL     (1 << 2)
#define LT_FLAG_THR_LINK (1 << 3)
#define LT_FLAG_DEPTH_VALID (1 << 4)
#define LT_FLAG_ATT_VALID (1 << 5)
#define LT_FLAG_SLOW (1 << 6)
#define LT_FLAG_TEMP_VALID (1 << 7)

#pragma pack(push, 1)
typedef struct {
    uint8_t  magic0;      // 0xC5
    uint8_t  magic1;      // 0x53
    uint16_t seq;
    uint8_t  mode;        // FlightMode
    uint8_t  flags;       // LT_FLAG_*
    int16_t  roll_cd;     // centi-degrees
    int16_t  pitch_cd;
    int16_t  yaw_cd;
    int16_t  depth_cm;    // cm (signed; + = deeper)
    uint32_t boot_id;      // vehicle session, changes at boot
    uint32_t peer_id;      // ground session for the received transaction
    uint16_t uplink_ack;   // admitted uplink transaction, 0 = none
    uint16_t reply_id;     // reliable MAVLink frame appended after this header, or 0
    uint16_t ul_slots;     // valid, distinct uplink slots received
    int8_t ul_snr_qdb;     // signed quarter dB
    uint8_t reply_offset;  // offset into the original MAVLink frame
    uint8_t reply_size;    // total size of that frame
    uint8_t slot_budget_ms; // time remaining in this slot when TX begins
    uint16_t tx_skips;      // slots skipped by the vehicle scheduler
    uint16_t manual_slots;  // fresh stick frames admitted by the vehicle
    uint16_t crc;         // CRC16-CCITT over [0 .. offsetof(crc))
} LoraTelem;

typedef struct {
    uint16_t batt_mv;
    int16_t curr_ca;
    int16_t rpm[8];
    int8_t wtemp_c;
    uint16_t aux_mv;       // 0 = no fresh PM2 data
} LoraSlow;

typedef struct {
    uint8_t magic;
    uint16_t slot;        // must match the current vehicle beacon
    uint32_t peer_id;     // changes on ground/USB session reset
    uint16_t transaction; // 0 for sticks, heartbeat, and an empty reply receipt
    uint16_t reply_ack;   // last delivered reliable MAVLink downlink frame
} LoraUplink;
#pragma pack(pop)

static_assert(sizeof(LoraTelem) == 38 && sizeof(LoraSlow) == 23 && sizeof(LoraUplink) == 11,
              "LoRa wire layout");
static_assert(lora_fits_slot(sizeof(LoraTelem) + sizeof(LoraSlow), LORA_UPLINK_MAX),
              "Ground commands must fit slow-telemetry slots");
static_assert(lora_fits_slot(sizeof(LoraTelem) + LORA_REPLY_CHUNK, sizeof(LoraUplink) + 23),
              "Normal sticks must fit parameter reply slots");

static inline uint16_t lora_telem_crc(const LoraTelem* t) {
    const uint8_t* p = (const uint8_t*)t;
    const size_t n = sizeof(LoraTelem) - sizeof(uint16_t);
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < n; ++i) {
        crc ^= (uint16_t)p[i] << 8;
        for (int b = 0; b < 8; ++b) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}
