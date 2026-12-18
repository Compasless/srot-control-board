#pragma once
// =============================================================================
//  ESP-NOW link: 2nd board (thruster control board)  →  SROT control board
//
//  ONE definition compiled by BOTH sides — src/second_board (sender) and
//  src/drivers/espnow_link (receiver). It used to be hand-copied into a comment on
//  the receiver, which is exactly how two boards end up disagreeing about a wire
//  format that has no version field.
//
//  Broadcast, unacknowledged, ~4 Hz. The receiver registers a plain RX callback
//  with no peer, so the sender broadcasts to FF:FF:FF:FF:FF:FF. Both ends must be
//  on ESPNOW_CHANNEL with WiFi power-save OFF.
//
//  Why it exists: the thruster pack and the electronics pack are DIFFERENT
//  batteries. The SROT board's own ADC measures the electronics/SBC pack, so the
//  thruster-pack voltage can only come from the board that is physically wired to
//  it. Two features on the control board consume it:
//    * mixer::setBatteryVoltage() — thrust linearisation, so a timed move travels
//      the same distance on a full or a flat pack (needs MOT_BAT_V_MAX set).
//    * the low-thruster-battery failsafe (FS_BAT_*).
//  Both are inert until these packets arrive.
//
//  Keep the legacy six-byte power frame unchanged. Optional hull pressure uses
//  its own shorter, versioned frame, ignored by older receivers.
// =============================================================================

#include <stdint.h>

// 'S' — sanity byte, so a stray ESP-NOW frame from unrelated hardware on the same
// channel cannot be mistaken for telemetry.
#define ESPNOW_MSG_MAGIC 0x53

// Send/expect interval. The receiver treats data older than ESPNOW_STALE_MS (2000)
// as absent, so this must stay comfortably faster than that; 4 Hz gives 8x margin.
// The control board low-passes the voltage at ~0.5 Hz anyway, so a faster rate buys
// nothing and only adds airtime.
#define ESPNOW_TX_HZ 4

// Compatible extension of the existing kill byte. Every nonzero value means
// power cut, including values a receiver does not recognize. Older receivers
// use !=0 and therefore retain the correct kill indication for the new fault.
#define ESPNOW_KILL_CLEAR         0
#define ESPNOW_KILL_PHYSICAL      1
#define ESPNOW_KILL_ENCODER_FAULT 2

#define ESPNOW_HULL_PRESSURE_MAGIC   0x48   // 'H'
#define ESPNOW_HULL_PRESSURE_VERSION 1
#define ESPNOW_HULL_PRESSURE_MIN    3000   // 300.0 hPa
#define ESPNOW_HULL_PRESSURE_MAX   11000   // 1100.0 hPa
#define ESPNOW_HULL_PRESSURE_STALE_MS 2500

// The same BME280's air temperature, its own 4-byte frame so the pressure frame
// is unchanged: a receiver that predates it drops it on the magic. Sealed air
// gains about 0.3 kPa per degree C near 101 kPa, so a companion needs both to
// tell a seal going from the electronics warming up.
#define ESPNOW_HULL_TEMP_MAGIC    0x54   // 'T'
#define ESPNOW_HULL_TEMP_VERSION  1
#define ESPNOW_HULL_TEMP_MIN     -4000   // -40.00 C, the BME280's range
#define ESPNOW_HULL_TEMP_MAX      8500   //  85.00 C

#pragma pack(push, 1)
typedef struct {
    uint8_t magic;          // ESPNOW_MSG_MAGIC
    uint8_t thruster_kill;  // 0 live, 1 physical OFF, 2 encoder fault (power cut)
    float   aux_voltage;    // THRUSTER pack voltage, volts
} espnow_from_second_t;     // 6 bytes

typedef struct {
    uint8_t magic;          // ESPNOW_HULL_PRESSURE_MAGIC
    uint8_t version;        // ESPNOW_HULL_PRESSURE_VERSION
    uint16_t pressure_dhpa; // Little endian, 0.1 hPa per count, absolute
} espnow_hull_pressure_t;   // 4 bytes

typedef struct {
    uint8_t magic;          // ESPNOW_HULL_TEMP_MAGIC
    uint8_t version;        // ESPNOW_HULL_TEMP_VERSION
    int16_t temp_cdeg;      // Little endian, 0.01 C per count
} espnow_hull_temp_t;       // 4 bytes
#pragma pack(pop)

// thruster_kill polarity: ANY nonzero means "power removed". Value 2 adds an
// encoder-fault reason without changing the size or existing kill semantics. The
// control board treats a fresh nonzero state as an output inhibit and refuses ordinary
// arming when the source is unknown. The physical switch remains the independent power cut.

#ifdef __cplusplus
static_assert(sizeof(espnow_from_second_t) == 6, "espnow packet must stay 6 bytes");
static_assert(sizeof(espnow_hull_pressure_t) == 4, "unexpected hull pressure packet layout");
static_assert(sizeof(espnow_hull_temp_t) == 4, "unexpected hull temperature packet layout");
#endif
