#pragma once

// =============================================================================
//  drivers/bar30 — BlueRobotics Bar30 (MS5837-30BA) depth/pressure on I2C Bus0
//  Uses the VENDORED MS5837 driver in lib/MS5837 (see its README — upstream's reset()
//  skipped the PROM-reload delay and the PROM CRC, so coefficients were boot-time luck).
// =============================================================================

#include <Arduino.h>

namespace bar30 {

// Synchronous I2C0 driver callback, only for a refused admission at 0x76.
void noteDeferredTransfer();

struct Sample {
    float pressure_mbar = 0;
    float temp_c = 0;
    float depth_m = 0;    // positive down, relative to the surface reference
    uint32_t stamp_ms = 0; // pressure conversion midpoint on the ESP32 boot clock
};

// Schedule 30BA initialization on Wire. The first poll issues RESET.
void begin();

// SensorRead only. Initiate bus clear, RESET and PROM reload on following polls.
void requestRecovery();

// Advance one conversion or recovery step per sensor tick.
// SAMPLE: `out` holds a new reading (pressure, temperature, and depth against
// `surface_mbar`, from calibration / CalState.baro_zero_mbar, 1013.25 if uncalibrated).
// PENDING: a conversion is under way, `out` is untouched. FAILED: a bus error, an
// implausible sample or a noisy stream; the driver backs off before the next start.
enum class Poll : uint8_t { PENDING, SAMPLE, FAILED };
Poll poll(Sample& out, float surface_mbar);

// Depth of the last SAMPLE against another surface reference (after an auto-zero).
float depthAt(float surface_mbar);

// LIVE health, not a boot-time constant: false when begin() failed (including a PROM CRC
// mismatch) and after consecutive read failures or implausible samples. This is what backs
// `SensorState.baro_valid`, which gates DEPTH_HOLD / AUTO / PATTERN — so it going false
// REFUSES those modes. That is deliberate: fabricated depth on a loop that has never run
// closed is the worse failure.
bool healthy();
// 0 healthy | 1 jitter | 2 read failures | 3 awaiting initialisation/sample.
uint8_t healthReason();

// BARO_INIT augments health reason 3 and preserves the legacy codes.
enum class InitStatus : uint8_t {
    READY = 0,
    WAITING = 1,
    RESET_IO = 2,
    PROM_IO = 3,
    PROM_SHORT = 4,
    PROM_INVALID = 5,
    PRESSURE_INVALID = 6,
};
InitStatus initStatus();
const char* initStatusText();

// Raw calibration PROM word i (0..6), unscaled, for diagnostics. Log these before concluding
// a sensor is bad — it distinguishes a genuinely corrupt PROM from a CRC implementation bug.
uint16_t promWord(uint8_t i);

// True when pressure variability exceeds the health gate. The raw window
// still feeds BARO_P2P, including when a bounded trend passes the gate.
bool  jittery();
float jitterP2P();   // peak-to-peak mbar over the current window

}  // namespace bar30
