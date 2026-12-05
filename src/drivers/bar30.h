#pragma once

// =============================================================================
//  drivers/bar30 — BlueRobotics Bar30 (MS5837-30BA) depth/pressure on I2C Bus0
//  Uses the VENDORED MS5837 driver in lib/MS5837 (see its README — upstream's reset()
//  skipped the PROM-reload delay and the PROM CRC, so coefficients were boot-time luck).
// =============================================================================

#include <Arduino.h>

namespace bar30 {

struct Sample {
    float pressure_mbar = 0;
    float temp_c = 0;
    float depth_m = 0;    // positive down, relative to the surface reference
};

// Init the MS5837 in 30BA (Bar30) mode on Wire. Returns false if not connected.
bool begin();

#ifdef SROT_BAR30_OSR8192
// Advance one conversion or recovery step per sensor tick.
// SAMPLE: `out` holds a new reading (pressure, temperature, and depth against
// `surface_mbar`, from calibration / CalState.baro_zero_mbar, 1013.25 if uncalibrated).
// PENDING: a conversion is under way, `out` is untouched. FAILED: a bus error, an
// implausible sample or a noisy stream; the driver backs off before the next start.
enum class Poll : uint8_t { PENDING, SAMPLE, FAILED };
Poll poll(Sample& out, float surface_mbar);

// Depth of the last SAMPLE against another surface reference (after an auto-zero).
float depthAt(float surface_mbar);
#else
// Standard OSR 256 read against the current surface reference.
bool read(Sample& out, float surface_mbar);
#endif

// LIVE health, not a boot-time constant: false when begin() failed (including a PROM CRC
// mismatch) and after consecutive read failures or implausible samples. This is what backs
// `SensorState.baro_valid`, which gates DEPTH_HOLD / AUTO / PATTERN — so it going false
// REFUSES those modes. That is deliberate: fabricated depth on a loop that has never run
// closed is the worse failure.
bool healthy();
// 0 healthy | 1 jitter | 2 read failures | 3 not initialised. Published as BARO_HEALTH so an
// intermittent unhealthy spell is readable after the fact instead of only in the moment.
uint8_t healthReason();

// Raw calibration PROM word i (0..6), unscaled, for diagnostics. Log these before concluding
// a sensor is bad — it distinguishes a genuinely corrupt PROM from a CRC implementation bug.
uint16_t promWord(uint8_t i);

// True when the pressure STREAM is noise even though every sample is individually plausible
// -- a failing sensor produced 317..874 mbar on a stationary bench and the per-sample bands
// passed all of it. Folded into healthy(), so depth withdraws from the stack. Published as
// BARO_P2P for the operator.
bool  jittery();
float jitterP2P();   // peak-to-peak mbar over the current window

}  // namespace bar30
