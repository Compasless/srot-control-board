#pragma once
// =============================================================================
//  control/dead_reckoning — the board's always-on velocity model (velocity_model.h)
//
//  Ticked from the control loop every cycle, armed or not: thrust from measured
//  RPM through the active frame, the demand handed to the mixer, the yaw rate,
//  and every new downward-camera sample. It learns from the camera while the
//  camera is there and carries the velocity when it is not. The stream task reads
//  the published copy (VM_V, VM_STAT) so the companion's filter has a velocity in
//  a camera gap that does not drift on the accelerometer alone.
// =============================================================================
#include <stdint.h>
#include "comms/vision_speed_bench.h"

namespace dead_reckoning {

struct Inputs {
    uint64_t now_us = 0;
    uint32_t now_ms = 0;
    float demand_fwd = 0, demand_lat = 0;   // before FRAME_REVERSE, 0 while disarmed
    float yaw_rate = 0;                      // rad/s, clockwise from above positive
    // Level acceleration over north and east, gravity out, by the gyro's own level (inertial_attitude.h, pulled); NaN for none.
    float accel_n = NAN, accel_e = NAN, yaw = NAN;
    uint32_t frame = 0;                      // another number: north is somewhere else now
    const int16_t*  rpm = nullptr;           // signed mechanical RPM per output
    const uint32_t* rpm_stamp_ms = nullptr;  // 0 unless valid with a known direction
    const uint16_t* rpm_magnitude = nullptr;     // what each ESC measures, whichever way it turns
    const uint32_t* rpm_magnitude_ms = nullptr;  // 0 when never measured
    const int8_t*   direction = nullptr;     // effective MOT direction per output
    bool direction_valid = false;
    bool frame_reverse = false;
};

// Bits of Published::flags.
enum : uint8_t {
    FLAG_RPM_KNOWN_X = 1, FLAG_RPM_KNOWN_Y = 2, FLAG_DEMAND_KNOWN_X = 4, FLAG_DEMAND_KNOWN_Y = 8,
    FLAG_REVERSED = 16, FLAG_RPM_INPUT = 32,
    FLAG_CARRIED = 64,   // a learnt model carries both axes for the inputs in use now
    FLAG_WAY = 128,      // the velocity is the one filter's of everything on board (inertial_way.h)
};

struct Published {
    uint64_t t_us = 0;                 // board time the velocity is about
    float vx = 0, vy = 0;              // body velocity, m/s, x forward, y starboard
    float sigma_x = 1, sigma_y = 1;    // 1 sigma, m/s
    uint8_t source_x = 0, source_y = 0;  // velocity_model::Model::Source, 0..4
    uint8_t flags = 0;
    float blind_s = 1e9f;              // since the last camera sample
    // The current the fit in use estimates, body frame, m/s^2, and the larger
    // axis's sigma (velocity_model.h, the b term); NaN before any fit predicts.
    float current_x = NAN, current_y = NAN, current_sigma = NAN;
};

void step(const Inputs& in, const vision_speed_bench::Receiver& camera);
bool latest(Published& out);           // false before the first step

}  // namespace dead_reckoning
