#pragma once
// =============================================================================
//  control/body_frame — THE frame every measured vector is in.
//
//      +X  forward (bow)     +Y  starboard     +Z  down
//      roll about X, pitch about Y, yaw about Z: right-handed, so yaw is
//      positive to starboard and heading grows clockwise seen from above.
//
//  Attitude, gyro, accelerometer and magnetometer are all in it before anything
//  combines them. The ICM gets here by its measured mounting rotation
//  (SROT_ICM_*_DEG, tools/icm_mount.py uses this same frame for its six poses).
//  The BNO085 gets here by `fromBno`.
//
//  The thruster table (control/frames.h) is in the CAD's frame instead: X
//  starboard, Y forward, Z up. A vector (x, y, z) here is (y, x, -z) there. The
//  mixer takes demands per axis by name, so no vector crosses between them.
// =============================================================================
#include "config.h"
#include "control/rotation.h"

namespace body_frame {

// The chip sits turned over with its X to starboard. The map is a proper rotation
// (determinant +1) and its own inverse.
inline rotation::Vector fromBno(float x, float y, float z) {
#if BNO_SWAP_ROLL_PITCH
    return {y, x, -z};
#else
    return {x, y, z};
#endif
}

}  // namespace body_frame
