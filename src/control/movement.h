#pragma once
// =============================================================================
//  control/movement — Jetson-offloaded motion primitives (AUTO mode).
//
//  One robust state machine for every high-level verb: forward / back / strafe /
//  turn / dive / arc / style / stop / hold. Translation cruises at an open-loop
//  normalised thrust for a duration, then the ESP32 BRAKES (reverse thrust scaled
//  by commanded cruise demand). No measured velocity or position closes this
//  translation path, so stopping distance is not guaranteed. Optional voltage
//  feedforward and RPM-learned trim do not change that contract. The default fast
//  thruster path is open loop; RPM feedback is disabled by default.
//
//  Depth changes are ramped (smooth, no splash); relative turns retain their signed
//  angle and absolute turns take the shortest path. Style uses the spin controller. Heading- and
//  depth-hold run around it (in the control loop): every translate leg LOCKS the
//  heading it started with, and a completed turn locks the heading it was told to
//  reach. Every command is preemptible.
// =============================================================================

#include "control/hold_record.h"
#include <Arduino.h>
#include "config.h"
#include "state_types.h"
#ifdef SROT_FUSED_DISTANCE
#include "control/fused_distance.h"
#include "control/target_track.h"
#include "control/path_leg.h"
#endif

namespace movement {

enum class Type : uint8_t {
    NONE = 0, FWD, BACK, LEFT, RIGHT, TURN, DIVE, STOP, HOLD, STYLE, ARC,
    DIST = SROT_MOVE_DIST_WIRE + 1,
    TARGET = SROT_MOVE_TARGET_WIRE + 1,
    PATH = SROT_MOVE_PATH_WIRE + 1
};

// Demand produced each control cycle.
struct Demand {
    float fwd = 0, lat = 0, yaw = 0;   // normalized surge / sway and STYLE yaw torque
    float yaw_rate_rad_s = NAN;        // finite for a yaw-rate target
    float roll = 0, pitch = 0;         // torque demands — used only when spin=true (STYLE)
    float depth_target = 0;            // smoothed depth setpoint (m)
    float depth_rate = 0;              // that setpoint's speed this tick (m/s, positive down)
    bool  spin = false;                // STYLE: apply roll/pitch/yaw directly (spin controller)
    // One-shot heading lock. Set on the first cycle of a translate/hold leg (the heading
    // the leg began with) and when a TURN reaches its commanded heading. The control loop
    // forwards it to attitude::holdYaw(). Without this the hold target was whatever the
    // attitude loop happened to be latching — correct in practice, but nothing guaranteed
    // it, and a finished TURN settled up to ~1.7° off the heading it was asked for.
    float yaw_lock = 0;                // absolute heading to hold (rad)
    bool  yaw_lock_valid = false;      // true for exactly one cycle
};

// Call on entry to AUTO to latch the depth setpoint to the current depth.
void enter(float cur_depth);
#ifdef SROT_DISTANCE_CONTROL
void setDistanceSample(const vision_speed_bench::Receiver& sample, uint64_t now_us);
#ifdef SROT_FUSED_DISTANCE
void setDistancePose(const fused_distance::Pose& pose);
// What Arati's cameras see (comms/sightings.h): put by the MAVLink task, kept as places by the
// control loop on every tick, whatever flies (target_track.h).
bool offerSighting(const target_track::Sighting& s);
// The line the next PATH swims, put by the MAVLink task before that move is asked for.
void offerPath(const path_leg::Points& p);
void trackTargets(uint64_t now_us);
// TGT_REC, every thing kept, for the companion (DEBUG_FLOAT_ARRAY): 0 format (1), 1 sightings taken,
// 2 refused, then eight a thing: number, ahead, right (m), across, along (1 sigma, m), age (s),
// sightings, 1. False while nothing is kept.
static constexpr unsigned TARGET_FIELDS = 3 + 8 * target_track::Things::KEPT;
struct TargetRecord { float data[TARGET_FIELDS]; };
bool targetRecord(TargetRecord& out);
// POS_HOLD: hold the point in 3-D with the camera, the depth and heading loops doing
// the rest. Entry is refused without fresh flow. Sticks drive the hull; on release it
// brakes and holds where it stopped. Without flow it gives the sticks back, as
// DEPTH_HOLD does, and holds again when flow returns.
bool posHoldEnter();
// `fwd`/`lat` go in as the pilot's demand and come back as the demand to fly.
void posHoldStep(float stick_fwd, float stick_lat, float stick_yaw, float dt,
                 float& fwd, float& lat);
// Which point is held, while a flow hold runs (POS_HOLD, or a HOLD, TURN or DIVE move on flow):
// false otherwise. The control task's own snapshot of its last hold step
// (hold_record.h), so a reader never mixes two steps. `kind` 1 POS_HOLD, 2 HOLD
// move, 3 a TURN or DIVE (MOVE_HOLD_XY); `state` pos_hold::State; `loss` fused_distance::Leg::Loss of the last
// leg that ended.
bool holdSnapshot(hold_record::Snapshot& out);
#endif
#endif

// Start a command. `primary` = duration_s | degrees | depth_m | style-count; `speed` = 0..1
// (translation/arc fwd) | yaw-rate deg/s (turn); `aux` = arc signed yaw-rate / dive descent
// speed; `submode` = turn 0 relative / 1 absolute. cur_yaw (rad), cur_depth (m) at start.
// `held_yaw` is the heading the hull is being held on (attitude::heldHeading()); a move keeps it, and
// a relative turn counts from it. NaN, or further off than a leg may be, and cur_yaw is used.
void start(Type t, float primary, float speed, uint8_t submode, float aux,
           float timeout_s, float cur_yaw, float cur_depth, float held_yaw = NAN);

void abort(float cur_depth = NAN, bool depth_valid = false); // brake, then CANCELLED

// Force the command to its IDLE terminal state immediately, with no brake phase.
//
// Distinct from abort() on purpose. abort() enters PH_BRAKE, which only advances inside
// update() — and update() is only called from the AUTO branch of the control loop. So when
// AUTO is being TAKEN AWAY (a failsafe forcing SURFACE, or an operator/GCS mode change) an
// abort() would leave the command parked in PH_BRAKE for ever: type() never returns to NONE,
// the loop's mv_* publish never sees a falling edge, and the companion's move is stranded on
// COMMAND_ACK IN_PROGRESS indefinitely. That was COMPANION_FEEDBACK.md §1.
//
// Braking is not possible here anyway — the incoming mode owns the thrusters from this cycle
// on, and it is the one that must deal with the remaining momentum. So this reports the
// command finished and gets out of the way.
void cancel(float cur_depth = NAN, bool depth_valid = false,
            MoveOutcome outcome = MoveOutcome::CANCELLED);

// One control step. Sets `running` true while a command executes (false = idle station-keep).
// The depth loop's fused vertical rate (m/s, positive down), NaN when it is not running.
// A dive arrives on it; the Bar30 alone is too noisy to differentiate (movement.cpp).
void setFusedDepthRate(float rate_m_s);
Demand update(float roll, float pitch, float yaw, float gx, float gy, float gz,
              float depth, const int16_t rpm[NUM_THRUSTERS], float dt, bool& running,
              bool attitude_valid, bool depth_valid, uint32_t depth_stamp_ms);

Type    type();       // active command type (NONE when idle)
float   progress();   // 0..1
uint8_t phase();      // internal phase (telemetry)
MoveOutcome outcome(); // retained until start(); not inferred from idle

}  // namespace movement
