// =============================================================================
//  control/movement — implementation
// =============================================================================

#include "control/flight_iram.h"
#include "control/movement.h"
#include "comms/mission.h"
#include "control/depth_ramp.h"
#include "control/stunt.h"
#include "control/attitude_control.h"
#include "comms/params.h"
#include "comms/mav_stream.h"
#include "comms/mavlink_bridge.h"   // MAV_SEVERITY_*
#include <math.h>
#include <stdio.h>
#ifdef SROT_DISTANCE_CONTROL
#include "control/distance_leg.h"
#ifdef SROT_DISTANCE_CONTROL
// Not driving anything yet: the estimator-fed leg is compiled here so the board's
// toolchain builds the same header test/native/ proves, ahead of DIST switching
// to it (#124).
#include "control/estimated_leg.h"
#ifdef SROT_FUSED_DISTANCE
#include "control/dead_reckoning.h"
#ifdef SROT_FUSED_DISTANCE
#include "control/pos_hold.h"
#include "control/target_leg.h"
#include "comms/sightings.h"
#endif
#endif
#endif
#endif

namespace movement {

enum { PH_IDLE = 0, PH_CRUISE, PH_BRAKE, PH_TURN, PH_DIVE, PH_STYLE, PH_HOLD, PH_DONE, PH_TARGET, PH_PATH };

static Type     s_type  = Type::NONE;
static uint8_t  s_phase = PH_IDLE;
static uint32_t s_start_ms = 0, s_dur_ms = 0, s_brake_ms = 0, s_timeout_ms = 60000;
static float    s_speed = 0, s_cur_speed = 0;   // commanded / ramped translation speed
static float    s_uf = 0, s_ul = 0;             // surge / sway axis signs
static float    s_yaw_rate = 0;                 // deg/s (turn or arc)
static float    s_target_yaw = 0;               // rad (absolute turn goal)
static float    s_turn_remaining = 0, s_turn_previous_yaw = 0;
static bool     s_turn_relative = false;
static constexpr float PATH_SINK_SHARE = 0.8f;  // of MOVE_DEPTH_RATE: what a drawn line may climb or sink at
static float    s_arc = 0;                      // rad an ARC turns in all, signed; 0 when none is flown
static constexpr float ARC_CATCH_UP = 0.4f;     // of its own rate, at most, to make up what the hull is behind by
// Progress support for the two CLOSED-LOOP phases. TURN and DIVE finish on an error test, not
// a timer, so there is no duration to divide by — they both used to fall through progress()'s
// `default:` and report a constant 0.5. Those are the two verbs a mission most wants to wait
// on (COMPANION_FEEDBACK.md §6), so MV_PROG and COMMAND_ACK.progress carried no information
// exactly where they mattered. `s_span` is the distance to cover latched at start; `s_remain`
// is refreshed by update() from the same error the completion test already computes.
static float    s_span = 0, s_remain = 0;
static constexpr uint32_t SETTLE_MS = 300;
static constexpr uint32_t DEPTH_RATE_WINDOW_MS = 100;
static constexpr uint32_t DEPTH_SETTLE_SAMPLE_AGE_MS = 100;
static constexpr float TURN_ERROR_RAD = 0.03f;
// Further than this off the heading being held, the hull is not holding it: a leg ends there too.
static constexpr float HELD_YAW_MAX_OFF = 0.35f;
#ifdef SROT_FUSED_DISTANCE
static_assert(HELD_YAW_MAX_OFF == fused_distance::Leg::OFF_HEADING, "a leg must accept the heading it is given");
#endif
static constexpr float TURN_SETTLE_RATE_RAD_S = 0.0873f;  // 5 deg/s
// Command-to-motion delay plus the yaw rate loop's lag, fitted from the 2026-12-15
// trace (about 100 ms); test/host/fixtures/auto_turn.cpp holds it across plants.
static constexpr float TURN_LEAD_S = 0.1f;
// A dive has arrived within this of its goal (and slow, for SETTLE_MS). It was 0.15 m.
static constexpr float DIVE_ERROR_M = 0.05f;
static constexpr float DIVE_SETTLE_RATE_M_S = 0.08f;
static bool     s_settling = false;
static uint32_t s_settle_since = 0;
static uint32_t s_depth_rate_base_ms = 0, s_depth_rate_stamp_ms = 0;
static float    s_depth_rate_base_m = 0, s_depth_rate_m_s = 0;
static float    s_depth_ramp = 0, s_depth_goal = 0;   // smoothed / commanded depth setpoint
static bool     s_running = false;
static MoveOutcome s_outcome = MoveOutcome::NONE;
// Pending one-shot heading lock, emitted on the next update() and then cleared.
static float    s_yaw_lock = 0;
static bool     s_yaw_lock_pending = false;
#ifdef SROT_DISTANCE_CONTROL
#ifdef SROT_FUSED_DISTANCE
static fused_distance::Leg s_fused_leg;
// One hold for POS_HOLD and the HOLD verb: the brake, the carried current and
// the recovery when flow returns are the same in both.
static pos_hold::Hold s_pos_hold;
static bool s_hold_on_flow = false;   // this move keeps its point on the camera, not just depth and heading

// The board's model velocity, for a leg (or a hold) to lean on in a camera gap.
static void feedModel() {
    dead_reckoning::Published vm;
    if (!dead_reckoning::latest(vm)) return;
    fused_distance::Leg::ModelSample sample;
    sample.t_us = vm.t_us;
    sample.vx = vm.vx;
    sample.vy = vm.vy;
    sample.sigma = vm.sigma_x > vm.sigma_y ? vm.sigma_x : vm.sigma_y;
    sample.carried = (vm.flags & dead_reckoning::FLAG_CARRIED) != 0;
    sample.whole = (vm.flags & dead_reckoning::FLAG_WAY) != 0;
    s_fused_leg.observeModel(sample);
}
static fused_distance::Pose s_pose;
static target_track::Things s_things;
static target_leg::Controller s_target_leg;
static sightings::Queue<target_track::Sighting, 16> s_sightings;
static hold_record::Seqlock<TargetRecord> s_target_published;
void setDistancePose(const fused_distance::Pose& pose) {
    if (pose.generation != s_pose.generation) s_things.forget();      // its heading is another heading now
    s_pose = pose;
    s_fused_leg.observePose(pose);
}
bool offerSighting(const target_track::Sighting& s) { return s_sightings.put(s); }
static path_leg::Controller s_path_leg;
bool targetRecord(TargetRecord& out) { return s_target_published.read(out) && out.data[10] == 1.0f; }
#else
static distance_leg::Controller s_distance;
#endif
static vision_speed_bench::Receiver s_velocity;
static uint64_t s_velocity_now = 0;
#ifdef SROT_FUSED_DISTANCE
static constexpr float HULL_GAINS = 0.3f;        // m/s^2: the most a leg asks for (estimated_leg.h, sway_accel)
static constexpr float UNKNOWN_SPEED = 0.5f;     // m/s of doubt: as good as not knowing
void trackTargets(uint64_t now_us) {
    static uint32_t taken = 0, refused = 0, last_ms = 0;
    dead_reckoning::Published v;
    const bool known = dead_reckoning::latest(v) && now_us - v.t_us < 100000;
    float sigma = v.sigma_x > v.sigma_y ? v.sigma_x : v.sigma_y;
    // The model holds to the floor camera's speed between its samples. Before it has learnt this hull it says 0.2 m/s of doubt
    // for that; the camera's own, and what a hull can gain since, is less. With the first alone, and a bar of 0.15, the way was
    // not counted at all, and a thing that left the picture stayed 0.6 m ahead while the hull swam past it (simulated board).
    if (s_velocity.fresh(now_us)) {
        const float gained = HULL_GAINS * 1e-6f * float(now_us - s_velocity.capture_us);
        sigma = fminf(sigma, sqrtf(fmaxf(s_velocity.variance_x, s_velocity.variance_y) + gained * gained));
    }
    const bool use = known && sigma < UNKNOWN_SPEED;
    s_things.moved(now_us, s_pose.yaw, use ? v.vx : NAN, use ? v.vy : NAN, use ? sigma : NAN);
    target_track::Sighting s;
    if (s_sightings.take(s)) {                                         // one a tick: 500 a second is plenty
        if (s_things.saw(s)) ++taken; else ++refused;
    }
    if (millis() - last_ms < 100) return;
    last_ms = millis();
    TargetRecord r{};
    r.data[0] = 1; r.data[1] = float(taken); r.data[2] = float(refused);
    const float c = cosf(s_pose.yaw), d = sinf(s_pose.yaw);
    unsigned at = 3;
    for (unsigned i = 0; i < target_track::Things::KEPT; ++i) {
        const target_track::Track& t = s_things[i];
        if (!t.known()) continue;
        const float n = t.north(), e = t.east();
        const float row[8] = {float(t.name()), c * n + d * e, c * e - d * n, t.across(), t.along(), t.age(),
                              float(t.sightings()), 1};
        for (float x : row) r.data[at++] = x;
    }
    s_target_published.write(r);
}
#endif

void setDistanceSample(const vision_speed_bench::Receiver& sample, uint64_t now_us) {
    s_velocity = sample;
    s_velocity_now = now_us;
}
#ifdef SROT_FUSED_DISTANCE
static hold_record::Published s_hold_published;
static uint64_t stepClockUs() { return uint64_t(millis()) * 1000u; }

// Called by the control task after each hold step: the whole record at once.
static void publishHold(uint8_t kind, uint64_t now_us) {
    hold_record::Snapshot s;
    s.step_us = now_us;
    s.kind = kind;
    s.invocation = s_pos_hold.invocation();
    s.anchor = s_pos_hold.anchor();
    s.reacquisitions = s_pos_hold.reacquisitions();
    s.state = uint8_t(s_pos_hold.state());
    s.loss = uint8_t(s_pos_hold.lastLoss());
    s.holding = s_pos_hold.state() == pos_hold::State::BRAKING ||
                s_pos_hold.state() == pos_hold::State::HOLDING;
    s.sigma_m = s_fused_leg.displacementSigma();
    s.capture_us = s_fused_leg.lastCaptureUs();
    s_hold_published.write(s);
}

bool holdSnapshot(hold_record::Snapshot& out) {
    if (!s_hold_published.read(out) || !out.kind) return false;
    // step_us is on the millis() clock (stepClockUs): only its staleness is read here.
    const uint64_t now = stepClockUs();
    return now >= out.step_us && now - out.step_us <= 100000;   // no step for 100 ms: none runs
}

// One tick of a move that stays where it began: the HOLD verb, a turn, a dive.
static void holdPoint(uint8_t kind, float dt, float& fwd, float& lat) {
    if (!s_hold_on_flow) return;
    feedModel();
    float f = 0, l = 0;
    const pos_hold::Event ev = s_pos_hold.step(s_fused_leg, s_velocity_now, s_velocity, dt,
        constrain(g_params.move_cruise_max, 0.0f, 1.0f), 0, 0, 0, 0, 0, f, l);
    publishHold(kind, stepClockUs());
    fwd = f;
    lat = l;
    if (ev.lost)
        mav_stream::queueStatusText(MAV_SEVERITY_WARNING, "HOLD lost flow: depth and heading only");
    if (ev.regained)
        mav_stream::queueStatusText(MAV_SEVERITY_INFO, "HOLD flow back: position held");
}

// A timed leg goes ahead by the clock and across it by the camera: it comes back to the line it began on. Without the floor in sight it is the
// clock alone, as it always was, and the line is taken anew when the floor comes back.
static bool s_keeps_line = false, s_on_line = false;
static void keepLine(float dt, float& fwd, float& lat) {
    if (!s_keeps_line) return;
    feedModel();
    if (!s_on_line) s_on_line = s_fused_leg.startLine(s_ul != 0.0f, s_velocity_now, s_velocity, s_yaw_lock);
    if (!s_on_line) return;
    float f = 0, l = 0;
    const float cap = constrain(g_params.move_cruise_max, 0.0f, 1.0f);
    s_on_line = s_fused_leg.update(s_velocity_now, s_velocity, dt, cap, f, l) == fused_distance::Leg::Status::RUNNING;
    if (!s_on_line) return;
    fwd = constrain(fwd + f, -cap, cap);
    lat = constrain(lat + l, -cap, cap);
}

bool posHoldEnter() {
    feedModel();
    return s_pos_hold.enter(s_fused_leg, s_velocity_now, s_velocity);
}

void posHoldStep(float stick_fwd, float stick_lat, float stick_yaw, float dt,
                 float& fwd, float& lat) {
    feedModel();
    const float pilot_fwd = fwd, pilot_lat = lat;
    const pos_hold::Event ev = s_pos_hold.step(s_fused_leg, s_velocity_now, s_velocity, dt,
        constrain(g_params.move_cruise_max, 0.0f, 1.0f), stick_fwd, stick_lat, stick_yaw,
        pilot_fwd, pilot_lat, fwd, lat);
    publishHold(1, stepClockUs());
    if (ev.lost)
        mav_stream::queueStatusText(MAV_SEVERITY_WARNING, "POS_HOLD lost flow: sticks, depth and heading only");
    if (ev.regained)
        mav_stream::queueStatusText(MAV_SEVERITY_INFO, "POS_HOLD flow back: holding position");
}
#endif
#endif


static float wrapPi(float e) {
    if (!isfinite(e)) return 0.0f;
    // O(1) and bounded. The previous `while (e > PI) e -= 2*PI;` pair was
    // UNBOUNDED: above 2^28 rad, 2*PI is smaller than one ULP, so `e -= 2*PI`
    // is a no-op and the loop never terminates -- on the 500 Hz control task.
    // fmodf also avoids the rounding that repeated subtraction accumulates
    // (at 1e9 deg the old loop was off by 3.0 rad after 2.8e6 iterations).
    e = fmodf(e + (float)M_PI, 2.0f * (float)M_PI);
    if (e < 0.0f) e += 2.0f * (float)M_PI;
    return e - (float)M_PI;
}
static uint32_t brakeMs(float cruise) { return (uint32_t)(g_params.move_brake_k * fabsf(cruise) * 1000.0f); }
// Reverse from the demand the leg REACHED. A leg shorter than its ramp never got
// to the speed it was asked for, and braking from that pushed the hull backwards.
static void brakeFromHere() { s_speed = s_cur_speed; s_brake_ms = brakeMs(s_cur_speed); }

static constexpr float DEGREES_TO_RADIANS = 0.01745329252f;

static bool settled(bool within_limits, uint32_t now) {
    if (!within_limits) {
        s_settling = false;
        return false;
    }
    if (!s_settling) {
        s_settling = true;
        s_settle_since = now;
    }
    return now - s_settle_since >= SETTLE_MS;
}

static bool depthRateSettled(float depth, bool valid, uint32_t stamp, uint32_t now) {
    if (!valid || !isfinite(depth) || !stamp || now - stamp > DEPTH_SETTLE_SAMPLE_AGE_MS) {
        s_depth_rate_base_ms = s_depth_rate_stamp_ms = 0;
        return false;
    }
    if (!s_depth_rate_base_ms) {
        s_depth_rate_base_ms = stamp;
        s_depth_rate_base_m = depth;
        return false;
    }
    const uint32_t elapsed = stamp - s_depth_rate_base_ms;
    if (elapsed >= DEPTH_RATE_WINDOW_MS) {
        s_depth_rate_m_s = (depth - s_depth_rate_base_m) * (1000.0f / elapsed);
        s_depth_rate_stamp_ms = s_depth_rate_base_ms = stamp;
        s_depth_rate_base_m = depth;
    }
    return s_depth_rate_stamp_ms && now - s_depth_rate_stamp_ms <= 2 * DEPTH_RATE_WINDOW_MS &&
           fabsf(s_depth_rate_m_s) <= DIVE_SETTLE_RATE_M_S;
}

static float s_fused_rate_m_s = NAN;
void setFusedDepthRate(float rate_m_s) { s_fused_rate_m_s = rate_m_s; }

// Slow enough to call the dive arrived. The Bar30 differentiated over 100 ms reads its
// +-2 cm noise as +-0.2-0.4 m/s, so a hull holding still never passed and every
// set_depth timed out at 0.20 m (2026-12-18, two 40 s dives). The fused Bar30 + ICM rate
// (depth_estimator.h) is used whenever it runs; the windowed rate is the fallback.
__attribute__((noinline)) static bool diveSlow(float depth, bool valid, uint32_t stamp,
                                               uint32_t now) {
    const bool windowed = depthRateSettled(depth, valid, stamp, now);
    if (!isfinite(s_fused_rate_m_s)) return windowed;
    // No sample-age gate here: the estimator already refuses a stale Bar30 (it is NaN
    // then), and a 100 ms gate reset the settle on every late sample.
    (void)stamp; (void)now;
    return valid && fabsf(s_fused_rate_m_s) <= DIVE_SETTLE_RATE_M_S;
}

void enter(float cur_depth) {
    s_depth_ramp = s_depth_goal = cur_depth;
    s_type = Type::NONE; s_phase = PH_IDLE; s_running = false; s_cur_speed = 0;
    s_yaw_lock_pending = false;
    // Retain the last terminal outcome until a new command starts. AUTO can be
    // re-entered before a previously missed control-state publish is retried.
}

void start(Type t, float primary, float speed, uint8_t submode, float aux,
           float timeout_s, float cur_yaw, float cur_depth, float held_yaw) {
    const float along = isfinite(held_yaw) && fabsf(wrapPi(held_yaw - cur_yaw)) <= HELD_YAW_MAX_OFF
                      ? wrapPi(held_yaw) : cur_yaw;
    s_type = t; s_start_ms = millis(); s_running = true;
    s_outcome = MoveOutcome::NONE;
    s_timeout_ms = (timeout_s > 0) ? (uint32_t)(timeout_s * 1000.0f) : 60000;
    s_speed = constrain(speed, 0.0f, g_params.move_cruise_max);
    s_depth_goal = s_depth_ramp;                 // hold depth unless DIVE
    // Capture the OUTGOING leg's travel axis and speed before they are cleared: STOP has to
    // brake along the axis it is stopping, and this reset ran before the type switch, so
    // PH_BRAKE computed `-0 * gain * 0` = zero thrust. "Brake to a halt" was a coast.
    // (COMPANION_FEEDBACK.md §2 — and only the wire verb was affected, because abort() never
    // touched these fields, so internal preemption braked correctly the whole time.)
    const int8_t prev_uf = s_uf, prev_ul = s_ul;
    const float  prev_speed = s_cur_speed;
    s_uf = s_ul = 0; s_yaw_rate = 0; s_arc = 0;
    s_span = s_remain = 0;
    s_settling = false;
    s_depth_rate_base_ms = s_depth_rate_stamp_ms = 0;
#ifdef SROT_FUSED_DISTANCE
    // A turn or a dive asks for no translation, so a current carried the hull off its
    // point for as long as either ran. With fresh flow they hold it as HOLD does (MOVE_HOLD_XY
    // 1: dives alone). A camera whose offset nobody removed reads a turn as travel, and holding
    // against that moves the hull 1.65 times the offset: still less than the turn itself does.
    // Without a speed at the start it takes the hold as soon as one comes: a hull rocking at the
    // surface has none, and its whole first dive went unheld (0.5 m astern in 1 of 10, simulated).
    s_hold_on_flow = (t == Type::DIVE && g_params.move_hold_xy > 0.5f) ||
                     (t == Type::TURN && g_params.move_hold_xy > 1.5f);
    s_on_line = false;
    s_keeps_line = t == Type::FWD || t == Type::BACK || t == Type::LEFT || t == Type::RIGHT;
    if (s_hold_on_flow) {
        feedModel();
        s_pos_hold.enter(s_fused_leg, s_velocity_now, s_velocity, false);
    }
#endif

    // Lock the heading this command starts with. Every verb that is not itself a
    // heading change gets it, so "go forward 3 s" cannot yaw away mid-leg: the
    // attitude loop is handed an explicit absolute target instead of relying on
    // whatever it last latched. ARC and TURN are excluded — they command yaw.
    switch (t) {
        case Type::FWD: case Type::BACK: case Type::LEFT: case Type::RIGHT:
        case Type::HOLD: case Type::STOP: case Type::DIVE:
#ifdef SROT_DISTANCE_CONTROL
        case Type::DIST:
#endif
#ifdef SROT_FUSED_DISTANCE
        case Type::TARGET:
        case Type::PATH:
#endif
            s_yaw_lock = along; s_yaw_lock_pending = true;
            break;
        default:
            break;
    }

    switch (t) {
#ifdef SROT_DISTANCE_CONTROL
        case Type::DIST: {
#ifdef SROT_FUSED_DISTANCE
            // `aux` is the turn over the leg, in degrees: a curve, or 0 for a straight one.
            const bool started = aux != 0.0f
                ? s_fused_leg.startCurve(primary, speed, aux * DEGREES_TO_RADIANS, s_velocity_now, s_velocity, along)
                : s_fused_leg.start(primary, speed, submode == 1, s_velocity_now, s_velocity, along);
#else
            const bool started = s_distance.start(primary, speed, submode == 1, s_velocity_now, s_velocity);
#endif
            if (!started) {
                mav_stream::queueStatusText(MAV_SEVERITY_WARNING, "DIST lost: no fresh speed to start from");
                s_outcome = MoveOutcome::VELOCITY_LOST;
                s_phase = PH_DONE;
                return;
            }
            s_span = fabsf(primary);
            s_remain = s_span;
            s_phase = PH_CRUISE;
            return;
        }
#endif
#ifdef SROT_FUSED_DISTANCE
        case Type::TARGET:
            feedModel();
            if (!s_target_leg.start(submode, primary, speed, uint8_t(aux), along, s_fused_leg,
                                    s_velocity_now, s_velocity)) {
                mav_stream::queueStatusText(MAV_SEVERITY_WARNING, "TARGET lost: no fresh speed to start from");
                s_outcome = MoveOutcome::VELOCITY_LOST;
                s_phase = PH_DONE;
                return;
            }
            // Turning on the spot: the point is held as in a TURN, when there is flow to hold it on.
            if (!s_target_leg.flies())
                s_hold_on_flow = s_pos_hold.enter(s_fused_leg, s_velocity_now, s_velocity, false);
            s_phase = PH_TARGET;
            return;
        case Type::PATH: {
            feedModel();
            // The points come straight from the mission store, with the check again: an upload that began since the command does not pass it.
            // Slow enough on a slope that the depth target, which goes at MOVE_DEPTH_RATE, keeps up with the line: at 0.15 m/s for its 0.10
            // a hull was 42 cm off a drawn climb (simulated, 2026-12-28).
            path_leg::Limits lim;
            lim.sink = fminf(lim.sink, PATH_SINK_SHARE * g_params.move_depth_rate);
            if (!mission::path(unsigned(primary), uint32_t(aux), &s_path_leg.points()) ||
                !s_path_leg.start(path_leg::Heading(submode & 3), speed, along, cur_depth, s_fused_leg, s_velocity_now, s_velocity,
                                  (submode & 4) != 0, lim)) {
                mav_stream::queueStatusText(MAV_SEVERITY_WARNING, "PATH lost: no fresh speed, or no line to swim");
                s_outcome = MoveOutcome::VELOCITY_LOST;
                s_phase = PH_DONE;
                return;
            }
            s_span = s_remain = s_path_leg.length();
            s_phase = PH_PATH;
            return;
        }
#endif
        case Type::FWD:   s_uf = +1; break;
        case Type::BACK:  s_uf = -1; break;
        case Type::LEFT:  s_ul = -1; break;
        case Type::RIGHT: s_ul = +1; break;
        case Type::ARC:                                             // fwd + signed yaw rate
            s_uf = +1; s_yaw_rate = aux;
            s_arc = aux * DEGREES_TO_RADIANS * primary;
            s_turn_relative = true; s_turn_previous_yaw = cur_yaw;
            s_turn_remaining = s_arc + wrapPi(along - cur_yaw);
            s_target_yaw = wrapPi(along + s_arc);
            break;
        case Type::TURN:
            s_yaw_rate = speed > 1.0f ? speed : g_params.move_yaw_rate;
            if (!(isfinite(s_yaw_rate) && s_yaw_rate > 0.0f)) s_yaw_rate = DEF_MOVE_YAW_RATE;
            s_turn_relative = submode != 1;
            s_turn_previous_yaw = cur_yaw;
            s_target_yaw = wrapPi(primary * DEGREES_TO_RADIANS +
                                  (s_turn_relative ? along : 0.0f));
            s_turn_remaining = s_turn_relative ? primary * DEGREES_TO_RADIANS + wrapPi(along - cur_yaw)
                                               : wrapPi(s_target_yaw - cur_yaw);
            s_span = s_remain = fabsf(s_turn_remaining);
            s_phase = PH_TURN; return;
        case Type::DIVE:
            // Clamp to at or below the surface. COMPANION_COMMS.md documented DIVE p2 as
            // "clamped at >= 0 — you cannot command above the surface" and it was not:
            // depth::setTarget() has no clamp either, and the AUTO path never reaches the
            // one inside depth::update(). A negative target produced sustained ascent — and
            // because the runaway guard references depth::target(), the guard TRACKED the
            // bad setpoint instead of catching it. (COMPANION_FEEDBACK.md §7.)
            s_depth_goal = (primary > 0.0f) ? primary : 0.0f;
            s_span = s_remain = fabsf(s_depth_goal - cur_depth);          // for progress()
            s_phase = PH_DIVE; return;
        case Type::STYLE: {
            int n = (int)primary; if (n < 1) n = 1;
            stunt::start(StuntAxis::ROLL, n * 360.0f, 90.0f);
            s_phase = PH_STYLE; return;
        }
        case Type::STOP:
            // Restore the outgoing leg's axis and speed so PH_BRAKE has something to push
            // against — see the capture at the top of this function. Without this the verb
            // held zero translation for the brake window and the vehicle coasted, which on a
            // hull with no position or velocity estimate is unrecoverable state: nothing on
            // board or on the host knows how far it travelled.
            s_uf = prev_uf; s_ul = prev_ul;
            s_speed = prev_speed;                    // PH_BRAKE scales by s_speed, not s_cur_speed
            s_phase = PH_BRAKE; s_brake_ms = brakeMs(prev_speed); return;
        case Type::HOLD:
            // Station-keep: zero translation, hold the depth latched above and let the
            // attitude loop hold heading (a centred yaw demand latches the current
            // heading). `primary` = seconds to hold; 0 = until the timeout.
            // This used to fall through to `default:` — the command was ACKed and then
            // silently dropped to idle, so HOLD never actually did anything.
            s_dur_ms = (uint32_t)(primary * 1000.0f);
            s_cur_speed = 0;
            s_phase = PH_HOLD;
#ifdef SROT_FUSED_DISTANCE
            // With fresh flow the hold keeps its position too, as a DVL vehicle
            // does; without it, depth and heading only, as before.
            feedModel();
            // A path's hold keeps the point it arrived at, not where braking ends.
            // Taken as soon as a speed comes, when there is none to begin with ("HOLD flow back").
            s_hold_on_flow = s_pos_hold.enter(s_fused_leg, s_velocity_now, s_velocity, false);
            mav_stream::queueStatusText(s_hold_on_flow ? MAV_SEVERITY_INFO : MAV_SEVERITY_WARNING,
                s_hold_on_flow ? "HOLD on flow: position held"
                               : "HOLD without flow: depth and heading only");
            s_hold_on_flow = true;
#endif
            return;
        default:          s_type = Type::NONE; s_phase = PH_IDLE; s_running = false; return;
    }
    // Translation (fwd/back/strafe/arc): cruise for `primary` seconds, then brake.
    s_dur_ms = (uint32_t)(primary * 1000.0f);
    s_cur_speed = 0;
    s_phase = PH_CRUISE;
}

static void stopDepthGoal(float cur_depth, bool depth_valid) {
    // Stop a cancelled/timed-out dive from continuing toward its old destination.
    // The flight caller supplies the existing baro health/freshness gate. With no
    // valid measurement, freeze the command; the caller's sensor-loss mode owns
    // the vehicle. Never adopt NaN as a depth target.
    if (depth_valid && isfinite(cur_depth)) s_depth_ramp = cur_depth;
    s_depth_goal = s_depth_ramp;
}

void abort(float cur_depth, bool depth_valid) {
    if (!s_running) return;
    stopDepthGoal(cur_depth, depth_valid);
    s_outcome = MoveOutcome::CANCELLED;
    s_type = Type::STOP; s_phase = PH_BRAKE; s_start_ms = millis();
    brakeFromHere(); s_running = true;
    // Don't re-latch a heading here: abort is a safety/preemption path and the current
    // hold target is already the right one to brake against.
}

// See the header for why this is not abort(). Straight to the idle terminal state so
// type() reports NONE on the very next publish and the ACK machine can resolve the move.
void cancel(float cur_depth, bool depth_valid, MoveOutcome outcome) {
    if (s_running) s_outcome = outcome;
    stopDepthGoal(cur_depth, depth_valid);
    s_type = Type::NONE; s_phase = PH_IDLE; s_running = false;
    s_cur_speed = 0; s_uf = s_ul = 0; s_yaw_rate = 0; s_arc = 0;
    s_yaw_lock_pending = false;
}

// The yaw rate of an arc that should be `part` (0..1) of its way round: its own, and what makes up for a hull that turns late.
// By rate alone 45 degrees asked ended at 35 and at 21 (simulated, 2026-12-27).
static float arcRate(float part, bool attitude_valid, float yaw) {
    const float rate = s_yaw_rate * DEGREES_TO_RADIANS;
    if (!attitude_valid || !isfinite(yaw)) return part < 1.0f ? rate : 0.0f;
    s_turn_remaining -= wrapPi(yaw - s_turn_previous_yaw);
    s_turn_previous_yaw = yaw;
    const float behind = s_turn_remaining - (1.0f - fminf(part, 1.0f)) * s_arc, most = ARC_CATCH_UP * fabsf(rate);
    return (part < 1.0f ? rate : 0.0f) + constrain(behind * (g_params.ang_yaw_p > 0.0f ? g_params.ang_yaw_p : DEF_ANG_YAW_P), -most, most);
}

// Not in IRAM: with it there the image left about 0.2 KB of IRAM, and ESP-IDF's heap
// setup panicked registering that sliver at boot (2026-12-18, a boot loop). It runs only
// for a board move in AUTO; flash through the cache is how most of the firmware runs.
Demand update(float roll, float pitch, float yaw, float gx, float gy, float gz,
              float depth, const int16_t rpm[NUM_THRUSTERS], float dt, bool& running,
              bool attitude_valid, bool depth_valid, uint32_t depth_stamp_ms) {
    (void)rpm;   // RPM no longer integrated (distance estimate removed; timer-based only)
    Demand d;
    const uint32_t now = millis();

    // Emit any pending heading lock exactly once, then clear it.
    if (s_yaw_lock_pending) {
        d.yaw_lock = s_yaw_lock;
        d.yaw_lock_valid = true;
        s_yaw_lock_pending = false;
    }

    // Record timeout before advancing the ramp. A timed-out dive must stop
    // pursuing its old depth on this very cycle, not merely report itself idle.
    if (s_running && s_phase != PH_BRAKE && s_phase != PH_DONE &&
        (now - s_start_ms) > s_timeout_ms) {
        s_outcome = MoveOutcome::TIMED_OUT;
        stopDepthGoal(depth, depth_valid);
#ifdef SROT_DISTANCE_CONTROL
        if (s_type == Type::DIST || s_type == Type::TARGET || s_type == Type::PATH) {
            s_phase = PH_DONE;
        } else
#endif
        {
            s_phase = PH_BRAKE; s_start_ms = now; brakeFromHere();
        }
    }

    // Depth-target ramp toward the goal, braked into it (depth_ramp.h). Its speed goes
    // to the depth loop as feedforward.
    s_depth_ramp = depth_ramp::step(s_depth_ramp, s_depth_goal, g_params.move_depth_rate,
                                    g_params.move_depth_acc, dt, d.depth_rate);
    d.depth_target = s_depth_ramp;

    switch (s_phase) {
        case PH_CRUISE: {
#ifdef SROT_DISTANCE_CONTROL
            if (s_type == Type::DIST) {
#ifdef SROT_FUSED_DISTANCE
                feedModel();
                const auto status = s_fused_leg.update(s_velocity_now, s_velocity, dt,
                    constrain(g_params.move_cruise_max, 0.0f, 1.0f), d.fwd, d.lat);
                s_remain = fabsf(s_fused_leg.remaining());
                if (s_fused_leg.curving() && status == fused_distance::Leg::Status::RUNNING)
                    d.yaw_rate_rad_s = s_fused_leg.curveYawRate();
                if (status != fused_distance::Leg::Status::RUNNING) {
                    // A settled leg's integrals are the current's effort: the hold
                    // after it (POS_HOLD or a pause) starts with them.
                    if (status == fused_distance::Leg::Status::REACHED)
                        s_pos_hold.remember(s_fused_leg, s_velocity_now);
                    s_outcome = status == fused_distance::Leg::Status::REACHED
                        ? MoveOutcome::REACHED : MoveOutcome::VELOCITY_LOST;
                    if (status != fused_distance::Leg::Status::REACHED) {
                        char why[50];
                        snprintf(why, sizeof(why), "DIST lost: %s, known to %d mm",
                                 fused_distance::lossName(s_fused_leg.loss()),
                                 int(1000.0f * s_fused_leg.displacementSigma()));
                        mav_stream::queueStatusText(MAV_SEVERITY_WARNING, why);
                    }
                    s_phase = PH_DONE;
                }
                s_cur_speed = hypotf(d.fwd, d.lat);
                s_uf = fabsf(d.fwd) >= fabsf(d.lat) ? copysignf(1.0f, d.fwd) : 0.0f;
                s_ul = fabsf(d.fwd) < fabsf(d.lat) ? copysignf(1.0f, d.lat) : 0.0f;
#else
                float thrust = 0;
                const auto result = s_distance.update(s_velocity_now, s_velocity, dt,
                                                       constrain(g_params.move_cruise_max, 0.0f, 1.0f),
                                                       thrust);
                s_remain = fabsf(s_distance.remaining());
                if (result != distance_leg::Controller::Status::RUNNING) {
                    s_outcome = result == distance_leg::Controller::Status::REACHED
                        ? MoveOutcome::REACHED : MoveOutcome::VELOCITY_LOST;
                    s_phase = PH_DONE;
                    break;
                }
                if (s_distance.sway()) d.lat = thrust;
                else d.fwd = thrust;
                s_cur_speed = fabsf(thrust);
                s_uf = s_distance.sway() ? 0.0f : copysignf(1.0f, thrust);
                s_ul = s_distance.sway() ? copysignf(1.0f, thrust) : 0.0f;
#endif
                break;
            }
#endif
            // By the clock alone. It leaned on what the last hold was pushing with until 2026-12-28: after a hold of a second or two that is the brake's
            // push and not a current's, and it shoved the hull aside for the whole leg. A leg that must hold its line is DIST.
            if (s_cur_speed < s_speed) s_cur_speed = min(s_cur_speed + g_params.move_accel * dt, s_speed);
            d.fwd = s_uf * s_cur_speed;
            d.lat = s_ul * s_cur_speed;
            if (s_arc != 0.0f)        // ARC: turn while translating, by the clock
                d.yaw_rate_rad_s = arcRate(float(now - s_start_ms) / float(s_dur_ms), attitude_valid, yaw);
#ifdef SROT_FUSED_DISTANCE
            keepLine(dt, d.fwd, d.lat);
#endif
            if (now - s_start_ms >= s_dur_ms) { s_phase = PH_BRAKE; s_start_ms = now; brakeFromHere(); }
            break;
        }
        case PH_BRAKE: {
            const float g = g_params.move_brake_gain;
            d.fwd = -s_uf * g * s_speed;      // reverse along the travel axis to null momentum
            d.lat = -s_ul * g * s_speed;
#ifdef SROT_FUSED_DISTANCE
            keepLine(dt, d.fwd, d.lat);
#endif
            s_cur_speed = 0;
            const bool arc = s_arc != 0.0f && s_outcome == MoveOutcome::NONE;
            if (arc) d.yaw_rate_rad_s = arcRate(1.0f, attitude_valid, yaw);
            if (now - s_start_ms >= s_brake_ms) {
                if (arc && attitude_valid) {        // what is left of the angle is closed as a turn
                    s_yaw_rate = fabsf(s_yaw_rate); s_span = fabsf(s_arc); s_arc = 0;
                    s_phase = PH_TURN; s_start_ms = now;
                    break;
                }
                if (s_outcome == MoveOutcome::NONE) s_outcome = MoveOutcome::REACHED;
                s_phase = PH_DONE;
            }
            break;
        }
        case PH_TURN: {
#ifdef SROT_FUSED_DISTANCE
            holdPoint(3, dt, d.fwd, d.lat);
#endif
            const bool yaw_valid = attitude_valid && isfinite(yaw);
            if (yaw_valid) {
                // Unwrap each observed step so a relative full turn retains its direction.
                s_turn_remaining = s_turn_relative
                    ? s_turn_remaining - wrapPi(yaw - s_turn_previous_yaw)
                    : wrapPi(s_target_yaw - yaw);
                s_turn_previous_yaw = yaw;
            }
            const float err = s_turn_remaining;
            s_remain = fabsf(err);          // progress() divides this by the latched span
            const bool near = yaw_valid && fabsf(err) < TURN_ERROR_RAD;
            if (near) {
                // Start braking and regulating to the requested heading during settlement.
                d.yaw_lock = s_target_yaw;
                d.yaw_lock_valid = true;
            } else if (yaw_valid) {
                if (g_params.turn_hold_i > 0.0f) attitude::holdYawRateIntegratorThisTick();
                const float max_rate = s_yaw_rate * DEGREES_TO_RADIANS;
#ifdef SROT_ICM_CONTROL
                // Brake on the curve the shaped rate can follow (2026-12-15: each 90
                // overshot ~3.7 degrees on err * gain; test/host/fixtures/auto_turn.cpp).
                // Brake against where the hull will be one plant delay from now, not
                // where it is: ~100 ms from command to motion was fitted in water.
                const float lead = attitude::headingRate({gx, gy, gz}) * TURN_LEAD_S;
                d.yaw_rate_rad_s = attitude::headingClosingRate(
                    isfinite(lead) ? err - lead : err, max_rate);
#else
                const float gain = g_params.ang_yaw_p > 0.0f ? g_params.ang_yaw_p : DEF_ANG_YAW_P;
                d.yaw_rate_rad_s = constrain(err * gain, -max_rate, max_rate);
#endif
            }
#ifdef SROT_ICM_CONTROL
            const float turnRate = attitude::headingRate({gx,gy,gz});
#else
            const float turnRate = gz;
#endif
            if (settled(near && isfinite(turnRate) && fabsf(turnRate) <= TURN_SETTLE_RATE_RAD_S, now)) {
                s_phase = PH_DONE;
                s_outcome = MoveOutcome::REACHED;
            }
            break;
        }
#ifdef SROT_FUSED_DISTANCE
        case PH_TARGET: {
            if (s_target_leg.flies()) feedModel();
            else holdPoint(3, dt, d.fwd, d.lat);
            if (s_pose.acceleration_us) s_target_leg.feel(s_pose.ax, dt);
            {
                float n, e;
                target_leg::inTheWay(s_things, s_target_leg.name(), n, e);
                s_target_leg.keepClear(n, e);
            }
            float heading = yaw, f = 0, l = 0;
            const auto status = s_target_leg.step(s_things.find(s_target_leg.name()), s_fused_leg, s_velocity_now, s_velocity, yaw, dt,
                constrain(g_params.move_cruise_max, 0.0f, 1.0f), heading, f, l);
            if (s_target_leg.flies()) { d.fwd = f; d.lat = l; }
            if (isfinite(heading)) { d.yaw_lock = wrapPi(heading); d.yaw_lock_valid = true; }
            s_remain = s_target_leg.left();
            if (s_remain > s_span) s_span = s_remain;
            if (status == target_leg::Status::RUNNING) break;
            if (status == target_leg::Status::REACHED) {
                if (s_target_leg.flies()) s_pos_hold.remember(s_fused_leg, s_velocity_now);
                s_outcome = s_target_leg.hit() ? MoveOutcome::TOUCHED : MoveOutcome::REACHED;
                if (s_target_leg.jolt() > 0.0f) {
                    char how[50];
                    snprintf(how, sizeof(how), "TARGET %u passed, jolt %.2f m/s", unsigned(s_target_leg.name()), double(s_target_leg.jolt()));
                    mav_stream::queueStatusText(MAV_SEVERITY_INFO, how);
                }
            } else if (status == target_leg::Status::NOT_SEEN) {
                mav_stream::queueStatusText(MAV_SEVERITY_WARNING, "TARGET lost: not seen");
                s_outcome = MoveOutcome::TARGET_LOST;
            } else {
                char why[50];
                snprintf(why, sizeof(why), "TARGET lost: %s", fused_distance::lossName(s_fused_leg.loss()));
                mav_stream::queueStatusText(MAV_SEVERITY_WARNING, why);
                s_outcome = MoveOutcome::VELOCITY_LOST;
            }
            s_phase = PH_DONE;
            break;
        }
        case PH_PATH: {
            feedModel();
            {
                float n, e;
                target_leg::inTheWay(s_things, 0, n, e);
                s_path_leg.keepClear(n, e);
            }
            float heading = yaw, down = depth;
            const auto status = s_path_leg.step(s_fused_leg, s_velocity_now, s_velocity, dt,
                constrain(g_params.move_cruise_max, 0.0f, 1.0f), heading, down, d.fwd, d.lat);
            if (isfinite(heading)) { d.yaw_lock = wrapPi(heading); d.yaw_lock_valid = true; }
            // The line's depth is smooth and as slow as the hull: held as it is, with its speed fed forward. Through the ramp of a dive it came late.
            s_depth_goal = constrain(down, 0.0f, SROT_MOVE_MAX_DEPTH_M);
            if (fabsf(s_depth_goal - s_depth_ramp) <= 2.0f * g_params.move_depth_rate * dt) {
                d.depth_rate = (s_depth_goal - s_depth_ramp) / dt;
                s_depth_ramp = s_depth_goal;
            }
            s_remain = s_path_leg.left();
            if (status == path_leg::Status::RUNNING) break;
            char how[50];
            if (status == path_leg::Status::REACHED) {
                s_pos_hold.remember(s_fused_leg, s_velocity_now);
                s_outcome = MoveOutcome::REACHED;
                snprintf(how, sizeof(how), "PATH swum, %d cm behind at most", int(100.0f * s_path_leg.worst() + 0.5f));
            } else {
                s_outcome = MoveOutcome::VELOCITY_LOST;
                snprintf(how, sizeof(how), "PATH lost: %s, %d cm left", fused_distance::lossName(s_fused_leg.loss()), int(100.0f * s_path_leg.left()));
            }
            mav_stream::queueStatusText(status == path_leg::Status::REACHED ? MAV_SEVERITY_INFO : MAV_SEVERITY_WARNING, how);
            s_phase = PH_DONE;
            break;
        }
#endif
        case PH_DIVE: {
#ifdef SROT_FUSED_DISTANCE
            holdPoint(3, dt, d.fwd, d.lat);
#endif
            s_remain = fabsf(depth - s_depth_goal);   // progress() divides by the latched span
            const bool slow = diveSlow(depth, depth_valid, depth_stamp_ms, now);
            if (settled(slow && fabsf(s_depth_ramp - s_depth_goal) < 0.01f &&
                        s_remain < DIVE_ERROR_M, now)) {
                s_phase = PH_DONE; s_outcome = MoveOutcome::REACHED;
            }
            break;
        }
        case PH_STYLE: {
            bool spinning = stunt::update(roll, pitch, gx, gy, gz, dt, d.roll, d.pitch, d.yaw);
            d.spin = true;
            if (!spinning) { s_phase = PH_DONE; d.spin = false; s_outcome = stunt::outcome(); }
            break;
        }
        case PH_HOLD:
            // d.yaw stays zero, so the attitude loop holds heading and the depth ramp
            // the latched depth. On flow, the leg holds the start point; when it loses
            // the velocity the hold carries on without it rather than ending the verb.
            // A 0-second hold runs until the global timeout brakes it out.
#ifdef SROT_FUSED_DISTANCE
            holdPoint(2, dt, d.fwd, d.lat);
#endif
            if (s_dur_ms && (now - s_start_ms) >= s_dur_ms) {
                s_phase = PH_DONE; s_outcome = MoveOutcome::REACHED;
            }
            break;
        case PH_DONE:
            s_type = Type::NONE; s_phase = PH_IDLE; s_running = false;
            break;
        case PH_IDLE:
        default:
            s_running = false;
            break;
    }
    running = s_running;
    return d;
}

Type    type()     { return s_type; }
uint8_t phase()    { return s_phase; }
MoveOutcome outcome() { return s_outcome; }

float progress() {
    if (!s_running) return 1.0f;
    const uint32_t now = millis();
    switch (s_phase) {
        case PH_CRUISE:
#ifdef SROT_DISTANCE_CONTROL
            if (s_type == Type::DIST) return constrain(1.0f - s_remain / s_span, 0.0f, 0.99f);
#endif
            return s_dur_ms ? constrain((float)(now - s_start_ms) / (float)s_dur_ms, 0.0f, 0.9f) : 0.5f;
        case PH_BRAKE:  return 0.9f + (s_brake_ms ? 0.1f * constrain((float)(now - s_start_ms) / (float)s_brake_ms, 0.0f, 1.0f) : 0.1f);
        case PH_STYLE:  return stunt::progress();
        case PH_HOLD:   return s_dur_ms ? constrain((float)(now - s_start_ms) / (float)s_dur_ms, 0.0f, 0.99f) : 0.5f;
        // TURN and DIVE are closed-loop, so progress is the fraction of the latched span
        // covered, not elapsed time. Capped at 0.99 like PH_HOLD: only the terminal state
        // reports 1.0, so a client can distinguish "nearly there" from "done".
        case PH_TURN:
        case PH_TARGET:
        case PH_PATH:
        case PH_DIVE:   return (s_span > 1e-3f)
                               ? constrain(1.0f - s_remain / s_span, 0.0f, 0.99f)
                               : 0.99f;   // asked to go where we already are
        default:        return 0.5f;
    }
}

}  // namespace movement
