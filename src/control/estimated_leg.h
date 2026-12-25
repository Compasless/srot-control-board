#pragma once
// =============================================================================
//  control/estimated_leg — a measured-distance leg on the velocity estimate.
//
//  distance_leg.h integrates the camera's samples and nothing else. This one
//  reads velocity_estimator's displacement every control tick, on both body
//  axes: the commanded axis is driven to the goal, and the other is held where
//  it started, so a surge leg does not slide.
//
//  It ends in one of two ways. REACHED: inside the tolerance and slow, for long
//  enough. LOST_VELOCITY: the distance covered is no longer known well enough,
//  by the estimator's own variance and not by a fixed age. It never reports
//  REACHED on a position it cannot stand behind.
// =============================================================================
#include "control/velocity_estimator.h"
#include <cmath>
#include <cstdint>

namespace estimated_leg {

struct Limits {
    float tolerance_m    = 0.01f;   // REACHED inside this...
    float cross_tolerance_m = 0.0f; // positive when cross-track settlement is required
    float settle_speed   = 0.03f;   // ...below this speed...
    float settle_s       = 0.40f;   // ...for this long, of fresh camera...
    unsigned min_dwell_observations = 3;  // ...with this many distinct observations in it
    // In a swell the hull never stops: asked for the above it stood at its goal until the leg timed out.
    // Once it has been there, or near_s within near_m of it, each second allows this much more; 0 waits
    // for ever. Not from the moment it is near: still gliding in, ten legs in a row each ended 1.5 cm short.
    float near_m = 0.05f, near_s = 2.0f;
    float ease_mps = 0.0f;          // m of both tolerances a second, to twice near_m
    float ease_mps2 = 0.0f;         // m/s of settle_speed a second, to 0.15 m/s more
    float starved_max_s  = 2.0f;    // at the goal with a stale camera this long: a named failure
    float blind_after_s  = 0.25f;   // no sample for this long counts as blind
    float sigma_budget_m = 0.05f;   // how uncertain the distance covered may become
    // The loops, in physical units so they mean the same on any hull whose
    // thrust model is known: the demand is the wanted acceleration divided by
    // the acceleration a full demand gives.
    float velocity_rad_s = 4.0f;    // speed loop: m/s^2 asked per m/s of speed error
    float integral_per_s = 0.5f;    // and its integral, as a fraction of that per second
    float position_per_s = 1.2f;    // approach: m/s asked per metre left, near the goal
    // Sideways, apart: the pair that pushes sideways also steers. Each time its ask crosses zero the
    // two stop and start again, 25 to 290 ms apart, and the uneven kicks swing the bow; ahead has a
    // thruster of its own. With the camera 180 ms old the numbers above swung it 5.3 degrees in a
    // hold and 7.4 on a leg, these 3.4 and 3.4, and the place is held as well (Arati's simulator,
    // four seas).
    float sway_velocity_rad_s = 2.5f;
    float sway_integral_per_s = 0.65f;
    float sway_position_per_s = 0.8f;
    // And its speed is asked for gradually: the two never start at the same moment, and at full
    // strength that turned the bow 16 degrees, 25 at worst; so, 5 and 6 (same simulator, 0.8 m at 0.3 m/s).
    float sway_accel = 0.3f;        // m/s^2
    // Ahead too, for the camera's sake: its speed is told from half a second of pictures of one
    // steady glide. Pulling away at 0.30 m/s^2 it answers 98 % of the time, at 0.45 half of it,
    // and a leg at full push was given up in its first second, "distance unsure" (Arati's
    // simulator, 48 starts each).
    float surge_accel = 0.25f;      // m/s^2
    float decel          = 0.25f;   // m/s^2: the deceleration the approach plans for
    float fallback_gain  = 0.6f;    // demand per m/s^2 when the thrust model is unknown
    bool combined_output_cap = false;
};

class Controller {
public:
    enum class Status { RUNNING, REACHED, LOST_VELOCITY };

    void configure(const Limits& l) { lim_ = l; }
    // How uncertain the distance may be from now on (a long leg may be more unsure at its end).
    void allowSigma(float metres) { lim_.sigma_budget_m = metres; }

    // Refused unless the estimator has a camera sample to start from.
    bool start(float metres, float cap_mps, bool sway,
               velocity_estimator::Estimator& est) {
        if (!std::isfinite(metres) || !std::isfinite(cap_mps) || !(cap_mps > 0.0f)) return false;
        if (est.blindSeconds() > lim_.blind_after_s) return false;
        est.zeroDisplacement();
        goal_ = metres; cap_ = cap_mps; sway_ = sway;
        position_ = 0; cross_ = 0; integral_ = 0; cross_integral_ = 0; settled_s_ = 0;
        starved_s_ = 0; dwell_observations_ = 0; near_s_ = eased_s_ = 0; asked_[0] = asked_[1] = NAN;
        sigma_m_ = 0; blind_travel_m_ = 0;
        return true;
    }

    // One control tick. `demand_along` drives the commanded axis, `demand_cross`
    // the other; both are zero on any status but RUNNING.
    // `allow_settle` false: never REACHED (a hold). `camera_fresh`: the newest
    // camera observation is young enough to vouch for the hull at rest; a stale
    // one pauses the dwell rather than restarting it, because between two
    // observations the age always climbs (to about 1.5 x the camera period plus
    // its latency), and a restart there meant a slow camera never arrived.
    // `observed`: a new camera observation was taken this tick.
    Status update(const velocity_estimator::Estimator& est, float dt, float output_cap,
                  float& demand_along, float& demand_cross, bool allow_settle = true,
                  bool camera_fresh = true, bool observed = true) {
        demand_along = 0; demand_cross = 0;
        if (!(dt > 0.0f)) return Status::RUNNING;
        const float va = sway_ ? est.vy() : est.vx();
        const float vc = sway_ ? est.vx() : est.vy();
        position_ = est.displacement(sway_);
        cross_    = est.displacement(!sway_);
        sigma_m_  = est.displacementSigma(sway_);

        const bool blind = est.blindSeconds() > lim_.blind_after_s;
        if (blind) blind_travel_m_ += std::fabs(va) * dt;
        // Held velocity with nothing behind it, or a distance no longer known.
        if ((blind && est.source() == velocity_estimator::Estimator::SOURCE_NONE) ||
            sigma_m_ > lim_.sigma_budget_m) {
            return Status::LOST_VELOCITY;
        }

        const float error = remaining();
        const float magnitude = std::fabs(error);
        if (allow_settle && magnitude < lim_.near_m) near_s_ += dt;        // on a curve the goal swims ahead
        if (allow_settle && (eased_s_ > 0.0f || magnitude < lim_.tolerance_m || near_s_ > lim_.near_s)) eased_s_ += dt;
        const float eased = std::fmin(lim_.ease_mps * eased_s_, 2.0f * lim_.near_m);
        const float within = lim_.tolerance_m + eased;
        const float still = lim_.settle_speed + std::fmin(lim_.ease_mps2 * eased_s_, 0.15f);
        const bool cross_settled = lim_.cross_tolerance_m <= 0.0f ||
            (std::fabs(cross_) < lim_.cross_tolerance_m + eased && std::fabs(vc) < still);
        if (allow_settle && cross_settled && magnitude < within && std::fabs(va) < still) {
            if (observed) ++dwell_observations_;
            if (camera_fresh) {
                settled_s_ += dt;
                starved_s_ = 0;
            } else if ((starved_s_ += dt) > lim_.starved_max_s) {
                return Status::LOST_VELOCITY;      // at the goal, but nothing to vouch for it
            }
            if (settled_s_ >= lim_.settle_s && dwell_observations_ >= lim_.min_dwell_observations)
                return Status::REACHED;
        } else {
            settled_s_ = 0;
            starved_s_ = 0;
            dwell_observations_ = 0;
        }

        // The approach: no faster than the cap, than a deceleration it can make,
        // or than the last metres allow.
        const Gains to = gains(sway_), aside = gains(!sway_);
        const float speed = std::fmin(cap_, std::fmin(to.position * magnitude,
                                                      std::sqrt(2.0f * lim_.decel * magnitude)));
        const float reference = ramped(sway_, std::copysign(speed, error), va, dt);
        const float velocity_error = reference - va;
        const float raw = est.holdingDemand(sway_, reference)
                        + perAccel(est, sway_) * to.velocity
                          * (velocity_error + to.integral * integral_);
        // Across the leg: come back to the line it started on.
        const float cross_reference = ramped(!sway_, clamp(-aside.position * cross_, cap_), vc, dt);
        const float cross_error = cross_reference - vc;
        const float cross_raw = est.holdingDemand(!sway_, cross_reference)
            + perAccel(est, !sway_) * aside.velocity
              * (cross_error + aside.integral * cross_integral_);
        demand_along = clamp(raw, output_cap);
        demand_cross = clamp(cross_raw, output_cap);
        if (lim_.combined_output_cap) {
            const float horizontal = std::hypot(raw, cross_raw);
            if (horizontal >= output_cap && horizontal > 0.0f) {
                const float scale = output_cap / horizontal;
                demand_along = raw * scale;
                demand_cross = cross_raw * scale;
                return Status::RUNNING;
            }
        }
        if (std::fabs(raw) < output_cap) integral_ += velocity_error * dt;
        if (std::fabs(cross_raw) < output_cap) cross_integral_ += cross_error * dt;
        return Status::RUNNING;
    }

    // Move the goal to where the hull is now, on both axes, keeping the integrals:
    // they hold the effort that cancels a current, and a reset would let the hull
    // drift until they rebuilt. A station-keep re-anchors while it brakes.
    void reanchor(velocity_estimator::Estimator& est) {
        est.zeroDisplacement();
        goal_ = 0; position_ = 0; cross_ = 0; settled_s_ = 0;
        starved_s_ = 0; dwell_observations_ = 0;
    }
    // The integrals along and across, for carrying across a restarted leg.
    void integrals(float& along, float& across) const { along = integral_; across = cross_integral_; }
    void setIntegrals(float along, float across) {
        if (std::isfinite(along) && std::isfinite(across)) { integral_ = along; cross_integral_ = across; }
    }

    float remaining() const { return goal_ - position_; }
    float travelled() const { return position_; }
    float crossTrack() const { return cross_; }
    // How well the distance covered is known (1 sigma), and how much of it was
    // covered with no camera sample.
    float sigma() const { return sigma_m_; }
    float blindTravel() const { return blind_travel_m_; }
    bool sway() const { return sway_; }

private:
    // The speed asked for grows no faster than the axis's own rate, from the speed the hull
    // starts with; it falls at once.
    float ramped(bool sway, float want, float now, float dt) {
        float& asked = asked_[sway];
        if (!std::isfinite(asked)) asked = now;
        const float grown = (want * asked > 0 ? std::fabs(asked) : 0.0f)
                          + (sway ? lim_.sway_accel : lim_.surge_accel) * dt;
        return asked = clamp(want, grown);
    }
    struct Gains { float velocity, integral, position; };
    Gains gains(bool sway) const {
        return sway ? Gains{lim_.sway_velocity_rad_s, lim_.sway_integral_per_s, lim_.sway_position_per_s}
                    : Gains{lim_.velocity_rad_s, lim_.integral_per_s, lim_.position_per_s};
    }
    // Demand per m/s^2 of wanted acceleration.
    float perAccel(const velocity_estimator::Estimator& est, bool sway) const {
        const float a = est.accelPerDemand(sway);
        return a > 0.0f ? 1.0f / a : lim_.fallback_gain;
    }

    static float clamp(float v, float limit) {
        return v > limit ? limit : (v < -limit ? -limit : v);
    }

    Limits lim_;
    float asked_[2] = {NAN, NAN};   // the speed asked for last, ahead and sideways
    float goal_ = 0, cap_ = 0, position_ = 0, cross_ = 0, integral_ = 0, cross_integral_ = 0;
    float settled_s_ = 0, starved_s_ = 0, near_s_ = 0, eased_s_ = 0;
    unsigned dwell_observations_ = 0;
    float sigma_m_ = 0, blind_travel_m_ = 0;
    bool sway_ = false;
};

}  // namespace estimated_leg
