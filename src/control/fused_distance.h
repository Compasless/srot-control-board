#pragma once

#include "comms/vision_speed_bench.h"
#include "control/estimated_leg.h"

namespace fused_distance {

struct Pose {
    uint64_t attitude_us = 0, acceleration_us = 0;
    uint32_t generation = 0;
    float roll = 0, pitch = 0, yaw = 0;
    float ax = 0, ay = 0, az = 0;
    float level_n = 0, level_e = 0;     // m/s^2, to add to the level acceleration: the gyro's own level in place of the BNO's (inertial_attitude.h, pulled)

    Pose() = default;
    Pose(uint64_t attitude, uint64_t acceleration, float r, float p, float y,
         float accel_x, float accel_y, float accel_z, uint32_t reset_generation = 0)
        : attitude_us(attitude), acceleration_us(acceleration), generation(reset_generation), roll(r), pitch(p), yaw(y),
          ax(accel_x), ay(accel_y), az(accel_z) {}
};

class Leg {
public:
    using Status = estimated_leg::Controller::Status;

    // The board's model velocity (dead_reckoning.h): body frame, its sigma, and
    // whether a learnt model is carrying it rather than holding a guess.
    struct ModelSample {
        uint64_t t_us = 0;
        float vx = 0, vy = 0, sigma = 1;
        bool carried = false;
        bool whole = false;         // of everything on board (inertial_way.h): its speed is taken as it is
    };
    // Every tick. Kept for MODEL_HISTORY steps so a gap is aided at an instant
    // older than any camera sample still in flight.
    void observeModel(const ModelSample& m) {
        if (!m.t_us || !std::isfinite(m.vx) || !std::isfinite(m.vy) || !(m.sigma > 0.0f)) return;
        // One sample per 10 ms step; the ticks between are not needed at that age.
        if (model_count_ && m.t_us < model_[(model_next_ + model_capacity - 1) % model_capacity].t_us + 10000)
            return;
        model_[model_next_] = m;
        model_next_ = (model_next_ + 1) % model_capacity;
        if (model_count_ < model_capacity) ++model_count_;
    }

    void observePose(const Pose& pose) {
        if (pose.generation != pose_.generation) {
            next_ = count_ = 0;
            last_heading_us_ = 0;
        }
        pose_ = pose;
        if (!std::isfinite(pose.yaw) || !pose.attitude_us || pose.attitude_us <= last_heading_us_)
            return;
        // At most 100 Hz of heading history, long enough for the camera's capture age.
        if (count_ && pose.attitude_us - last_heading_us_ < 10000) return;
        history_[next_] = {pose.attitude_us, pose.yaw};
        next_ = (next_ + 1) % history_capacity;
        if (count_ < history_capacity) ++count_;
        last_heading_us_ = pose.attitude_us;
    }

    // Station-keeping: a leg with no distance that never ends on settling, so the
    // hull is held on the point it started on, along and across, for as long as
    // the caller runs it (the HOLD verb's duration).
    bool startHold(float speed, uint64_t now, const vision_speed_bench::Receiver& sample) {
        if (!start(0.0f, speed, false, now, sample)) return false;
        hold_ = true;
        return true;
    }
    bool holding() const { return hold_; }

    // A hold whose point is set from outside, every tick: where a seen thing stands (target_leg.h).
    // What it stands on is the camera ahead, so the way covered may be as unsure as it likes.
    bool startAim(float speed, uint64_t now, const vision_speed_bench::Receiver& sample, float heading) {
        if (!start(0.0f, speed, false, now, sample, heading)) return false;
        hold_ = aimed_ = true;
        aim_cap_ = speed;
        asked_x_ = estimator_.vx(); asked_y_ = estimator_.vy();
        sum_x_ = sum_y_ = lead_x_ = lead_y_ = 0;
        return true;
    }
    // A leg driven by the clock along `heading` (ahead, or sideways when `sway`): only what lies across it is held here, on the line it
    // began on. update() gives the push across, and nothing along: that is the clock's.
    bool startLine(bool sway, uint64_t now, const vision_speed_bench::Receiver& sample, float heading) {
        if (!startAim(LINE_SPEED, now, sample, heading)) return false;
        line_ = true;
        line_sways_ = sway;
        return true;
    }
    // The point, metres ahead of and to the right of the hull on the leg's heading; an axis not
    // given keeps the point it holds.
    void aim(bool x, float ahead, bool y, float right) {
        estimator_.shiftDisplacement(x ? -ahead - estimator_.displacement(false) : 0.0f,
                                     y ? -right - estimator_.displacement(true) : 0.0f);
    }

    // For a leg that goes on by what the hull's model says of its way, for so long at the most. After startAim.
    void goBlindFor(uint64_t us) { blind_max_us_ = us; }

    // The point runs (path_leg.h): moved on by so much on the leg's own axes, and its speed there, which the hull is to have as well.
    void chase(float on_x, float on_y, float vx, float vy) {
        estimator_.shiftDisplacement(-on_x, -on_y);
        lead_x_ = vx; lead_y_ = vy;
    }
    // The hull, from the point it is held on, by the leg's own axes.
    void fromPoint(float& x, float& y) const { x = estimator_.displacement(false); y = estimator_.displacement(true); }
    float shortOf() const { return std::hypot(estimator_.displacement(false), estimator_.displacement(true)); }

    // A curve: `metres` along an arc that turns the hull by `turn` radians on the way.
    // The held point runs along it, from rest to rest, at up to `speed`; the hull is held on
    // the point by the same loop that holds it still, so a current does not bend the curve.
    // Metres astern run it backwards; the turn keeps its sign.
    bool startCurve(float metres, float speed, float turn, uint64_t now,
                    const vision_speed_bench::Receiver& sample, float heading = NAN) {
        if (!(std::fabs(metres) > 0.0f) || !std::isfinite(turn)) return false;
        if (!start(0.0f, speed, false, now, sample, heading)) return false;
        curve_m_ = metres;
        curve_turn_ = turn;
        curve_cap_ = speed;
        curve_gone_ = curve_speed_ = 0;
        return true;
    }
    bool curving() const { return curve_m_ != 0.0f; }
    // The yaw rate that keeps the hull along the curve, with a rad/s for each radian it is off
    // the heading it should have now: a yaw loop gives a little less than it is asked for.
    float curveYawRate() const {
        return curve_speed_ * curve_turn_ / std::fabs(curve_m_) + angle(curveHeading() - pose_.yaw);
    }
    float curveHeading() const {
        return reference_yaw_ + curve_turn_ * curve_gone_ / std::fabs(curve_m_);
    }
    bool curveRunOut() const { return curve_gone_ >= std::fabs(curve_m_); }
    // Hold the point the hull is at now (braking: the anchor follows until it stops).
    void reanchor() { controller_.reanchor(estimator_); }
    float speed() const { return std::hypot(estimator_.vx(), estimator_.vy()); }
    // Move the held point by a body-frame step (metres): the hull is then that
    // far short of it, and the leg's own loop carries it there.
    void nudge(float forward, float right) {
        float x, y;
        rotate(pose_.yaw - reference_yaw_, forward, right, x, y);
        estimator_.shiftDisplacement(-x, -y);
    }
    float heading() const { return reference_yaw_; }
    // The current-cancelling integrals, as an earth-frame pair, so a new hold at
    // another heading starts with them instead of from zero.
    // A sway leg's along axis is the leg frame's y.
    void integralsEarth(float& north, float& east) const {
        if (aimed_) { rotate(reference_yaw_, sum_x_, sum_y_, north, east); return; }
        float a, c;
        controller_.integrals(a, c);
        const bool sway = controller_.sway();
        rotate(reference_yaw_, sway ? c : a, sway ? a : c, north, east);
    }
    void setIntegralsEarth(float north, float east) {
        float x, y;
        rotate(-reference_yaw_, north, east, x, y);
        if (aimed_) { if (std::isfinite(x) && std::isfinite(y)) { sum_x_ = x; sum_y_ = y; } return; }
        const bool sway = controller_.sway();
        controller_.setIntegrals(sway ? y : x, sway ? x : y);
    }
    // An earth-frame effort as the hull's demand at its heading now.
    void toBody(float north, float east, float& forward, float& right) const {
        rotate(-pose_.yaw, north, east, forward, right);
    }
    float crossTrack() const { return controller_.crossTrack(); }
    float travelled() const { return controller_.travelled(); }

    bool start(float metres, float speed, bool sway, uint64_t now,
               const vision_speed_bench::Receiver& sample, float heading = NAN) {
        // Along the heading being held, when the caller knows it: the hull swings on it.
        const float reference = std::isfinite(heading) ? heading : pose_.yaw;
        // Any speed the receiver would still take: Arati's are 130 to 190 ms old when they come, every 70 ms, so
        // the 250 ms this once asked for refused a leg when a single one was missed.
        if (!poseValid(now) || !sample.fresh(now)) return false;
        float vx, vy, vx_variance, vy_variance;
        if (!cameraInLegFrame(sample, now, reference, vx, vy, vx_variance, vy_variance)) return false;
        velocity_estimator::Estimator candidate;
        candidate.configure(estimator_.config());
        candidate.reset(sample.capture_us, vx, vy);
        candidate.carryBias(estimator_, sample.capture_us);   // the sensor's bias, not the leg's (arati-6xnn)
        if (!candidate.correct(sample.capture_us, vx, vy, vx_variance, vy_variance)) return false;
        candidate.predict(now, false, 0, 0, 0, 0, 0);
        estimated_leg::Limits limits;
        limits.cross_tolerance_m = 0.05f;
        limits.combined_output_cap = true;
        limits.ease_mps = EASE_MPS; limits.ease_mps2 = EASE_MPS2;
        limits.blind_after_s = 1e-6f * vision_speed_bench::Receiver::maxAgeUs;     // or it refuses what is fresh above
        estimated_leg::Controller controller;
        controller.configure(limits);
        if (!controller.start(metres, speed, sway, candidate)) return false;
        estimator_ = candidate;
        controller_ = controller;
        hold_ = aimed_ = line_ = false;
        curve_m_ = 0;
        loss_ = Loss::NONE;
        blind_max_us_ = model_blind_max_us;
        reference_yaw_ = reference;
        leg_generation_ = pose_.generation;
        on_heading_us_ = now;
        last_capture_us_ = sample.capture_us;
        last_predict_us_ = now;
        last_model_aid_us_ = 0;
        return true;
    }

    Status update(uint64_t now, const vision_speed_bench::Receiver& sample, float dt,
                  float cap, float& forward, float& right) {
        forward = right = 0;
        // The leg frame is fixed to the earth at the reference heading: samples
        // come in by their own heading and demands go out by the heading now. A
        // move refuses a heading that wandered off; a hold keeps its point
        // through a pilot's turn.
        if (pose_.generation != leg_generation_ || !poseValid(now) || !last_capture_us_ || now < last_predict_us_ ||
            now - last_predict_us_ > 30000) return lost(tilted() ? Loss::TILT : Loss::POSE);
        if (hold_ || std::fabs(angle(pose_.yaw - (curving() ? curveHeading() : reference_yaw_))) <= OFF_HEADING) on_heading_us_ = now;
        if (now - on_heading_us_ > OFF_HEADING_US) return lost(Loss::HEADING);
        last_predict_us_ = now;

        float ax = 0, ay = 0;
        const bool acceleration_valid = accelerationInLegFrame(now, ax, ay);
        // Model coefficients are unavailable until the installed hull is measured.
        estimator_.predict(now, acceleration_valid, ax, ay, 0, 0, 0);
        bool observed = false;
        if (sample.capture_us > last_capture_us_) {
            float vx, vy, vx_variance, vy_variance;
            if (cameraInLegFrame(sample, now, reference_yaw_, vx, vy, vx_variance, vy_variance) &&
                estimator_.correct(sample.capture_us, vx, vy, vx_variance, vy_variance)) {
                last_capture_us_ = sample.capture_us;
                observed = true;
            }
        }
        const uint64_t capture_age = now - last_capture_us_;
        const bool camera_fresh = capture_age <= settle_age_us;
        // In a camera gap a learnt model carries the velocity (velocity_model.h).
        // It is applied at an instant older than any camera sample still in flight,
        // because the estimator refuses a sample older than its last one: aided at
        // "now", the camera's return would be refused for good.
        bool model_carries = false;
        if (!camera_fresh) {
            const uint64_t camera_lag = uint64_t(sample.receive_age_us) + 50000;
            const uint64_t lag = camera_lag > model_aid_lag_us ? camera_lag : model_aid_lag_us;
            ModelSample m;
            if (model_count_ && newest().whole && newest().carried && now - newest().t_us <= 30000) {
                model_carries = true;
                const ModelSample& w = newest();
                float mx, my;
                rotate(pose_.yaw - reference_yaw_, w.vx, w.vy, mx, my);
                estimator_.carry(mx, my, w.sigma);
            } else if (modelAt(now, lag, m)) {
                model_carries = true;
                if (m.t_us > last_capture_us_ && m.t_us >= last_model_aid_us_ + model_aid_period_us) {
                    float mx, my;
                    rotateAt(m, mx, my);
                    // Twice its variance: the model was re-anchored on the camera
                    // samples this estimator has already taken.
                    const float var = 2.0f * m.sigma * m.sigma;
                    if (estimator_.correct(m.t_us, mx, my, var, var)) last_model_aid_us_ = m.t_us;
                }
            }
        }
        const uint64_t blind_limit = model_carries ? blind_max_us_
                                   : acceleration_valid ? inertial_blind_max_us : vision_speed_bench::Receiver::maxAgeUs;
        if (capture_age >= blind_limit) return lost(Loss::CAMERA_GAP);
        controller_.allowSigma(sigmaBudget());
        if (estimator_.displacementSigma(!controller_.sway()) > sigmaBudget() ||
            estimator_.displacementSigma(controller_.sway()) > sigmaBudget()) return lost(Loss::UNCERTAINTY);
        if (!camera_fresh && !model_carries && !acceleration_valid) return lost(Loss::CAMERA_GAP);

        if (line_) { keepToLine(dt, cap, forward, right); return Status::RUNNING; }
        if (aimed_) { swimToPoint(dt, cap, forward, right); return Status::RUNNING; }
        float along = 0, cross = 0;
        if (curving()) runCurve(dt);
        const auto status = controller_.update(estimator_, dt, cap, along, cross,
                                               !hold_ && (!curving() || curveRunOut()),
                                               camera_fresh, observed);
        if (status == Status::LOST_VELOCITY) loss_ = Loss::CONTROLLER;
        if (status == Status::RUNNING) {
            const float leg_x = controller_.sway() ? cross : along;
            const float leg_y = controller_.sway() ? along : cross;
            rotate(reference_yaw_ - pose_.yaw, leg_x, leg_y, forward, right);
            if (on_heading_us_ != now) forward = right = 0;     // the bow first: the push is what turned it
        }
        return status;
    }

    // How unsure the place may become (1 sigma, m): 5 % of the way covered so far, and never less than
    // SIGMA_BUDGET_M. A leg's errors add up along it, so one fixed length ended every long leg after
    // about two metres while it was right to a few centimetres. A leg has a head start, because the doubt
    // never shrinks and only its end counts: a camera quiet for a moment ended a 5 m leg in its first second
    // for 5 cm (simulated board, 2026-12-25). No more than 5 % of the leg, which its end is held to
    // anyway, and SIGMA_START_M: a second without the camera is worth 8 cm. A held point covers no way.
    float sigmaBudget() const {
        if (aimed_) return 1.0f;
        if (hold_) return SIGMA_BUDGET_M;
        const float gone = curving() ? curve_gone_ : std::fabs(controller_.travelled());
        const float whole = curving() ? std::fabs(curve_m_) : std::fabs(controller_.travelled() + controller_.remaining());
        return std::fmax(std::fmax(SIGMA_BUDGET_M, SIGMA_SHARE * gone), std::fmin(SIGMA_START_M, SIGMA_SHARE * whole));
    }
    // Arati turns every picture level before it reads a speed, and says it to 0.6 cm/s in a hull held at
    // 30 degrees and rocking 10 more. The leg's frame is fixed to the earth, so a hull that swings off its
    // heading still knows its place; past OFF_HEADING the heading loop has lost it. Both were 0.17, and a
    // 12 degree roll as a thruster restarted ended a leg (simulated board, 2026-12-24).
    static constexpr float TILT = 0.52f, OFF_HEADING = 0.35f;       // rad
    // For so long: a thruster that stalls throws the bow 20 degrees off for a moment and the heading loop brings it back. The leg knows its
    // place all the while, and ending at once lost 3 of 144 legs to the side (simulated board, 2026-12-26). It does not push until then.
    static constexpr uint64_t OFF_HEADING_US = 2000000;
    // Of four pairs the least worst miss: 2 and 5 m legs in 0, 3 and 6 cm/s of swell, 40 each, all end,
    // 8 cm off at worst; without them none of the 320 in a swell but one did (test_long_leg.cpp's hull).
    static constexpr float EASE_MPS = 0.02f, EASE_MPS2 = 0.03f;
    static constexpr float SIGMA_BUDGET_M = 0.05f, SIGMA_SHARE = 0.05f, SIGMA_START_M = 0.10f;

    float remaining() const {
        return curving() ? std::copysign(std::fabs(curve_m_) - curve_gone_, curve_m_) : controller_.remaining();
    }

    // Why the last update ended the leg, for whoever must say which point is held.
    enum class Loss : uint8_t { NONE = 0, POSE, HEADING, CAMERA_GAP, UNCERTAINTY, CONTROLLER, TILT };
    Loss loss() const { return loss_; }
    // How well the point is known now (1 sigma, metres, the larger axis), and the
    // capture time of the last camera observation the leg took.
    float displacementSigma() const {
        return std::fmax(estimator_.displacementSigma(false), estimator_.displacementSigma(true));
    }
    uint64_t lastCaptureUs() const { return last_capture_us_; }
    // A camera observation younger than this vouches for the hull now; older, two samples are missing and the leg runs on its
    // prediction (hold_record evidence, the dwell's gate) and leans on the hull's model. Arati's samples are 130 to 200 ms old when
    // they come, every 70: just before the next one the last is 270 old with nothing missing. At 250 ms the model was mixed in once
    // for every camera sample, 2 cm/s wrong and sure to 0.4: the place was 15 cm out with a perfect camera, and is 1 without it
    // (recorded legs, arati_sim tools/fly_path.py, 2026-12-26).
    static constexpr uint64_t settle_age_us = 340000;

private:
    // One tick towards a point set from outside. The way there is one vector: limited, and gathered, as one. The leg's two
    // loops each had a limit of their own, along axes fixed at the start: to a thing far off that heading both ran at it, the
    // hull left at 45 degrees and slid past poles by 16 to 28 cm, and after a turn "ahead" was driven with the gains of a
    // sideways push. Here each gain acts along the hull's own axis, wherever that points (simulated, 2026-12-25).
    void swimToPoint(float dt, float output_cap, float& forward, float& right) {
        if (!(dt > 0.0f)) return;
        const estimated_leg::Limits lim;
        const float x = -estimator_.displacement(false), y = -estimator_.displacement(true), far = std::hypot(x, y);
        float ahead, aside;                                     // the way there, by the hull's own axes
        rotate(reference_yaw_ - pose_.yaw, x, y, ahead, aside);
        const float per_s = far > 1e-4f ? (lim.position_per_s * ahead * ahead + lim.sway_position_per_s * aside * aside) / (far * far) : 0.0f;
        const float speed = std::fmin(aim_cap_, std::fmin(per_s * far, std::sqrt(2.0f * lim.decel * far)));
        float want_x = lead_x_ + (far > 1e-4f ? speed * x / far : 0.0f), want_y = lead_y_ + (far > 1e-4f ? speed * y / far : 0.0f);
        const float wants = std::hypot(want_x, want_y);
        if (wants > aim_cap_) { want_x *= aim_cap_ / wants; want_y *= aim_cap_ / wants; }
        const float dx = want_x - asked_x_, dy = want_y - asked_y_, change = std::hypot(dx, dy);
        const float most = (std::fmin(wants, aim_cap_) < std::hypot(asked_x_, asked_y_) ? BRAKES : lim.surge_accel) * dt;
        const float share = change > most ? most / change : 1.0f;
        asked_x_ += dx * share;
        asked_y_ += dy * share;
        const float off_x = asked_x_ - estimator_.vx(), off_y = asked_y_ - estimator_.vy();
        float asked_f, asked_r, off_f, off_r, sum_f, sum_r;
        rotate(reference_yaw_ - pose_.yaw, asked_x_, asked_y_, asked_f, asked_r);
        rotate(reference_yaw_ - pose_.yaw, off_x, off_y, off_f, off_r);
        rotate(reference_yaw_ - pose_.yaw, sum_x_, sum_y_, sum_f, sum_r);
        const float af = estimator_.accelPerDemand(false), ar = estimator_.accelPerDemand(true);
        forward = estimator_.holdingDemand(false, asked_f)
                + (af > 0.0f ? 1.0f / af : lim.fallback_gain) * lim.velocity_rad_s * (off_f + lim.integral_per_s * sum_f);
        right = estimator_.holdingDemand(true, asked_r)
              + (ar > 0.0f ? 1.0f / ar : lim.fallback_gain) * lim.sway_velocity_rad_s * (off_r + lim.sway_integral_per_s * sum_r);
        const float all = std::hypot(forward, right);
        if (all >= output_cap && all > 0.0f) {
            forward *= output_cap / all;
            right *= output_cap / all;
        } else {
            sum_x_ += off_x * dt;
            sum_y_ += off_y * dt;
        }
    }
    // One tick back to the line of a leg driven by the clock: how far off is a speed to come back with, and that speed is held. The gains are the
    // axis's own, as in swimToPoint.
    void keepToLine(float dt, float output_cap, float& forward, float& right) {
        if (!(dt > 0.0f)) return;
        const estimated_leg::Limits lim;
        const bool across_is_sway = !line_sways_;
        float& asked = across_is_sway ? asked_y_ : asked_x_;
        float& sum = across_is_sway ? sum_y_ : sum_x_;
        const float off = estimator_.displacement(across_is_sway), v = across_is_sway ? estimator_.vy() : estimator_.vx();
        const float wants = std::fmax(-aim_cap_, std::fmin(aim_cap_, -(across_is_sway ? lim.sway_position_per_s : lim.position_per_s) * off));
        const float most = BRAKES * dt;
        asked += std::fmax(-most, std::fmin(most, wants - asked));
        const float slow = asked - v, a = estimator_.accelPerDemand(across_is_sway);
        float push = estimator_.holdingDemand(across_is_sway, asked)
                   + (a > 0.0f ? 1.0f / a : lim.fallback_gain) * LINE_GAIN * (across_is_sway ? lim.sway_velocity_rad_s : lim.velocity_rad_s)
                     * (slow + (across_is_sway ? lim.sway_integral_per_s : lim.integral_per_s) * sum);
        if (std::fabs(push) >= output_cap) push = std::copysign(output_cap, push);
        else sum += slow * dt;
        rotate(reference_yaw_ - pose_.yaw, across_is_sway ? 0.0f : push, across_is_sway ? push : 0.0f, forward, right);
    }
    static constexpr float LINE_SPEED = 0.2f;   // m/s: how fast it may come back to its line
    // Of a held point's strength. At all of it the loop answered the camera's own jitter: the sideways pair turned round 16 times in a leg for 6, and each
    // time the bow was kicked (2.5 degrees in the middle for 1.8). At half: 2 cm off the line, 5 at 95 of 100, and 2.1 degrees; at a quarter 2 and 7 (simulated, 2026-12-28).
    static constexpr float LINE_GAIN = 0.5f;
    bool line_ = false, line_sways_ = false;
    static constexpr float BRAKES = 1.0f;       // m/s^2: slower may be asked for sooner than faster, the approach already plans it
    float lead_x_ = 0, lead_y_ = 0;             // m/s of the point itself
    float aim_cap_ = 0, asked_x_ = 0, asked_y_ = 0, sum_x_ = 0, sum_y_ = 0;
    // One tick of the point along its curve. The hull trails it a little on the way and
    // closes on it as it slows: the point's speed fed forward bought nothing (test_curve_leg.cpp).
    void runCurve(float dt) {
        const float length = std::fabs(curve_m_), left = length - curve_gone_;
        if (!(left > 0.0f)) { curve_speed_ = 0; return; }
        curve_speed_ = std::fmin(std::fmin(curve_cap_, curve_speed_ + CURVE_ACCEL * dt),
                                 std::sqrt(2.0f * CURVE_ACCEL * left));
        const float step = std::fmin(curve_speed_ * dt, left);
        const float along = curveHeading() - reference_yaw_ + 0.5f * curve_turn_ * step / length;
        curve_gone_ += step;
        if (curve_gone_ >= length - 1e-6f) { curve_gone_ = length; curve_speed_ = 0; }
        const float signed_step = std::copysign(step, curve_m_);
        estimator_.shiftDisplacement(-signed_step * std::cos(along), -signed_step * std::sin(along));
    }
#ifndef SROT_CURVE_ACCEL            // the sweep that chose it sets others (test_curve_leg.cpp)
#define SROT_CURVE_ACCEL 0.10f      // m/s^2
#endif
    static constexpr float CURVE_ACCEL = SROT_CURVE_ACCEL;
    float curve_m_ = 0, curve_turn_ = 0, curve_cap_ = 0, curve_gone_ = 0, curve_speed_ = 0;
    Loss loss_ = Loss::NONE;
    Status lost(Loss why) { loss_ = why; return Status::LOST_VELOCITY; }
    static constexpr unsigned history_capacity = 64;
    // Model aid: at most every 50 ms, never newer than 200 ms (or the camera's own
    // latency plus 50 ms), and a gap no longer than 3 s even with a model.
    static constexpr uint64_t model_aid_period_us = 50000;
    static constexpr uint64_t model_aid_lag_us = 200000;
    static constexpr uint64_t model_blind_max_us = 3000000;
    // With no learnt model the accelerometer carries the leg, its bias known from the camera so far. How
    // unsure the place has become ends it (sigmaBudget), and this at the latest: a hull tilted a degree more
    // than its attitude says is 8 cm out after a second. It was 0.4 s, or 5 cm of way, which is no error:
    // legs ended "camera silent, known to 15 mm" (simulated board, 2026-12-24).
    static constexpr uint64_t inertial_blind_max_us = 1000000;
    static constexpr unsigned model_capacity = 48;          // 10 ms steps: 480 ms
    ModelSample model_[model_capacity]{};
    unsigned model_next_ = 0, model_count_ = 0;
    uint64_t last_model_aid_us_ = 0;
    uint64_t blind_max_us_ = model_blind_max_us;

    // The newest model sample at least `lag` old, if it is carried and recent.
    bool modelAt(uint64_t now, uint64_t lag, ModelSample& out) const {
        if (now < lag) return false;
        const uint64_t wanted = now - lag;
        for (unsigned i = 0; i < model_count_; ++i) {
            const ModelSample& m = model_[(model_next_ + model_capacity - 1 - i) % model_capacity];
            if (m.t_us > wanted) continue;
            if (wanted - m.t_us > 30000 || !m.carried) return false;
            out = m;
            return true;
        }
        return false;
    }
    const ModelSample& newest() const { return model_[(model_next_ + model_capacity - 1) % model_capacity]; }
    // A body-frame model velocity in the leg frame, by the heading at its instant.
    void rotateAt(const ModelSample& m, float& x, float& y) const {
        float heading;
        if (!headingAt(m.t_us, heading)) heading = pose_.yaw;
        rotate(heading - reference_yaw_, m.vx, m.vy, x, y);
    }
    struct Heading { uint64_t stamp; float yaw; };
    Heading history_[history_capacity]{};
    Pose pose_;
    unsigned next_ = 0, count_ = 0;
    uint64_t last_heading_us_ = 0, last_capture_us_ = 0, last_predict_us_ = 0;
    uint32_t leg_generation_ = 0;
    uint64_t on_heading_us_ = 0;
    float reference_yaw_ = 0;
    bool hold_ = false, aimed_ = false;
    velocity_estimator::Estimator estimator_;
    estimated_leg::Controller controller_;

    static float angle(float radians) { return std::remainder(radians, 6.28318530718f); }

    static void rotate(float radians, float x, float y, float& out_x, float& out_y) {
        const float c = std::cos(radians), s = std::sin(radians);
        out_x = c * x - s * y;
        out_y = s * x + c * y;
    }

    bool poseValid(uint64_t now) const {
        return pose_.attitude_us && now >= pose_.attitude_us && now - pose_.attitude_us <= 60000 &&
               std::isfinite(pose_.yaw) && !tilted();
    }
    bool tilted() const { return !(std::fabs(pose_.roll) < TILT && std::fabs(pose_.pitch) < TILT); }

    bool headingAt(uint64_t stamp, float& yaw) const {
        const unsigned first = (next_ + history_capacity - count_) % history_capacity;
        for (unsigned i = 0; i < count_; ++i) {
            const auto& current = history_[(first + i) % history_capacity];
            if (current.stamp == stamp) { yaw = current.yaw; return true; }
            if (current.stamp < stamp) continue;
            if (!i) return false;
            const auto& prior = history_[(first + i - 1) % history_capacity];
            if (current.stamp - prior.stamp > 60000) return false;
            const float fraction = float(stamp - prior.stamp) / float(current.stamp - prior.stamp);
            yaw = prior.yaw + fraction * angle(current.yaw - prior.yaw);
            return true;
        }
        return false;
    }

    bool cameraInLegFrame(const vision_speed_bench::Receiver& sample, uint64_t now, float reference_yaw,
                          float& vx, float& vy, float& var_x, float& var_y) const {
        float heading;
        if (!sample.fresh(now) || !headingAt(sample.capture_us, heading)) return false;
        rotate(heading - reference_yaw, sample.x, sample.y, vx, vy);
        // The wire keeps the diagonals, so how the two axes' errors go together is not known: this is
        // the most each can be after the rotation, whatever that is. On a leg flown straight it is the
        // axis's own; the sum of both said twice as much.
        const float c = std::fabs(std::cos(heading - reference_yaw)), s = std::fabs(std::sin(heading - reference_yaw));
        const float sx = std::sqrt(sample.variance_x), sy = std::sqrt(sample.variance_y);
        var_x = (c * sx + s * sy) * (c * sx + s * sy);
        var_y = (s * sx + c * sy) * (s * sx + c * sy);
        return true;
    }

    bool accelerationInLegFrame(uint64_t now, float& ax, float& ay) const {
        if (!pose_.acceleration_us || now < pose_.acceleration_us ||
            now - pose_.acceleration_us > 100000 ||
            !std::isfinite(pose_.ax) || !std::isfinite(pose_.ay) || !std::isfinite(pose_.az) ||
            std::hypot(std::hypot(pose_.ax, pose_.ay), pose_.az) > 4.0f) return false;
        const float cp = std::cos(pose_.pitch), sp = std::sin(pose_.pitch);
        const float cr = std::cos(pose_.roll), sr = std::sin(pose_.roll);
        rotate(pose_.yaw - reference_yaw_,
               cp * pose_.ax + sp * (sr * pose_.ay + cr * pose_.az),
               cr * pose_.ay - sr * pose_.az, ax, ay);
        float lx, ly;
        rotate(-reference_yaw_, pose_.level_n, pose_.level_e, lx, ly);
        ax += lx; ay += ly;
        return true;
    }
};

// Why a leg was lost, as an operator reads it.
inline const char* lossName(Leg::Loss why) {
    switch (why) {
        case Leg::Loss::POSE:        return "no attitude";
        case Leg::Loss::HEADING:     return "turned off its heading";
        case Leg::Loss::CAMERA_GAP:  return "camera silent";
        case Leg::Loss::UNCERTAINTY: return "distance unsure";
        case Leg::Loss::CONTROLLER:  return "nothing to vouch";
        case Leg::Loss::TILT:        return "tipped over";
        default:                     return "unknown";
    }
}

}  // namespace fused_distance
