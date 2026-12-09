#pragma once

#include "comms/vision_speed_bench.h"
#include "control/estimated_leg.h"

namespace fused_distance {

struct Pose {
    uint64_t attitude_us = 0, acceleration_us = 0;
    uint32_t generation = 0;
    float roll = 0, pitch = 0, yaw = 0;
    float ax = 0, ay = 0, az = 0;

    Pose() = default;
    Pose(uint64_t attitude, uint64_t acceleration, float r, float p, float y,
         float accel_x, float accel_y, float accel_z, uint32_t reset_generation = 0)
        : attitude_us(attitude), acceleration_us(acceleration), generation(reset_generation), roll(r), pitch(p), yaw(y),
          ax(accel_x), ay(accel_y), az(accel_z) {}
};

class Leg {
public:
    using Status = estimated_leg::Controller::Status;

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

    bool start(float metres, float speed, bool sway, uint64_t now,
               const vision_speed_bench::Receiver& sample) {
        if (!poseValid(now) || !sample.fresh(now) || now - sample.capture_us > settle_age_us)
            return false;
        float vx, vy, vx_variance, vy_variance;
        if (!cameraInLegFrame(sample, now, pose_.yaw, vx, vy, vx_variance, vy_variance)) return false;
        velocity_estimator::Estimator candidate;
        candidate.configure(estimator_.config());
        candidate.reset(sample.capture_us, vx, vy);
        if (!candidate.correct(sample.capture_us, vx, vy, vx_variance, vy_variance)) return false;
        candidate.predict(now, false, 0, 0, 0, 0, 0);
        estimated_leg::Limits limits;
        limits.cross_tolerance_m = 0.05f;
        limits.combined_output_cap = true;
        estimated_leg::Controller controller;
        controller.configure(limits);
        if (!controller.start(metres, speed, sway, candidate)) return false;
        estimator_ = candidate;
        controller_ = controller;
        reference_yaw_ = pose_.yaw;
        leg_generation_ = pose_.generation;
        last_capture_us_ = sample.capture_us;
        last_predict_us_ = now;
        camera_gap_travel_ = 0;
        return true;
    }

    Status update(uint64_t now, const vision_speed_bench::Receiver& sample, float dt,
                  float cap, float& forward, float& right) {
        forward = right = 0;
        if (pose_.generation != leg_generation_ || !poseValid(now) || !last_capture_us_ || now < last_predict_us_ ||
            now - last_predict_us_ > 30000 ||
            std::fabs(angle(pose_.yaw - reference_yaw_)) > 0.17f) return Status::LOST_VELOCITY;
        last_predict_us_ = now;

        float ax = 0, ay = 0;
        const bool acceleration_valid = accelerationInLegFrame(now, ax, ay);
        // Model coefficients are unavailable until the installed hull is measured.
        estimator_.predict(now, acceleration_valid, ax, ay, 0, 0, 0);
        if (sample.capture_us > last_capture_us_) {
            float vx, vy, vx_variance, vy_variance;
            if (cameraInLegFrame(sample, now, reference_yaw_, vx, vy, vx_variance, vy_variance) &&
                estimator_.correct(sample.capture_us, vx, vy, vx_variance, vy_variance)) {
                last_capture_us_ = sample.capture_us;
                camera_gap_travel_ = 0;
            }
        }
        const uint64_t capture_age = now - last_capture_us_;
        if (capture_age >= vision_speed_bench::Receiver::maxAgeUs ||
            estimator_.displacementSigma(!controller_.sway()) > 0.05f)
            return Status::LOST_VELOCITY;
        const bool camera_fresh = capture_age <= settle_age_us;
        if (!camera_fresh) {
            camera_gap_travel_ += std::hypot(estimator_.vx(), estimator_.vy()) * dt;
            if (!acceleration_valid || camera_gap_travel_ > 0.05f) return Status::LOST_VELOCITY;
        }

        float along = 0, cross = 0;
        const auto status = controller_.update(estimator_, dt, cap, along, cross, camera_fresh);
        if (status == Status::RUNNING) {
            const float leg_x = controller_.sway() ? cross : along;
            const float leg_y = controller_.sway() ? along : cross;
            rotate(reference_yaw_ - pose_.yaw, leg_x, leg_y, forward, right);
        }
        return status;
    }

    float remaining() const { return controller_.remaining(); }

private:
    static constexpr uint64_t settle_age_us = 250000;
    static constexpr unsigned history_capacity = 64;
    struct Heading { uint64_t stamp; float yaw; };
    Heading history_[history_capacity]{};
    Pose pose_;
    unsigned next_ = 0, count_ = 0;
    uint64_t last_heading_us_ = 0, last_capture_us_ = 0, last_predict_us_ = 0;
    uint32_t leg_generation_ = 0;
    float reference_yaw_ = 0, camera_gap_travel_ = 0;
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
               std::isfinite(pose_.yaw) && std::fabs(pose_.roll) < 0.17f && std::fabs(pose_.pitch) < 0.17f;
    }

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
        // Use the horizontal variance trace as an upper bound after rotation.
        // The filter holds independent axes and the wire ingress keeps the diagonals.
        var_x = var_y = sample.variance_x + sample.variance_y;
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
        return true;
    }
};

}  // namespace fused_distance
