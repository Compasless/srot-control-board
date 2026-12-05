#pragma once

#include "comms/vision_speed_bench.h"
#include <cmath>
#include <cstdint>

namespace distance_leg {

// The relative leg holds its starting heading. Distances are integrated once
// per accepted board-clock capture along the commanded body axis.
class Controller {
public:
    enum class Status { RUNNING, REACHED, LOST_VELOCITY };

    bool start(float metres, float cap_mps, bool sway, uint64_t now_us,
               const vision_speed_bench::Receiver& sample) {
        if (!sample.fresh(now_us)) return false;
        goal_ = metres;
        cap_ = cap_mps;
        sway_ = sway;
        position_ = 0;
        integral_ = 0;
        settled_since_us_ = 0;
        last_capture_us_ = sample.capture_us;
        last_integrated_us_ = now_us;
        velocity_ = project(sample);
        return true;
    }

    Status update(uint64_t now_us, const vision_speed_bench::Receiver& sample,
                  float dt, float output_cap, float& demand) {
        demand = 0;
        if (!sample.fresh(now_us) || sample.capture_us < last_capture_us_ ||
            (sample.capture_us - last_capture_us_) >= sample.maxAgeUs) {
            return Status::LOST_VELOCITY;
        }
        if (sample.capture_us > last_capture_us_) {
            const float next_velocity = project(sample);
            last_capture_us_ = sample.capture_us;
            if (sample.capture_us > last_integrated_us_) {
                const float sample_dt = (sample.capture_us - last_integrated_us_) * 1e-6f;
                position_ += 0.5f * (velocity_ + next_velocity) * sample_dt;
                last_integrated_us_ = sample.capture_us;
            }
            velocity_ = next_velocity;
            if (std::fabs(remaining()) < 0.03f && std::fabs(velocity_) < 0.03f) {
                if (settled_since_us_ == 0) settled_since_us_ = sample.capture_us;
                if (sample.capture_us - settled_since_us_ >= 400000) return Status::REACHED;
            } else {
                settled_since_us_ = 0;
            }
        }

        const float error = remaining();
        const float magnitude = std::fabs(error);
        const float speed = std::fmin(cap_, std::fmin(1.2f * magnitude, std::sqrt(0.5f * magnitude)));
        const float reference = std::copysign(speed, error);
        const float velocity_error = reference - velocity_;
        const float raw = reference + 1.2f * velocity_error + 0.6f * integral_;
        if (std::fabs(raw) < output_cap) integral_ += velocity_error * dt;
        demand = std::fmax(-output_cap, std::fmin(raw, output_cap));
        return Status::RUNNING;
    }

    float remaining() const { return goal_ - position_; }
    bool sway() const { return sway_; }

private:
    float project(const vision_speed_bench::Receiver& sample) const {
        return sway_ ? sample.y : sample.x;
    }

    float goal_ = 0, cap_ = 0, position_ = 0, velocity_ = 0, integral_ = 0;
    uint64_t last_capture_us_ = 0, last_integrated_us_ = 0, settled_since_us_ = 0;
    bool sway_ = false;
};

}  // namespace distance_leg
