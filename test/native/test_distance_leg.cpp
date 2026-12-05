#include "control/distance_leg.h"

#include <cassert>
#include <cmath>

int main() {
    using Status = distance_leg::Controller::Status;
    using vision_speed_bench::Receiver;
    constexpr uint64_t start = 1000000;
    distance_leg::Controller leg;
    Receiver sample;
    assert(!leg.start(-0.2f, 0.5f, true, start, sample));
    assert(sample.observe(true, start, start, 2.0f, -0.5f, 0.01f, 0.01f));
    assert(leg.start(-0.2f, 0.5f, true, start, sample));
    assert(leg.sway());

    float demand = 0;
    for (uint64_t advance = 0; advance < 400000; advance += 100000) {
        const uint64_t now = start + advance;
        if (advance != 0) assert(sample.observe(true, now, now, 2.0f, -0.5f, 0.01f, 0.01f));
        assert(leg.update(now, sample, 0.002f, 0.4f, demand) == Status::RUNNING);
        assert(std::fabs(demand) <= 0.4f);
        const float expected = -0.2f + 0.5f * advance * 1e-6f;
        assert(std::fabs(leg.remaining() - expected) < 1e-6f);
        assert(leg.update(now + 2000, sample, 0.002f, 0.4f, demand) == Status::RUNNING);
        assert(std::fabs(leg.remaining() - expected) < 1e-6f);
    }

    Status result = Status::RUNNING;
    for (uint64_t advance = 400000; advance <= 800000; advance += 100000) {
        const uint64_t now = start + advance;
        assert(sample.observe(true, now, now, 2.0f, 0.0f, 0.01f, 0.01f));
        result = leg.update(now, sample, 0.002f, 0.4f, demand);
        if (advance < 800000) assert(result == Status::RUNNING);
    }
    assert(result == Status::REACHED && demand == 0.0f);

    assert(leg.start(1.0f, 0.3f, false, start + 800000, sample));
    assert(leg.update(start + 1200000, sample, 0.002f, 0.4f, demand) == Status::LOST_VELOCITY);
    assert(demand == 0.0f);
    assert(sample.observe(true, start + 1300000, start + 1300000, 0.0f, 0.0f, 0.01f, 0.01f));
    assert(leg.update(start + 1300000, sample, 0.002f, 0.4f, demand) == Status::LOST_VELOCITY);
    assert(demand == 0.0f);
}
