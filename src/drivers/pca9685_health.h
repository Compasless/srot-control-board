#pragma once
// =============================================================================
//  drivers/pca9685_health — is the payload-servo extender still there?
//
//  The Adafruit driver's setPWM() returns nothing, so an extender unplugged after
//  begin() looked healthy for ever: begin() had set the one flag. The UI task probes the
//  chip about once a second (an ACK on Wire1); this turns those probes into a health
//  verdict with hysteresis, so one lost transfer does not stop the outputs and three
//  in a row do. Pure, no hardware, so the host tests can run it.
// =============================================================================
#include <stdint.h>

namespace pca9685_health {

constexpr uint8_t NACK_LIMIT = 3;   // consecutive unanswered probes before "unhealthy"

struct Link {
    uint8_t nacks = 0;
    bool    healthy = true;
};

inline void note(Link& link, bool acked) {
    if (acked) {
        link.nacks = 0;
        link.healthy = true;
    } else if (link.nacks < 255 && ++link.nacks >= NACK_LIMIT) {
        link.healthy = false;
    }
}

}  // namespace pca9685_health
