// =============================================================================
//  control/depth_carry — which depth state survives a flight-mode change
// =============================================================================
#pragma once
#include "state_types.h"

namespace depth_carry {

// An armed switch between DEPTH_HOLD and AUTO, with a valid depth, keeps the depth
// controller: its integrator is the effort that holds a buoyancy offset, and a reset
// drops it to zero so the hull sinks or rises until it rebuilds (pool 2026-12-15,
// frame 4: 3-5 cm at every move, about every 3 s). Entering AUTO also keeps the HELD
// target rather than the depth of the moment, so a run of moves does not ratchet.
// AUTO -> DEPTH_HOLD keeps the controller only on a move's own completion handoff.
inline bool keepsController(FlightMode prev, FlightMode next, bool armed, bool depth_ok,
                            bool completed_move_handoff) {
    if (!armed || !depth_ok) return false;
    if (prev == FlightMode::DEPTH_HOLD && next == FlightMode::AUTO) return true;
    if (prev == FlightMode::AUTO && next == FlightMode::DEPTH_HOLD) return completed_move_handoff;
    return false;
}

}  // namespace depth_carry
