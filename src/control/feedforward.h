#pragma once
// =============================================================================
//  control/feedforward — Centre-of-Buoyancy auto-trim
//
//  Called once per control cycle AFTER the mode produces its 6 body demands and
//  BEFORE the mixer. Transfers steady I-term effort into trim and applies
//  the trim to roll, pitch, and heave. See ALGORITHMS.md §5.
// =============================================================================

#include <Arduino.h>
#include "state_types.h"   // FlightMode

namespace feedforward {

// Clear the learned auto-trim (call on mode entry so it isn't carried across modes).
void reset();
#ifdef SROT_ICM_CONTROL
void resetDepthTrim();
#endif

// `mode` gates which terms apply; `learn` enables auto-trim learning (pass true only
// when the pilot sticks are near centre, so a maneuver doesn't corrupt the trim).
void applyTrim(float& roll, float& pitch, float& throttle, FlightMode mode, bool learn);

}  // namespace feedforward
