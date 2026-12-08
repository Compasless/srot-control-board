#pragma once
// SROT_MOVE request token: which request a COMMAND_ACK answers.
//
// param6 of SROT_MOVE is an optional token, a whole number 1..SROT_MOVE_TOKEN_MAX
// chosen by the requester (0 = none). Every COMMAND_ACK for that request carries
// it in result_param2 above the detail byte, addressed to the requester. One
// frame holds the result and its token, so no transport can deliver one without
// the other. A request without a token is answered exactly as before.
#include <math.h>
#include <stdint.h>
#include "config.h"

// The token in a param6, or 0 when it carries none or is not a valid token.
inline int32_t srotMoveToken(float p6) {
    return (isfinite(p6) && p6 >= 1.0f && p6 <= (float)SROT_MOVE_TOKEN_MAX &&
            floorf(p6) == p6) ? (int32_t)p6 : 0;
}

inline int32_t srotMoveAckParam2(int32_t token, int32_t detail) {
    return token > 0 ? (token << SROT_MOVE_TOKEN_SHIFT) | (detail & SROT_MOVE_DETAIL_MASK)
                     : detail;
}
