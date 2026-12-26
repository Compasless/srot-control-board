# What the cameras see, and how the board flies to it

Runs in every `SROT_FUSED_DISTANCE` build (`esp32-icm-arati`) from behaviour revision 27. Flown in
Arati's simulator only: **never in water**.

The board does not steer on a picture. A gate, a flare or a drum does not move, so the board keeps
the thing's **place**, and every picture makes that place better known. The hull is flown to the
place by the same loop that holds a point in POS_HOLD. A picture that comes late, or not at all,
changes nothing the hull does.

```
camera -> detector -> Arati picks the thing -> LANDING_TARGET -> sightings.h -> target_track.h -> target_leg.h -> thrusters
                                                                                     ^
                                          gyro and heading, and the floor camera's speed, every tick
```

| Sensor | What it does here |
|---|---|
| IMU | the heading at the instant the picture was taken, so a swinging bow does not move the place |
| floor camera (`VISION_SPEED_ESTIMATE`) | how far the hull has moved since each picture; the hold itself |
| camera ahead | a bearing, and a range from the thing's size when Arati knows it |
| stereo head | the same message, with a measured range and its own sigma |
| colour camera below | the place itself, metres ahead and to the right |
| Bar30 | the depth, held under every move; the thing's own height is not used yet |

## In: `LANDING_TARGET` (149)

One message a sighting, for as many things as there are, each with its own number.
[`comms/sightings.h`](../src/comms/sightings.h) reads it.

| Field | Meaning |
|---|---|
| `time_usec` | when the picture was taken, **on the board's clock**; refused when older than 0.6 s or in the future |
| `target_num` | which thing: a number the sender gives it, 0 to 255 |
| `frame` | 12, `MAV_FRAME_BODY_FRD` |
| `position_valid` 0 | `angle_x`: bearing in the water, rad, + right. `distance`: range over the ground, m, 0 unknown. `x`, `y`: the camera from the hull's middle, m. `q[0]`, `q[1]`: 1 sigma of the bearing and the range, 0 for the board's own (0.02 rad, 15 %) |
| `position_valid` 1 | `x`, `y`: the thing itself, m ahead and to the right. `q[0]`, `q[1]`: their 1 sigma, 0 for 5 cm |
| `q[3]` | 1: `time_usec` is the board's clock. Anything else is refused |

The board's clock is on every `ATTITUDE`; `TIMESYNC` answers too. Six things are kept. A sighting
that does not fit the place kept is refused, and it is started again when as many in a row do not fit as it was made of (6 at least, 90 at most, from revision 33; 6 when the thing's own place is given, as the camera below does).

## Out: `TGT_REC` (`DEBUG_FLOAT_ARRAY`)

Twice a second while anything is kept, five times while a move flies to one: 0 the format (1),
1 sightings taken, 2 refused, then eight a thing: number, ahead, right (m, from the bow as it points
now), 1 sigma across and along the line of sight (m), age (s), sightings, 1.

## The move: `MAV_CMD_SROT_MOVE`, type 11

| Param | Meaning |
|---|---|
| p2 | the standoff, m (with AHEAD). Below zero, down to -3, with TURN \| AHEAD or ASIDE \| AHEAD: go that far past the thing, into a flare or through a gate, in one move that does not slow for it (revision 29). Under 1 m with AHEAD: stop above it, for the camera below; it ends there on what is remembered (revision 30) |
| p3 | the speed, m/s |
| p4 | 1 TURN: point at it. 2 ASIDE: move sideways, heading held, until it is straight ahead. 4 AHEAD: go on until the standoff is left. TURN or ASIDE, alone or with AHEAD |
| p5 | the timeout, s |
| p6 | the token |
| p7 | which thing: `target_num` |

**What must never be touched** is told under a `target_num` of 200 or higher. A flight AHEAD then curves round it, 0.65 m from middle to middle,
on the side that is nearer to clear, and goes on to its own thing without stopping. It counts from the fifth sighting. A leg on a clock or by
distance does not look: those are the companion's to stop.

ASIDE and AHEAD need DEPTH_HOLD, a fresh floor speed and frame 3 or 4; TURN alone needs none of
them. It ends REACHED, or with detail 5, `TARGET_LOST`: not known at all after 3 s, or unseen for 5 s when the hull is within 2.5 m of its
place or no longer sure of its direction. Stopping within a metre of a thing the hull is over it, where the camera ahead sees nothing: there only its
own doubt, 0.25 m, gives it up. A thing seen once from across the pool is flown to on what is remembered of it.

Going past a thing, the line is kept as it is from 0.9 m on, where the camera sees only a part of it. It ends when the hull's
middle is that far beyond the thing, or when the thing has stopped the hull for 0.8 s. Detail 6, `TOUCHED`, says one of two
things: the hull was stopped, or it lost 0.1 m/s in a fifth of a second while the bow was there. That is a jolt, not a score. A pole on
a light foot topples at a few newtons and is not felt, and in 878 s of real swimming the same loss came 99 times from thrusters and
waves (`control/touch.h`). Whether a ball fell is for the camera to say.

The place of a thing counts the hull's own way between pictures. Before revision 29 it did so only once the board had learnt its
hull: on a fresh board a thing that left the picture stayed where it was, ahead of a hull that swam past it.

## What holds it

`test/native/test_target_track.cpp` and `test_target_leg.cpp` (the place and the flight, on a hull
that swings, with pictures late and missing), `test/host/fixtures/velocity_receiver.cpp` (the wire)
and `movement.cpp` (the move through the board's own control task). Arati's
`test_every_wire_has_both_ends.py`, run on this tree by the check *Arati on this firmware*, fails
when either side sends a message that the other does not read. This message was sent for months to
a board that dropped it.

The first proposal, a loop on the bearing itself, is
[in the history](history/VISION_API_SPEC_2026-08.md).
