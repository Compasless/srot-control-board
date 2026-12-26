# Seen things: how the board flies to what the cameras saw

![A seen thing: each sighting narrows the place the board keeps, until the hull is on it](media/place.webp)

The board does not steer on a picture. A gate, a flare or a drum stays where it is, so the board keeps the thing's
**place**, and every picture makes that place better known. The hull is flown to the place by the same loop that holds a
point in POS_HOLD. A picture that comes late, or never comes, changes nothing the hull does.

The picture is one simulated run of the flare job, of the firmware in the simulated pool, not water. Each blue ray is a sighting,
drawn to where it put the thing; its dotted line is that sighting's error. The amber ellipses are the board's own kept place
(its `TGT_REC` report), at true size: one sigma along and across the line of sight.

## The path from a picture to a thruster

```
camera -> detector -> the companion picks the thing -> LANDING_TARGET -> sightings -> the place -> the move -> thrusters
                                                  gyro and heading, and the floor camera's speed, every tick
```

| sensor | what it does here |
|---|---|
| IMU | the heading at the instant of the picture, so a swinging bow does not move the place |
| floor camera | how far the hull has moved since each picture |
| camera ahead | a bearing, and a range from the thing's size when the companion knows it |
| colour camera below | the place itself, in metres ahead and to the right |
| Bar30 | the depth, held under every move |

## What a sighting carries

One `LANDING_TARGET` message holds one sighting, with its own `target_num` (0 to 255). The board refuses a sighting whose
time is older than 0.6 s, or in the future, and only takes a time on its own clock (`q[3]` set to 1). It keeps six things at
most. A sighting that does not fit the place it keeps is refused, and six in a row that do not fit start the place again.

## The move that goes to it

`MAV_CMD_SROT_MOVE`, type 11, with `p7` the thing's `target_num`:

| parameter | meaning |
|---|---|
| p2 | the standoff in metres. Below zero: go that far **past** the thing, into a flare or through a gate. Under 1 m: stop above it |
| p3 | the speed, m/s |
| p4 | `TURN` (point at it), `ASIDE` (sidestep until it is straight ahead), `AHEAD` (go on until the standoff is left) |
| p5 | the timeout, s |

**Key point:** a thing told with a `target_num` of 200 or more is one the hull must never touch. A flight ahead curves round it,
0.65 m from middle to middle. Those numbers are the firmware's own, and the move is refused below revision 27.

Source: `docs/VISION_API.md`, `src/comms/sightings.h`, and the revisions in [REVISIONS.txt](REVISIONS.txt).
