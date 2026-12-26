# Trajectories: a drawn line, swum by the board

![A drawn line: the board's curve through seven points, and the hull's track on it](media/line.webp)

A line is a list of up to 32 points in metres from the hull's start. The board draws one smooth curve through them and
swims it, holding the hull on a point that moves along the curve. The companion sends the points and one command; the
board does the rest.

The curve is a centripetal Catmull-Rom spline. It goes through every point, and it has no loop or cusp between them.
The picture is one simulated run on seven points: the blue curve is the rule computed from the points, and the white track is
where the simulated hull went. It is the simulator, not water; `docs/draw/simulated.py` draws it.

## A leg and a turn

![A leg of 5 metres: it gathers speed, runs, brakes, then stands](media/leg.webp)

![A turn of 90 degrees overshoots by about two degrees, then settles](media/turn.webp)

Both are simulated runs of the same firmware, twelve each: the legs of 5 m end a mean 9.0 cm from the mark (worst 24.5 cm), and
the turns of 90 degrees overshoot by 0.9 to 2.9 degrees. Neither is a water test.

## What the board does with a line

| step | what happens |
|---|---|
| upload | the points arrive over the standard mission protocol, as `NAV_WAYPOINT` items in the hull's frame |
| check | the board computes a check sum over the points and refuses a line that is not the one asked for. A half-finished upload is never swum |
| speed | the speed is fixed for the whole line before it starts: 0.10 m/s² sideways in a bend, 0.5 rad/s of turn when the bow follows, 0.15 m/s of sink, gentle over the last 1.5 m |
| bow | `0` held, `1` along the line, `2` as each point says |
| end | `REACHED`, or `VELOCITY_LOST` with the reason in a status text |

**Key point:** the points are a line, not a timetable. When the hull falls behind, the point waits for it. A current
bends the hull, not the line.

## What it needs, and what it has been tested on

It needs revision 32 or later, a build with `SROT_FUSED_DISTANCE`, `FRAME_CLASS` 3 or 4, and fresh floor speed from the
downward camera. From revision 33, a camera gap of up to 15 s is carried by the gap filter (see the estimates page).

Off the line, in the simulator with the camera's metre right: median 2.0 cm, 95 of 100 within 5.9 cm. These figures
are simulated. The line has not been flown in water.

Full text: [`docs/TRAJECTORY.md`](TRAJECTORY.md).
