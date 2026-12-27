# Swimming a drawn line

From behaviour revision 32 the board swims a line of up to 32 points by itself: one smooth curve through all of them, in the plane or in
depth too. Arati sends the points and one command. It needs a build with `SROT_FUSED_DISTANCE`, `FRAME_CLASS` 3 or 4 and fresh floor speed.

## In

1. **The points**, over the standard mission protocol (`MISSION_COUNT`, `MISSION_ITEM_INT`, any ground station can): `NAV_WAYPOINT` in
   `MAV_FRAME_LOCAL_FRD`. `x` is metres ahead and `y` metres to the right of where the hull will be when it starts, on the heading it is held at
   then, both in 1e-4 m. `z` is the depth in metres, positive down; NaN is as deep as the point before. `param4` is a heading
   in degrees from the start's, NaN as the point before. `param2` is the speed at most on the way to the point, m/s; 0 is the line's own.
2. **`SROT_MOVE` type 12**:

| param | what |
|---|---|
| 2 | how many points |
| 3 | speed, m/s |
| 4 | the bow: 0 held, 1 along the line, 2 as each point says. 4 more: keep clear of what must not be touched |
| 5 | the time allowed, s |
| 7 | the line's check |

The check is the sum over the points, counted from 1, of `i * (x + 3 y + 5 z + 7 bow + 11 speed)`, modulo 65521, with `z` in mm, the bow in
hundredths of a degree (999999 for NaN in either) and the speed in mm/s. A line that is not the one asked for is refused: an upload that failed halfway must not be swum.

## What it does

- **The curve** is a centripetal Catmull-Rom spline: through every point, no loops or cusps between them, the same shape however the pool is turned.
  A monotone Hermite spline was tried on 300 random lines: it leaves the straight pieces by 19 cm (this one 15), bends half as wide, and is another curve
  in a pool turned by 37 degrees.
- **How fast** is settled for the whole line before it starts: 0.10 m/s2 to the side in a bend, 0.5 rad/s of turn when the bow follows, 0.8 of `MOVE_DEPTH_RATE` up or down (0.08 m/s as shipped),
  braked in time for each, and gently over the last 1.5 m.
- **A point runs along it** and the hull is held on the point by the loop that holds it still, with the point's own speed fed forward from 0.55 s ahead: thrust
  and floor speed come late. A current does not bend the line. When the hull falls behind, the point waits: it is a line and not a timetable.
- **It is swum as drawn**, whatever stands on it. Asked to keep clear, it bows round things told as `target_num` 200 or higher, 0.8 m from middle to
  middle, and comes back.
- **Without floor speed** it goes on for 15 s at most, by one filter of everything on board (`control/inertial_way.h`, revision 33): the accelerometer on the gyro's own
  level, the thrust model, and what both were off by while the camera saw the floor. A board that has watched the floor for less than 15 s since it began ends the line after a second, as every leg does.

It ends REACHED, or `VELOCITY_LOST` with the reason and the way left in a STATUSTEXT.

## How well, simulated

Not in water yet. The bars are what the props allow: 5 cm off the line in 95 of 100 with the camera.

| | off the line, median and 95 % |
|---|---|
| simple hull, 60 random lines, currents to 10 cm/s (`test/native/test_path_leg.cpp`) | 0.9, 3.0 cm |
| this firmware whole, on the simulated hull, camera's metre right (arati_sim `tools/fly_path.py`) | 2.0, 5.9 cm |
| the same, metre 2 % out as measured of the camera | 2.8, 15.5 cm |
| metre right, no camera for 5 s on the way (96 lines, revision 33) | 1.9, 6.3 cm; the end 3.7, 7.3 |
| the same, 10 s | 2.4, 11.2 cm; the end 6.3, 13.0 |

The camera's metre is what is left to win: give Arati a taped tile or pool depth.

On a slope the line goes no faster than its depth can: 0.8 of `MOVE_DEPTH_RATE`, up or down. A climb of 0.63 m over 1.2 m of way, simulated, was 32 to 40 cm late at its
worst when the line asked for 0.15 m/s of a hull that goes at 0.10, and is 9 to 15 cm late now.
