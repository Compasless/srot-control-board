# Estimates: attitude, depth, speed, and what uses them


The board never trusts a number it cannot stand behind. Every input carries its own stamp and a limit on its age; an
estimate that depends on a stale input is not sent as zero, it is not used.

## Who uses what

| estimate | from | used by | since |
|---|---|---|---|
| attitude: roll, pitch, yaw | the BNO085's fused attitude; the ICM-42605's rates and gravity | the attitude and depth loops, the mixer | from the first revisions |
| depth | the Bar30's pressure, with the IMU's vertical aid | the depth loop; the failsafes (a depth older than 1.5 s is not used, `DEPTH_STALE_MS`) | from the first revisions |
| velocity model | each thruster's speed (the Pico's RPM) and the camera's flow | the speed over the floor, the AUTO moves | revision 21 |
| gap filter | the same inputs, carried through a camera gap | POS_HOLD and AUTO when the camera is blind | revision 33 |

## Attitude and heading

The BNO085 gives the fused attitude; the ICM-42605 gives the rates and the gravity vector at 500 Hz. The compass heading
is referenced once, against the magnetic field, and the heading is kept relative to that reference
(`control/yaw_ref.cpp`, [ALGORITHMS §1](../ALGORITHMS.md)). The reference is taken from the field's tilt-compensated direction, so a
hull that is not level does not get a wrong yaw.

## Depth

The Bar30 gives pressure, which becomes depth. Depth is negative below the surface. The vertical acceleration from the
IMU is used as an aid, so a turn or a rocking hull that pauses the pressure reference does not put the depth loop back
on a noisier differentiated signal ([ALGORITHMS §4](../ALGORITHMS.md)).

## Speed over the floor, and the board's own model

The companion's downward camera gives the speed over the floor (flow). The board does not take that speed on trust. It
learns its own thrust from each motor's RPM, and its drag (revision 21). When the camera is quiet, the model carries the
speed for a few seconds. From revision 33 one filter that never stops holds the speed for much longer, by the
accelerometer, the thrust model and what it learnt from the camera. Revision 33 is on the firmware's main branch; its
figures are simulated.

| revision | what the board can carry without the camera |
|---|---|
| 21 | the learnt model, for 3 s |
| 22 | an axis nothing pushes glides, and is known to |
| 33 | one filter that never stops, for 15 s at most, by the firmware's own text |

Source: `include/config.h`, `control/velocity_model.h`, `control/dead_reckoning.h`, and the revision text in
[`REVISIONS.txt`](REVISIONS.txt).
