# SROT Arati thruster map

## Frame selection

The owner-numbered seven-thruster Arati uses `FRAME_CLASS=4` and
`FRAME_REVERSE=0`. Reboot after changing the frame and confirm `FRAME_ACT=4`.
Hengla behaviour revision 20 and paired Pico protocol 3 are required for the
per-output disable mask. M8 emits DShot 0 through raw output, RPM dynamic idle,
startup neutral and beacon requests. Motor-test commands for M8 are denied.

## Physical output order

View port and starboard while facing the bow. The axial thruster is at the stern.

| Output | Pico pin | Position | Prop handedness | Positive vehicle force |
|---|---|---|---|---|
| M1 | GP6 | Bow vertical | CCW | Up |
| M2 | GP7 | Bow lateral | CW | Starboard |
| M3 | GP8 | Stern lateral | CCW | Starboard |
| M4 | GP9 | Stern vertical | CW | Up |
| M5 | GP10 | Stern axial | CCW | Forward |
| M6 | GP11 | Mid-body starboard vertical | CCW | Up |
| M7 | GP12 | Mid-body port vertical | CW | Up |
| M8 | GP13 | Unused | — | Disabled |

CW/CCW record the owner's propeller labels. Determine the electrical direction
with a physical thrust check. Each test applies `MOT_n_DIRECTION` multiplied by
the learned direction correction. MOTOR_TUNE uses raw electrical duty instead.
Frame 4 has a separate learned-direction NVS bank, so calibration from the old
channel order cannot invert the new frame silently. Existing manual direction
parameters remain stored and require verification on the installed wiring.

## Control signs

The geometric body axes are X starboard, Y bow, Z up. Positive pilot/control
commands mean forward surge, starboard sway, ascent heave, starboard-down roll,
nose-up pitch and bow-right yaw. The mixer maps positive yaw to negative geometric
Mz and uses the same mapping for motor-direction detection.

The principal responses are M1 up and M4 down for nose-up pitch, M6 down and
M7 up for starboard-down roll, and M2 starboard and M3 port for bow-right yaw.
All four vertical thrusters share heave. Small additional contributions cancel
the actual CAD offsets and retain the requested wrench direction.

## Geometry and allocation

Positions come from propeller hubs in Assembly 1, exported 2026-12-09 with native
Z-up orientation. The source SHA256 is
`f947be434bc84200dd214a625ea2cc0a1c96b466654cc0ec1afe4819da369d26`.
The datum is CAD `(-19.693, -3.822, 21.668)` mm, at the hull axis and mid-length.
The body transform subtracts this datum and converts millimetres to metres.
The centre of mass, thrust curves and propeller reaction torques require measurement.
[Onshape Assembly 1](https://cad.onshape.com/documents/7254e77ceff30ba82f72f408/w/1ac100c7c4a0660307476d72/e/e4c81c36dfb8afe512895138)

The shared geometric allocator builds the six-axis force/moment matrix from
`r × axis` and computes its inverse at boot. Seven outputs provide six axes and
one redundant vertical direction. `ALLOC_PRIO=0`, the existing default, preserves
the complete wrench direction under saturation and redistributes the redundant
vertical effort. `ALLOC_PRIO=1` preserves attitude first and scales translation
into remaining headroom. Delivered authority reaches the attitude/depth
integrators. Battery voltage limiting retains the allocated wrench direction.

`MOT_KEEP_TURN` (0.04 of a thruster's thrust on this hull, 0 elsewhere) spends the redundant direction on calm: M1 and M4 push down
a little and M6 and M7 up, so that none of the four stops and starts again as its demand crosses zero. The wrench is the same.
At rest on its point every thruster used to stop or turn round two to three times a second; with it roll swings 0.35 degrees instead of
1.46 and pitch a third (simulated board, 12 runs each). The lateral pair has no such spare. Not measured in water: what it draws, and
what it does for the real hull.

Loss of M5 removes surge authority. Loss of either lateral removes an independent
lateral/yaw axis. A surviving mathematical rank after losing a vertical motor
does not supply automatic failed-motor reallocation in the current firmware.

## Commissioning

1. Confirm the installed wiring matches the seven output rows and the IMU's
   reported roll, pitch and yaw follow the control signs above.
2. Install matching Hengla/Pico images with propulsion isolated. Check protocol
   identity, `FRAME_ACT`, disarmed outputs and the normal arming diagnostics.
3. Qualify each positive vehicle force using a restrained wet thrust test and
   set the corresponding `MOT_n_DIRECTION`. A dry rotation check establishes
   shaft rotation only. Keep the kill switch attended during powered tests.
4. Verify pure surge, sway, heave, roll, pitch and yaw at low demand, then mixed
   axes and mode transitions. Retune the loaded vehicle's control gains.

Gyro-only MOTOR_DETECT can qualify angular response when movement is observable.
The axial M5 acts through the hull axis and requires translational thrust
qualification. Insufficient angular response returns a partial/failed result.
It never supplies a measured axial polarity. Preserve unrelated sensor tuning
and parameters while adjusting motor directions.

## Historical frames

Class 0 retains the legacy vectored-eight matrix, with horizontal M1–M4 and
vertical M5–M8. Class 1 is the historical five-thruster layout. Class 2 is the
vectored-eight geometry with placeholder arms requiring measurement. Class 3
retains the earlier proposed order of lateral aft, lateral forward, vertical
aft, vertical forward, axial, starboard roll, port roll. Select class 4 for the
owner's Arati numbering in this document.
