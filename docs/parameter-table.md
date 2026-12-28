# Every parameter

273 parameters, made from the board's own table by `tools/gen_parameters.py`: do not edit this page. A default here is what a board
with an empty flash and the image of the vehicle (`esp32-icm-arati`) starts on. How a value is saved, and what can wipe it: [parameters.md](parameters.md). The longer story of the older ones, and
the codes of the buttons: [PARAMETERS.md](../PARAMETERS.md).

## Attitude

| parameter | default | unit | what it does |
|---|---|---|---|
| `ATC_ANG_RLL_P` | 4 | 1/s | Outer loop: how fast a turn is asked for each radian the roll angle is off |
| `ATC_ANG_PIT_P` | 4 | 1/s | Outer loop: how fast a turn is asked for each radian the pitch angle is off |
| `ATC_ANG_YAW_P` | 6 | 1/s | Outer loop: how fast a turn is asked for each radian the yaw angle is off |
| `ATC_RAT_RLL_P` | 0.13 | torque per rad/s | Rate loop, proportional, roll |
| `ATC_RAT_RLL_I` | 0.05 | torque per rad | Rate loop, integral, roll: takes out what stands, as a propeller's torque |
| `ATC_RAT_RLL_D` | 0.0006 | torque per rad/s2 | Rate loop, derivative, roll: brakes a swing, and lets noise through |
| `ATC_RAT_RLL_IMAX` | 0.444 | share of full torque | The most the roll integral may give; 0 turns it off |
| `ATC_RAT_RLL_FLTD` | 30 | Hz | Low-pass on the roll derivative |
| `ATC_RAT_RLL_FLTT` | 30 | Hz | Low-pass on the roll rate that is asked for |
| `ATC_RAT_PIT_FLTD` | 30 | Hz | Low-pass on the pitch derivative |
| `ATC_RAT_PIT_FLTT` | 30 | Hz | Low-pass on the pitch rate that is asked for |
| `ATC_RAT_YAW_FLTD` | 5 | Hz | Low-pass on the yaw derivative |
| `ATC_RAT_YAW_FLTT` | 5 | Hz | Low-pass on the yaw rate that is asked for |
| `ATC_RAT_RLL_FF` | 0 | torque per rad/s | Torque given straight for the roll rate that is asked for |
| `ATC_RAT_PIT_P` | 0.12 | torque per rad/s | Rate loop, proportional, pitch |
| `ATC_RAT_PIT_I` | 0.018 | torque per rad | Rate loop, integral, pitch: takes out what stands, as a propeller's torque |
| `ATC_RAT_PIT_D` | 0.0015 | torque per rad/s2 | Rate loop, derivative, pitch: brakes a swing, and lets noise through |
| `ATC_RAT_PIT_IMAX` | 0.444 | share of full torque | The most the pitch integral may give; 0 turns it off |
| `ATC_RAT_PIT_FF` | 0 | torque per rad/s | Torque given straight for the pitch rate that is asked for |
| `ATC_RAT_YAW_P` | 0.18 | torque per rad/s | Rate loop, proportional, yaw |
| `ATC_RAT_YAW_I` | 0.05 | torque per rad | Rate loop, integral, yaw: takes out what stands, as a propeller's torque |
| `ATC_RAT_YAW_D` | 0.001 | torque per rad/s2 | Rate loop, derivative, yaw: brakes a swing, and lets noise through |
| `ATC_RAT_YAW_IMAX` | 0.222 | share of full torque | The most the yaw integral may give; 0 turns it off |
| `ATC_RAT_YAW_FF` | 0.08 | torque per rad/s | Torque given straight for the yaw rate that is asked for |
| `XC_FWD2YAW` | -0.14 | torque per unit of thrust ahead | What the pusher turns the bow by, given to yaw the other way beforehand |
| `ATC_DRAG_RLL` | 0 | torque per (rad/s)2 | Torque against the water's drag in a roll turn |
| `ATC_DRAG_PIT` | 0 | torque per (rad/s)2 | Torque against the water's drag in a pitch turn |
| `ATC_DRAG_YAW` | 0 | torque per (rad/s)2 | Torque against the water's drag in a yaw turn |
| `XC_YAW2RLL` | 0 | - | How much of a yaw turn is given to roll beforehand, since the hull leans in it |
| `XC_YAW2PIT` | 0 | - | How much of a yaw turn is given to pitch beforehand, since the hull leans in it |
| `TRIM_EN` | 0 | 0/1 | Learns the torque that holds the hull level against a centre of buoyancy off the middle |
| `TRIM_LEAK` | 0.002 | 1/s | How fast that learnt torque is forgotten |
| `TRIM_MAX` | 0.3 | share of full torque | The most of it |
| `ATC_ACC_R_MAX` | 70 | deg/s2 | How sharply the angle that is asked for may start and stop turning, roll |
| `ATC_ACC_P_MAX` | 70 | deg/s2 | How sharply the angle that is asked for may start and stop turning, pitch |
| `ATC_ACC_Y_MAX` | 90 | deg/s2 | How sharply the angle that is asked for may start and stop turning, yaw |
| `ICM_BIAS_TAU` | 60 | s | How slowly the gyro's drift is learnt from the BNO085; 0 keeps the drift of the first still second |
| `ATC_RAT_RLL_SMAX` | 4 | torque per s | How fast P and D together may change on roll; past it they are turned down. 0 is off |
| `ATC_RAT_PIT_SMAX` | 4 | torque per s | How fast P and D together may change on pitch; past it they are turned down. 0 is off |
| `ATC_RAT_YAW_SMAX` | 4 | torque per s | How fast P and D together may change on yaw; past it they are turned down. 0 is off |
| `ATC_RAT_RLL_PDMX` | 1 | share of full torque | The most P and D together may give on roll; 0 is no limit |
| `ATC_RAT_PIT_PDMX` | 1 | share of full torque | The most P and D together may give on pitch; 0 is no limit |
| `ATC_RAT_YAW_PDMX` | 0.3 | share of full torque | The most P and D together may give on yaw; 0 is no limit |

## Depth

| parameter | default | unit | what it does |
|---|---|---|---|
| `HEADROOM_DEPTH` | 0.5 | m | How far under the surface a scripted manoeuvre stays |
| `DEPTH_P` | 1.2 | heave per m, m s, m/s | The one-loop depth controller, P; used when DEPTH_VEL_P is 0 |
| `DEPTH_I` | 0.3 | heave per m, m s, m/s | The one-loop depth controller, I; used when DEPTH_VEL_P is 0 |
| `DEPTH_D` | 0.2 | heave per m, m s, m/s | The one-loop depth controller, D; used when DEPTH_VEL_P is 0 |
| `DEPTH_FLTE` | 2 | Hz | Low-pass on the depth error: takes out the barometer's single-sample steps of 4 cm |
| `DEPTH_SLEW` | 0.3 | heave per s | How fast the heave output may change |
| `DEPTH_EST_W` | 3 | rad/s | Bandwidth of the depth estimator that mixes the barometer with the accelerometer; 0 is the barometer alone |
| `BARO_JIT_MAX` | 25 | mbar | A barometer that jumps by more than this from sample to sample is not healthy, and every mode that holds depth is refused |
| `DEPTH_VEL_MAX` | 0.1 | m/s | The fastest a held depth is gone back to |
| `DEPTH_POS_P` | 1 | 1/s | Cascade, outer: the vertical speed asked for each metre off |
| `DEPTH_VEL_P` | 1 | heave per m/s | Cascade, inner, P: heave for the vertical speed that is missing |
| `DEPTH_VEL_I` | 0.8 | heave per m/s | Cascade, inner, I: heave for the vertical speed that is missing |
| `DEPTH_SEAT_M` | 0.1 | m | Going down through this depth, where the hull is just under, the depth loop begins on the trim it has learnt. 0 is off |
| `DEPTH_TRIM` | 0.05 | heave | The heave it begins a hold with, for a hull that floats |

## Moves

| parameter | default | unit | what it does |
|---|---|---|---|
| `STUNT_SPIN_CNT` | 1 | turns | How many turns a spin makes |
| `STUNT_RATE` | 90 | deg/s | How fast a scripted roll or spin turns |
| `MOVE_CRUISE_MAX` | 0.8 | share of full thrust | The most thrust a move may ask for |
| `MOVE_ACCEL` | 1.25 | per s | How fast a timed leg's thrust comes up |
| `MOVE_BRAKE_GAIN` | 0.55 | - | Thrust the other way at the end of a timed leg, as a share of the leg's own |
| `MOVE_BRAKE_K` | 0.6 | s | How long it brakes, for each share of thrust the leg had |
| `MOVE_DEPTH_RATE` | 0.1 | m/s | How fast a dive goes |
| `MOVE_DEPTH_ACC` | 0.1 | m/s2 | How a dive slows into its depth |
| `MOVE_YAW_RATE` | 45 | deg/s | How fast a turn goes when the move does not say |
| `MOVE_HOLD_XY` | 2 | 0/1/2 | Dives (1) and turns as well (2) keep their point over the floor by the bottom camera |
| `TURN_HOLD_I` | 1 | 0/1 | A turn keeps the yaw integral it had, instead of winding up against its own motion |

## Sticks

| parameter | default | unit | what it does |
|---|---|---|---|
| `BTNn_FUNCTION` | see PARAMETERS.md | code | What joystick button n does (the codes: PARAMETERS.md, Buttons) |
| `JS_GAIN_DEFAULT` | 0.5 | share | The gain the sticks start on; the buttons step it |
| `LIGHTS_STEP` | 0.1 | share | One press of the lights' buttons |
| `PILOT_SPEED` | 1 | share | The most the sticks may ask for |
| `PILOT_YAW_RATE` | 45 | deg/s | Turn rate at full stick |
| `PILOT_EXPO` | 0.3 | 0 to 1 | Softer around the middle of the stick |
| `THR_TRIM_EN` | 0 | 0/1 | Learns the heave that holds the depth, so that the middle of the stick means stay |
| `THR_TRIM_TAU` | 4 | s | How slowly it is learnt |
| `THR_TRIM_MAX` | 0.25 | heave | The most of that |

## Thrusters

| parameter | default | unit | what it does |
|---|---|---|---|
| `FRAME_REVERSE` | 0 | 0/1 | Turns all six demands round. 0 on this hull |
| `FRAME_CLASS` | 4 | code | Which hull: 4 is Arati's seven thrusters. Read at power-on |
| `ALLOC_PRIO` | 0 | code | What gives way first when the thrusters cannot do everything |
| `MOT_KEEP_TURN` | 0.04 | share | A pair keeps turning at this against each other, so that nothing stops and starts around zero |
| `MOT_1_DIRECTION` | -1 | 1 or -1 | Which way thruster 1 pushes. Change one at a time, with the propellers clear |
| `MOT_2_DIRECTION` | 1 | 1 or -1 | Which way thruster 2 pushes. Change one at a time, with the propellers clear |
| `MOT_3_DIRECTION` | 1 | 1 or -1 | Which way thruster 3 pushes. Change one at a time, with the propellers clear |
| `MOT_4_DIRECTION` | -1 | 1 or -1 | Which way thruster 4 pushes. Change one at a time, with the propellers clear |
| `MOT_5_DIRECTION` | 1 | 1 or -1 | Which way thruster 5 pushes. Change one at a time, with the propellers clear |
| `MOT_6_DIRECTION` | 1 | 1 or -1 | Which way thruster 6 pushes. Change one at a time, with the propellers clear |
| `MOT_7_DIRECTION` | 1 | 1 or -1 | Which way thruster 7 pushes. Change one at a time, with the propellers clear |
| `MOT_8_DIRECTION` | 1 | 1 or -1 | Which way thruster 8 pushes. Change one at a time, with the propellers clear |
| `FRAME_CONFIG` | 2 | code | Read by nothing today: kept so that old parameter files load |
| `MOT_PWM_TYPE` | 4 | code | What the ESCs are spoken to with |
| `MOT_PWM_MIN` | 1100 | us | Pulse length at full astern and full ahead, for ESCs on PWM |
| `MOT_PWM_MAX` | 1900 | us | Pulse length at full astern and full ahead, for ESCs on PWM |
| `MOT_THST_EXPO` | 0.65 | 0 to 1 | Thrust grows with the square of the speed; this straightens it |
| `MOT_SPIN_MIN` | 0 | share | The least a thruster is given once it is asked to push. 0: no floor |
| `MOT_REV_HYST` | 0.04 | share | A thruster changes its way round only when it is asked for more than this the other way |
| `MOT_SPIN_ARM` | 0 | share | What every thruster turns at when armed and nothing is asked |
| `MOT_BAT_V_MIN` | 13.2 | V | Between these the output is raised as the pack falls; 0 is off |
| `MOT_BAT_V_MAX` | 16.8 | V | Between these the output is raised as the pack falls; 0 is off |

## Motor speed (Pico)

| parameter | default | unit | what it does |
|---|---|---|---|
| `RPM_KP` | 0.6 | - | The speed loop, P |
| `RPM_KI` | 0.02 | - | The speed loop, I |
| `RPM_FF_A` | 0.000278 | - | Throttle for a speed, before the loop corrects it |
| `RPM_IDLE` | 0 | rpm | The slowest a motor turns, the least the loop holds, and the speed of full thrust |
| `RPM_MAX` | 3600 | rpm | The slowest a motor turns, the least the loop holds, and the speed of full thrust |
| `RPM_FILT` | 0.3 | 0 to 1 | How much of each new speed reading is believed |
| `RPM_SLEW` | 0 | per step | How fast the throttle may change |
| `RPM_MIN_TGT` | 30 | rpm | The slowest a motor turns, the least the loop holds, and the speed of full thrust |
| `RPM_LOOP` | 0 | 0/1 | The Pico holds each motor at its speed (1) or passes the throttle on (0) |
| `DSHOT_BIDIR` | 1 | 0/1 | The ESCs answer with their speed |

## Failsafes

| parameter | default | unit | what it does |
|---|---|---|---|
| `LEAK_EN` | 1 | 0/1 | Surfaces on water in the hull |
| `FS_GCS_SYSID` | 255 | MAVLink id | Whose heartbeat that is; 0 is anybody's |
| `FS_GCS_COMPID` | 191 | MAVLink id | Whose heartbeat that is; 0 is anybody's |
| `FS_GCS_ENABLE` | 1 | 0/1 | Surfaces when the companion says nothing for 5 s |
| `FS_BAT_ENABLE` | 1 | 0/1 | Surfaces on a low thruster pack |
| `FS_BAT_VOLTAGE` | 13.2 | V | Low is under this |
| `FS_DEPTH_MAX` | 10 | m | Deeper than this for a second and it surfaces, in any mode |
| `FS_ESC_TEMP` | 100 | deg C | An ESC hotter than this is said |
| `FS_ESC_TEMP_ACT` | 0 | 0/1 | And 1 also surfaces |
| `ARMING_CHECK` | 1 | 0/1 | Refuses to arm on an unhealthy sensor. Leave it on |
| `ESPNOW_EN` | 1 | 0/1 | Listens to the power board: kill switch, thruster pack, hull pressure |
| `KILL_ESC_WIT` | 1 | 0/1 | When the power board's radio is lost under water, ESCs that answer are taken as proof that the power is on |

## Tuning

| parameter | default | unit | what it does |
|---|---|---|---|
| `ST_ANGLE_MAX` | 70 | deg, deg/s, m, rpm | A tune ends when the hull leans, spins, sinks or a motor runs past this |
| `ST_RATE_MAX` | 360 | deg, deg/s, m, rpm | A tune ends when the hull leans, spins, sinks or a motor runs past this |
| `ST_DEPTH_DELTA` | 2 | deg, deg/s, m, rpm | A tune ends when the hull leans, spins, sinks or a motor runs past this |
| `ST_RPM_MAX` | 4500 | deg, deg/s, m, rpm | A tune ends when the hull leans, spins, sinks or a motor runs past this |
| `MTUNE_EN` | 0 | 0/1 | Lets the motors be tuned |
| `ATUNE` | 0 | 0/1 | Starts the autotune |
| `CTRL_TRACE` | 0 | 0/1 | Sends the control loops' insides at 20 Hz |
| `ATUNE_AXES` | 15 | bits | On which axes; chosen while disarmed |

## Heading

| parameter | default | unit | what it does |
|---|---|---|---|
| `MAG_YAW_REF` | 1 | 0/1 | Takes north from the magnetometer once at the start; the gyros carry it from there |
| `MAG_FIELD_MIN` | 8 | uT | A field outside these is iron nearby, and gives no north |
| `MAG_FIELD_MAX` | 120 | uT | A field outside these is iron nearby, and gives no north |
| `MAG_DECL` | 0.4 | deg | From magnetic to true north, east positive |
| `MAG_ALIGN` | 0 | 0/1 | Set to 1: takes north again now, disarmed only |

## Power and signs

| parameter | default | unit | what it does |
|---|---|---|---|
| `RGB_BRIGHTNESS` | 64 | 0 to 255 | The board's light |
| `PM1_SRC` | 1 | code | Where the voltage of the electronics (1) and thruster (2) pack comes from |
| `PM2_SRC` | 2 | code | Where the voltage of the electronics (1) and thruster (2) pack comes from |
| `PM1_VMULT` | 9.8 | V per V | The divider in front of the board's own voltage input |
| `PM2_VMULT` | 1 | - | Trims the volts the power board reports |
| `BUZZ_MASK` | 255 | bits | Which events beep |
| `THR_BEEP_EN` | 1 | 0/1 | The thrusters beep as well |
| `BUZZ_DUTY` | 30 | % | How loud |

## Pins and outputs

| parameter | default | unit | what it does |
|---|---|---|---|
| `SYS_PARAM_VER` | 4 | - | Read only: which set of defaults the board was filled from |
| `PIN_BUZZER` | 32 | GPIO | The ESP32 pin for BUZZER. Read at power-on |
| `PIN_RGB` | 2 | GPIO | The ESP32 pin for RGB. Read at power-on |
| `PIN_LEAK` | 35 | GPIO | The ESP32 pin for LEAK. Read at power-on |
| `PIN_BATTVOLT` | 39 | GPIO | The ESP32 pin for BATTVOLT. Read at power-on |
| `PIN_BATTCURR` | 36 | GPIO | The ESP32 pin for BATTCURR. Read at power-on |
| `PIN_SDCS` | 33 | GPIO | The ESP32 pin for SDCS. Read at power-on |
| `PIN_LORACS` | 5 | GPIO | The ESP32 pin for LORACS. Read at power-on |
| `PIN_LORADIO` | 34 | GPIO | The ESP32 pin for LORADIO. Read at power-on |
| `SERVOn_ROLE` | 1, 2 | code, us | Output n: what drives it, its shortest, longest and resting pulse, and what it is allowed to be |
| `SERVOn_FUNCTION` | 0 | code, us | Output n: what drives it, its shortest, longest and resting pulse, and what it is allowed to be |
| `SERVOn_MIN` | 1100 | code, us | Output n: what drives it, its shortest, longest and resting pulse, and what it is allowed to be |
| `SERVOn_MAX` | 1900 | code, us | Output n: what drives it, its shortest, longest and resting pulse, and what it is allowed to be |
| `SERVOn_TRIM` | 1500 | code, us | Output n: what drives it, its shortest, longest and resting pulse, and what it is allowed to be |

## Calibration

| parameter | default | unit | what it does |
|---|---|---|---|
| `CAL_GYRO_OX` | 0 | deg/s, m/s2, uT | What the sensor reads at rest, taken off. Written by the calibration, not by hand |
| `CAL_GYRO_OY` | 0 | deg/s, m/s2, uT | What the sensor reads at rest, taken off. Written by the calibration, not by hand |
| `CAL_GYRO_OZ` | 0 | deg/s, m/s2, uT | What the sensor reads at rest, taken off. Written by the calibration, not by hand |
| `CAL_ACC_OX` | 0 | deg/s, m/s2, uT | What the sensor reads at rest, taken off. Written by the calibration, not by hand |
| `CAL_ACC_OY` | 0 | deg/s, m/s2, uT | What the sensor reads at rest, taken off. Written by the calibration, not by hand |
| `CAL_ACC_OZ` | 0 | deg/s, m/s2, uT | What the sensor reads at rest, taken off. Written by the calibration, not by hand |
| `CAL_ACC_SX` | 1 | - | Its scale on that axis. Written by the calibration |
| `CAL_ACC_SY` | 1 | - | Its scale on that axis. Written by the calibration |
| `CAL_ACC_SZ` | 1 | - | Its scale on that axis. Written by the calibration |
| `CAL_MAG_OX` | 0 | deg/s, m/s2, uT | What the sensor reads at rest, taken off. Written by the calibration, not by hand |
| `CAL_MAG_OY` | 0 | deg/s, m/s2, uT | What the sensor reads at rest, taken off. Written by the calibration, not by hand |
| `CAL_MAG_OZ` | 0 | deg/s, m/s2, uT | What the sensor reads at rest, taken off. Written by the calibration, not by hand |
| `CAL_MAG_SX` | 1 | - | Its scale on that axis. Written by the calibration |
| `CAL_MAG_SY` | 1 | - | Its scale on that axis. Written by the calibration |
| `CAL_MAG_SZ` | 1 | - | Its scale on that axis. Written by the calibration |
| `CAL_BARO_Z` | 0 | mbar | The pressure at the surface, from the last calibration of the depth |
| `CAL_LVL_R` | 0 | deg | How the board sits in the hull, roll |
| `CAL_LVL_P` | 0 | deg | How the board sits in the hull, pitch |
| `CAL_MDIR1` | 1 | 1 or -1 | Which way thruster 1 was found to turn; MOT_1_DIRECTION goes on top of it |
| `CAL_MDIR2` | 1 | 1 or -1 | Which way thruster 2 was found to turn; MOT_2_DIRECTION goes on top of it |
| `CAL_MDIR3` | 1 | 1 or -1 | Which way thruster 3 was found to turn; MOT_3_DIRECTION goes on top of it |
| `CAL_MDIR4` | 1 | 1 or -1 | Which way thruster 4 was found to turn; MOT_4_DIRECTION goes on top of it |
| `CAL_MDIR5` | 1 | 1 or -1 | Which way thruster 5 was found to turn; MOT_5_DIRECTION goes on top of it |
| `CAL_MDIR6` | 1 | 1 or -1 | Which way thruster 6 was found to turn; MOT_6_DIRECTION goes on top of it |
| `CAL_MDIR7` | 1 | 1 or -1 | Which way thruster 7 was found to turn; MOT_7_DIRECTION goes on top of it |
| `CAL_MDIR8` | 1 | 1 or -1 | Which way thruster 8 was found to turn; MOT_8_DIRECTION goes on top of it |
| `HULL_REF_KPA` | 0 | kPa | The hull's pressure when it was closed: a leak shows against it. 0: not set |
