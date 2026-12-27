<img src="docs/media/title.webp" alt="Arati's red bow with its propeller; under it a red mark for every 2 ms: 200 decisions, 0.4 seconds" width="100%">

# Hengla: flight-control firmware for the SROT board

**The board is SROT. The firmware is Hengla.** It flies [Arati](https://github.com/Compasless/arati_ws),
a seven-thruster autonomous underwater vehicle.

An **ESP32** runs the control loops at 500 Hz on a core of its own: attitude, depth, thrust
allocation, motion primitives, arming and every failsafe. An **RP2350 Pico 2** drives the ESCs with
bidirectional DShot and reads each thruster's speed back. A companion computer (Arati's Raspberry
Pi 5) sends goals over one USB cable in MAVLink 2: "forward for 3 s", "turn 90 degrees", "hold this
depth". The board flies them and answers with a result.


## Give it a way, and it swims it

<img src="docs/media/line.webp" alt="Seven points in a pool, the smooth curve the board makes of them, and the hull every two seconds on its way" width="100%">

Simulated, with this very firmware. [How a line is swum](docs/trajectories.md) · [how a seen thing gets its place](docs/seen-things.md)

## Start here

```sh
./hengla check     # every host test, about a minute, no board needed
./hengla build     # the vehicle image and the Pico
./hengla same      # after a refactor: the images must be the same bytes as main's
./hengla arati     # arati_ws's checks of the shared wire, against this tree
```

You need Python 3, `g++` and [PlatformIO](https://platformio.org/). Read
[AGENTS.md](AGENTS.md) before changing control, arming or the wire: it is one page of rules that
each cost us something.

## What runs on the vehicle

| | |
|---|---|
| Image | `esp32-icm-arati` for the ESP32, `pico` for the co-processor |
| Thrusters | seven, `FRAME_CLASS` 4 ([map](docs/THRUSTER_MAP.md)). The build default is still 0, the older eight-thruster frame, so it must be set |
| Sensors | ICM-42605 at 500 Hz with the BNO085 as its reference, Bar30 depth, leak, both packs |
| In water, 2026-12-18 | depth, attitude and heading hold, every timed move, both turns, the arc and the kill switch, untethered |
| Built, not yet in water | moves by measured distance, `POS_HOLD` and drawn lines (`follow`, revision 32), which need the companion's downward camera. Revision 33 is on main; none of it has flown in water |

The other environments in `platformio.ini` are bench and check builds. **Do not flash one to the
vehicle**: several hold the outputs off on purpose, and `esp32-rmt` expects different wiring.

## One tick of the loop

The control loop runs every 2 ms, on the core nothing else may interrupt. Its order is fixed by the code, and
[the architecture page](ARCHITECTURE.md#2-the-control-loop-per-2-ms-tick) has the detail behind each stage.


The stages run in this order; the repository has no measured width for each, so none is drawn to scale. Three rules come out of the order.
A stick that has gone quiet is ramped to zero before any demand is made, so a lost operator never keeps driving. The safety gates
run before the demands, so a failsafe can change the mode in the same tick it is raised. And the thruster outputs are the last thing
computed, so each tick's delivered thrust is what the attitude and depth loops see on the next.

## Who does what, and over which wire


The companion sends goals, never a thruster command. The board holds the attitude, the depth and the motors against the water, and
answers each goal with one terminal result. The Pico 2 drives the seven electronic speed controllers with bidirectional DShot and reads
back each motor's speed, so the board knows whether a thruster is turning. Bondor is a second link, and only one sender commands at a
time. [The shared wire contract](COMPANION_COMMS.md) is the document the companion codes against.

## How a move ends, and how a failsafe is chosen

A move is braked on the board, not by the companion, and every move ends with exactly one answer:
`ACCEPTED`, `CANCELLED`, `FAILED` or `DENIED`, with `TEMPORARILY_REJECTED` on a busy lock. A companion that never receives the
terminal answer waits forever, so this is an invariant of the wire ([AGENTS.md](AGENTS.md), invariant 3). The braking, the turns and
the arc are in [ALGORITHMS §11](ALGORITHMS.md#11-auto-movement-primitives-controlmovementcpp-mode-23).

Every failsafe is a timer or a freshness check in the code. They are not a single switch, and the longest is the operator's:

![Silent computer: the board rises at 5 s and disarms at the surface](docs/media/ladder.webp)

Simulated firmware, not water: the heartbeat stops at 0 s; the failsafe surfaces the hull at 5 s; the board says it is surfaced and disarmed at 22.4 s.

The full inventory of what is armed, when, and what clears it is [FAILSAFES.md](docs/FAILSAFES.md). A stale input that keeps being
used is the bug class this firmware has repeated most, so every external input carries a value, a stamp and a valid flag.

## Estimates: depth, speed and heading

The board estimates its attitude from the BNO085 and the ICM-42605, depth from the Bar30, and its own speed from what its thrusters
do. [ALGORITHMS §1, §4 and §5](ALGORITHMS.md) give each estimator and its model. Two things a reader must know before trusting a
number from the board:

- The speed of the hull over the floor comes from the companion's downward camera, and is only trusted while it is fresh. The board
  learns its own thrust and drag (revision 21), and carries the speed through a camera gap by that model (revisions 21 to 33).
- Revision 33 adds one filter that never stops. It holds the speed by the accelerometer, the thrust model and what it learnt from the
  camera, so a line or a measured leg keeps its speed for about ten blind seconds in the simulator. Those figures are simulated.

A value the board cannot stand behind is not sent as zero. A missing depth reads as no depth, and the arming and the failsafes refuse
to act on it.

## The revisions, as a timeline

Each revision changed what a mission can rely on. Revisions below 20 are the foundations (heading, braking, reporting); from 20 on the
board does things a mission can ask for. The companion checks the revision it is talking to, and refuses a move the board is too old
for (`FW_BEHAVIOUR_REV` in `include/config.h`).


The plain words are in [REVISIONS.txt](docs/REVISIONS.txt).
Revision 33 is on this repository's main branch.

## Where things are

```
src/tasks/      the FreeRTOS tasks; task_control_loop.cpp is the 500 Hz loop
src/control/    controllers, allocator, estimators, moves, arming, safety
src/comms/      MAVLink in and out, parameters, missions
src/drivers/    IMUs, Bar30, Pico link, LoRa, SD, display
src/pico/       the RP2350 thruster firmware
src/second_board/  the older rotary power switch (new builds use srot_power_subsystem)
include/        config.h (every constant and default), state_types.h (the shared state)
shared/         protocols both ends of a link compile
test/           host tests of the real sources, and a QEMU boot check
lib/mavlink/    generated MAVLink headers, only the dialects ardupilotmega needs
docs/           everything else to read; docs/history/ is dated records
```

## Build & flash
Uses [PlatformIO](https://platformio.org/). Pick the env in the VSCode status bar, or:

| Target | Env | Flash |
|---|---|---|
| **ESP32**, on Arati | `esp32-icm-arati` | `pio run -e esp32-icm-arati -t upload` |
| **Pico 2** thruster co-processor | `pico` | `pio run -e pico -t upload` |
| **ESP32**, a bare board without the ICM | `esp32doit-devkit-v1` *(default)* | `pio run -t upload` |
| Older rotary power board | `second-board` | `pio run -e second-board -t upload` |

First Pico flash: hold **BOOTSEL** while plugging in USB (UF2 bootloader).

Thruster-pack voltage comes from a separate power board; this ESP32's own ADC
reads the *electronics* pack. Use the dedicated
[ESP32-C3 power subsystem](https://github.com/Compasless/srot_power_subsystem)
for the installed A3144 Hall switch, or the legacy `second-board` environment
for AS5600 rotary hardware. Do not operate both senders at once.

Select `PM2_SRC=2` and `ESPNOW_EN=0` (auto) or `1` (force on); `-1` forces
the radio off. The C3 emits the existing six-byte frame on channel 1 at 4 Hz,
so no receiver wire change is needed. `PM2_VMULT=1.0` takes its calibrated
volts as sent. Without a valid measurement the voltage feedforward and
low-thruster-battery check have no data. The physical MOSFET cut remains
local; Hengla's kill flag is indication, while Arati adds its own arm gate.
See the [power-board integration guide](https://github.com/Compasless/srot_power_subsystem/blob/main/docs/INTEGRATION.md)
for `/arati/thruster_pack`, `/arati/safety`, Bondor/LoRa and freshness checks.

> The ESP32 thruster backend is selectable in `include/config.h` (`THRUSTER_BACKEND`): `PICO`
> (default — gives you RPM) or `RMT` (on-board DShot, no Pico, no RPM).

> **Export your parameters before reflashing.** A plain upload preserves NVS, but a build that
> bumps `PARAM_DEFAULTS_VER` rewrites every parameter from its default. Bondor →
> Parameters → Export (the file also carries the `CAL_*` sensor calibration).

> **A board last flashed before the partition change** (NVS 20 KB → 128 KB, August 2026) needs one
> full erase. Flash it once with
> `pio run -t erase` **then** `pio run -t upload`, and re-import your parameters afterwards.
> Full procedure and rationale: [PARAMETERS.md](PARAMETERS.md) and [AUDIT.md](docs/AUDIT.md) R14.

## Read

| | |
|---|---|
| [ARCHITECTURE](ARCHITECTURE.md) | tasks, the control loop, the modes, tuning |
| [ALGORITHMS](ALGORITHMS.md) | what each controller computes |
| [COMPANION_COMMS](COMPANION_COMMS.md) | the wire contract with the companion |
| [PARAMETERS](PARAMETERS.md) | every parameter, its default and unit |
| [HARDWARE](HARDWARE.md) | pins, buses, power |
| [The control loop](docs/control-loop.md) | the 500 Hz tick, its stages and its timers |
| [Flight modes](docs/modes.md) | the twelve modes, what each holds, and which one for which job |
| [Trajectories](docs/trajectories.md) | a drawn line: its curve, its checks, what it needs |
| [Estimates](docs/estimators.md) | attitude, depth, speed over the floor, and the board's own model |
| [Seen things](docs/seen-things.md) | how a picture becomes a place, and how the board flies to it |
| [Every parameter](docs/parameter-table.md) | its default and what it does, made from the code |
| [Parameters](docs/parameters.md) | how a value is saved, and what can wipe it |
| [Building](docs/building.md) | the two images and the checks before a build is used |
| [The bench](docs/bench.md) | the levels a change passes before water |
| [docs/](docs/README.md) | the rest, one line each |

## The suite

| Repo | What it is |
|---|---|
| **srot-control-board** *(this repo)* | Hengla firmware: ESP32 flight controller and RP2350 thruster co-processor |
| [srot_power_subsystem](https://github.com/Compasless/srot_power_subsystem) | ESP32-C3 Hall/MOSFET thruster power switch and calibrated ESP-NOW battery sender |
| [srot-ground-station](https://github.com/Compasless/srot-ground-station) | Bondor desktop GCS + ESP32-C3 LoRa bridge |
| [srot-esc-flasher](https://github.com/Compasless/srot-esc-flasher) | BLHeli 4-way bench programming interface |
| [srot-esc-firmware](https://github.com/Compasless/srot-esc-firmware) | ESC firmware source and supported targets |
| [srot-esc-configurator](https://github.com/Compasless/srot-esc-configurator) | Browser ESC configuration/programming UI |
| [arati_ws](https://github.com/Compasless/arati_ws) | Arati, the ROS 2 stack on the companion computer: perception, missions, localization |

> **Flash Bluejay first.** Bidirectional DShot — and therefore every RPM-based feature here
> (thruster-health detection, stall detect, thrust trim) — needs **Bluejay**, not stock
> BLHeli_S. Use `srot-esc-flasher` before you fly this.

## Licence

[Apache License 2.0](LICENSE). Copyright 2026 Rakibul Islam and Muhammad Fahim Faisal (Compasless).

Use it, change it, sell what you build with it. Keep the copyright and [NOTICE](NOTICE), and say what you changed. The licence doesn't cover the Compasless, SROT, Hengla or Bondor names, beyond saying where the code came from.

It comes with no warranty. This code moves real thrusters: what you build with it, and what that does, is your responsibility and not ours.

One exception: compiled Pico firmware links two GPL-3.0 libraries, so a built Pico image is passed on under GPL-3.0. [NOTICE](NOTICE) has the details.
