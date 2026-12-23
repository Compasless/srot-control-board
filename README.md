# Hengla: flight-control firmware for the SROT board

**The board is SROT. The firmware is Hengla.** It flies [Arati](https://github.com/Compasless/arati_ws),
a seven-thruster autonomous underwater vehicle.

An **ESP32** runs the control loops at 500 Hz on a core of its own: attitude, depth, thrust
allocation, motion primitives, arming and every failsafe. An **RP2350 Pico 2** drives the ESCs with
bidirectional DShot and reads each thruster's speed back. A companion computer (Arati's Raspberry
Pi 5) sends goals over one USB cable in MAVLink 2: "forward for 3 s", "turn 90 degrees", "hold this
depth". The board flies them and answers with a result.

![SROT and Hengla: the companion sends intent; the board owns attitude, depth, mixing and failsafes](docs/media/system.svg)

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
| Built, not yet in water | moves by measured distance and `POS_HOLD`, which need the companion's camera velocity |

The other environments in `platformio.ini` are bench and check builds. **Do not flash one to the
vehicle**: several hold the outputs off on purpose, and `esp32-rmt` expects different wiring.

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
