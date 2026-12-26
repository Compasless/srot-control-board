# Building and flashing


The firmware is built with PlatformIO. `platformio.ini` defines 17 environments; the vehicle uses two of them, and the rest are
bench builds, check builds, or older boards. `./hengla` is the entry point for each job.

## What each job runs

| job | what it runs | where it is defined |
|---|---|---|
| `./hengla build` | the vehicle's two images: `esp32-icm-arati` and `pico` | `platformio.ini`, the `hengla` script |
| `./hengla check` | the documents (`test/host/test_docs.py`), the regressions (`test/host/run_regressions.py`), the native tests (`tools/run_native_tests.sh`), and the other host tests the script lists | the `hengla` script |

## The two images for the vehicle

| image | the chip | flash |
|---|---|---|
| `esp32-icm-arati` | the ESP32, the flight controller | `pio run -e esp32-icm-arati -t upload` |
| `pico` | the Pico 2, the thruster co-processor | `pio run -e pico -t upload` |

Flash both from one checkout. The first Pico flash needs BOOTSEL held while the USB is plugged in. An ordinary upload keeps
the parameters; the warnings for an erase and for a version bump are on the [parameters page](parameters.md).

## The checks before a build is used

`./hengla check` runs every host test, with no board and in about a minute. It runs the document links, the regression set,
the barometer and output-permission tests, the native tests, and five host tests (the Arati twin, the build manifest, the I²C
recovery, the ICM mount and the ICM timing). `./hengla same` shows that a refactor produced the same bytes as main, and
`./hengla arati` runs the companion's checks of the shared wire against this tree.

Source: `platformio.ini`, the `hengla` script, the README's build and flash table.
