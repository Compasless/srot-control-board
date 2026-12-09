"""Build the bench-tested ESP-IDF 4.4.7 I2C timeout correction for ICM profiles."""

from hashlib import sha256
import json
from pathlib import Path
from urllib.request import urlopen

Import("env")

_FRAMEWORK = "framework-arduinoespressif32"
_FRAMEWORK_VERSION = "3.20017.241212+sha.dcc1105b"
_SOURCE = (
    "https://raw.githubusercontent.com/espressif/esp-idf/"
    "38eeba213aa695aabfd6d89aa9f5078dbe5a94c3/components/driver/i2c.c"
)
_SOURCE_SHA256 = "7111985c6cacff1d995d9adde1616c44afe7733aa25930e0154e123cb0308e9a"
_PATCHED_SHA256 = "03e8288f8212af95e6f2d51356ef85e154482e8ac2fc94df2d7e0c3d8e53d6e7"
_ORIGINAL = b"""        if (wait_time - ticks_start > ticks_to_wait) { // out of time
            wait_time = I2C_CMD_ALIVE_INTERVAL_TICK;
        } else {
            wait_time = ticks_to_wait - (wait_time - ticks_start);
            if (wait_time < I2C_CMD_ALIVE_INTERVAL_TICK) {
                wait_time = I2C_CMD_ALIVE_INTERVAL_TICK;
            }
        }
"""
# Backport the wait correction from ESP-IDF commit 976b847. Unsigned elapsed
# time also handles a tick counter wrap before the command deadline.
_BOUNDED = b"""        const TickType_t elapsed = wait_time - ticks_start;
        wait_time = elapsed >= ticks_to_wait ? 0 :
            MIN(ticks_to_wait - elapsed, I2C_CMD_ALIVE_INTERVAL_TICK);
"""

framework = Path(env.PioPlatform().get_package_dir(_FRAMEWORK))
version = json.loads((framework / "package.json").read_text(encoding="utf-8"))["version"]
if version != _FRAMEWORK_VERSION:
    raise RuntimeError(f"Requalify the I2C 4.4.7 timeout correction for Arduino framework {version}")

build = Path(env.subst("$BUILD_DIR"))
generated = build / "bounded-i2c-source" / "i2c.c"
if not generated.is_file() or sha256(generated.read_bytes()).hexdigest() != _PATCHED_SHA256:
    with urlopen(_SOURCE, timeout=30) as response:
        source = response.read()
    if sha256(source).hexdigest() != _SOURCE_SHA256 or source.count(_ORIGINAL) != 1:
        raise RuntimeError("The pinned ESP-IDF I2C source failed verification")
    patched = source.replace(_ORIGINAL, _BOUNDED, 1)
    if sha256(patched).hexdigest() != _PATCHED_SHA256:
        raise RuntimeError("The generated ESP-IDF I2C source does not match the bench-tested patch")
    generated.parent.mkdir(parents=True, exist_ok=True)
    generated.write_bytes(patched)

# Add the driver as a regular object. Its public symbols resolve before the
# stock archive member, which stays unused. Both Arduino Wire ports use it.
env.BuildSources(str(build / "bounded-i2c"), str(generated.parent))
