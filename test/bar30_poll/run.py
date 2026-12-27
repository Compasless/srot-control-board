#!/usr/bin/env python3
"""Run the real Bar30 driver and vendored MS5837 against a fake sensor and clock."""
from pathlib import Path
import subprocess
import tempfile
import sys

HERE = Path(__file__).resolve().parent
root = HERE.parents[1]
scenarios = ("idle_retry", "hot_unplug", "stuck_boot", "steady", "deferred", "bus_error", "recovery", "rollover", "smooth_motion",
             "jitter_faults", "startup_faults", "pressure_time", "temperature_reuse", "hold_time")
for profile in ("standard", "osr8192"):
    with tempfile.TemporaryDirectory(prefix="hengla-bar30-") as directory:
        binary = Path(directory) / ("bar30_poll.exe" if sys.platform == "win32" else "bar30_poll")
        flags = ["-DSROT_BAR30_OSR8192"] if profile == "osr8192" else []
        subprocess.run([
            "g++", "-std=c++17", "-O0", "-g", *flags, "-I" + str(HERE / "shim"),
            "-I" + str(root / "src"), "-I" + str(root / "lib/MS5837"),
            str(HERE / "bar30_poll.cpp"), str(root / "src/drivers/bar30.cpp"),
            str(root / "lib/MS5837/MS5837.cpp"), "-o", str(binary)], check=True)
        for scenario in scenarios:
            subprocess.run([str(binary), scenario], check=True)
        print(f"Bar30 {profile}: {len(scenarios)} scenarios passed")
print("All timings are simulated, no hardware operated")
