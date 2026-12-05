#!/usr/bin/env python3
"""Run the real Bar30 driver and vendored MS5837 against a fake sensor and clock."""
from pathlib import Path
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
root = HERE.parents[1]
with tempfile.TemporaryDirectory(prefix="hengla-bar30-") as directory:
    binary = Path(directory) / "bar30_poll"
    subprocess.run([
        "g++", "-std=c++17", "-O0", "-g", "-DSROT_BAR30_OSR8192", "-I" + str(HERE / "shim"),
        "-I" + str(root / "src"), "-I" + str(root / "lib/MS5837"),
        str(HERE / "bar30_poll.cpp"), str(root / "src/drivers/bar30.cpp"),
        str(root / "lib/MS5837/MS5837.cpp"), "-o", str(binary)], check=True)
    for scenario in ("steady", "bus_error", "recovery"):
        subprocess.run([str(binary), scenario], check=True)
print("Bar30 poll: 3 scenarios passed; all timings are simulated, no hardware operated")
