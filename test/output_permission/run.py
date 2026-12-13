#!/usr/bin/env python3
"""Run the actual output task against synthetic clock/RTOS/I/O boundaries."""
from pathlib import Path
import argparse
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--source", type=Path, default=HERE.parents[1])
args = parser.parse_args()
root = args.source.resolve()
scenarios = ("normal", "disarmed", "unpublished", "frozen", "thruster_mutex",
             "authority_mutex", "authority_sliced", "authoritative_disarm", "scheduler_gap",
             "recover", "rollover", "kill_inhibit")
with tempfile.TemporaryDirectory(prefix="hengla-output-permission-") as directory:
    for backend in ("THRUSTER_PICO", "THRUSTER_RMT"):
        binary = Path(directory) / backend
        subprocess.run([
            "g++", "-std=c++17", "-O0", "-g", "-Wno-address-of-packed-member",
            "-DTHRUSTER_BACKEND=" + backend, "-I" + str(HERE / "shim"),
            "-I" + str(root / "include"), "-I" + str(root / "src"),
            "-I" + str(root / "shared"), "-I" + str(root / "lib/mavlink"),
            str(HERE / "output_task.cpp"), str(root / "src/control/mixer.cpp"),
            str(root / "src/control/allocator.cpp"), str(root / "src/control/thrust_trim.cpp"),
            "-o", str(binary)], check=True)
        for scenario in scenarios:
            subprocess.run([str(binary), scenario], check=True)
        if backend == "THRUSTER_RMT":
            subprocess.run([str(binary), "rmt_busy"], check=True)
        if backend == "THRUSTER_PICO":
            for scenario in scenarios:
                subprocess.run([str(binary), scenario, "rpm"], check=True)
            for scenario in ("torpedo7", "stats_only", "id_late", "id_missing", "id_reset"):
                subprocess.run([str(binary), scenario], check=True)
                subprocess.run([str(binary), scenario, "rpm"], check=True)
print("47 real-output-task schedules passed. All timings simulated. No hardware operated.")
