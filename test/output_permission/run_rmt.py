#!/usr/bin/env python3
"""Compile the actual RMT driver with modeled SDK failures; no hardware I/O."""
from pathlib import Path
import argparse
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--source", type=Path, default=HERE.parents[1])
root = parser.parse_args().source.resolve()
with tempfile.TemporaryDirectory(prefix="hengla-rmt-admission-") as directory:
    binary = Path(directory) / "test"
    subprocess.run([
        "g++", "-std=c++17", "-O0", "-I" + str(HERE / "shim"),
        "-I" + str(root / "include"), "-I" + str(root / "src"),
        str(HERE / "rmt_admission.cpp"), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
