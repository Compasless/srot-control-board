#!/usr/bin/env python3
"""Exercise actual calibration snapshot, output publication and mixer source."""
from pathlib import Path
import argparse
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--source", type=Path, default=HERE.parents[1])
args = parser.parse_args()
root = args.source.resolve()
text = (root / "src/tasks/task_control_loop.cpp").read_text()
snapshot = text[text.index("static bool companionOwnsAutoMove("):text.index("// Mode → body-axis demands")]
commands = (root / "src/comms/mav_commands.cpp").read_text()
source = commands[commands.index('bool companionConfigured() {'):commands.index('bool companionSeen() {')]
source += commands[commands.index('bool companionSource('):commands.index('static uint32_t s_received_ms')]
snapshot = "namespace mav_commands {\n" + source + "}\n" + snapshot
begin = text.index("        // --- Publish thruster demand")
end = text.index("        {\n            StateLock lk(g_state.mtx_control", begin)
publication = text[begin:end]
with tempfile.TemporaryDirectory(prefix="hengla-direction-snapshot-") as directory:
    temporary = Path(directory)
    (temporary / "loop_input_snapshot.inc").write_text(snapshot)
    (temporary / "loop_publish_output.inc").write_text(publication)
    binary = temporary / "test"
    subprocess.run([
        "g++", "-std=c++17", "-O0", "-Wno-address-of-packed-member",
        "-I" + str(temporary), "-I" + str(HERE / "shim"),
        "-I" + str(root / "include"), "-I" + str(root / "src"),
        "-I" + str(root / "shared"), "-I" + str(root / "lib/mavlink"),
        str(HERE / "calibration_snapshot.cpp"), str(root / "src/control/allocator.cpp"),
        str(root / "src/control/mixer.cpp"), str(root / "src/control/thrust_trim.cpp"),
        "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
