#!/usr/bin/env python3
"""Passively capture SROT ICM records over direct 1 Mbaud USB MAVLink."""

import argparse
from collections import Counter
import math
from pathlib import Path
import struct
import time

VERSIONS = {b"SROTICM2": 3, b"SROTICM3": 4, b"SROTICM4": 4}
RECORD_BYTES = 40
SIGNATURE_BYTES = 8
SOURCE = (1, 1)
RECORD_NAMES = {1: "gyro", 2: "rpm", 3: "control", 4: "filter"}


def tunnel_records(message):
    """Return whole log records from a matching MAVLink TUNNEL frame."""
    if (message.get_type() != "TUNNEL" or
            (message.get_srcSystem(), message.get_srcComponent()) != SOURCE or
            message.payload_type != 0):
        return None
    payload = bytes(message.payload)
    signature = payload[:SIGNATURE_BYTES]
    if signature not in VERSIONS:
        return None
    end = message.payload_length
    size = end - SIGNATURE_BYTES
    if end > len(payload) or size not in (RECORD_BYTES, 2 * RECORD_BYTES, 3 * RECORD_BYTES):
        raise ValueError(f"Invalid SROT ICM packet length {end}")
    return signature, payload[SIGNATURE_BYTES:end]


class Capture:
    def __init__(self, output, disarmed=False):
        self.output = output
        self.disarmed = disarmed
        self.counts = Counter()
        self.last_stamp = {}
        self.heartbeats = 0
        self.bad_frames = 0
        self.signature = None

    def accept(self, message):
        kind = message.get_type()
        if kind == "BAD_DATA":
            self.bad_frames += 1
            return
        if (message.get_srcSystem(), message.get_srcComponent()) != SOURCE:
            return
        if kind == "HEARTBEAT":
            self.heartbeats += 1
            if self.disarmed and message.base_mode & 128:
                raise ValueError("SROT reported an armed heartbeat during disarmed capture")
        packet = tunnel_records(message)
        if packet is None:
            return
        signature, records = packet
        if self.signature is not None and signature != self.signature:
            raise ValueError("SROT ICM format changed during the capture")
        for offset in range(0, len(records), RECORD_BYTES):
            stamp, _, record_kind = struct.unpack_from("<QIB", records, offset)
            if not 1 <= record_kind <= VERSIONS[signature]:
                raise ValueError(f"Unknown SROT ICM record type {record_kind}")
            if stamp <= self.last_stamp.get(record_kind, 0):
                raise ValueError(f"{RECORD_NAMES[record_kind]} clock restarted or records arrived out of order")
            self.last_stamp[record_kind] = stamp
            self.counts[record_kind] += 1
        if self.signature is None:
            self.signature = signature
            self.output.write(struct.pack("<8sH", signature, RECORD_BYTES))
        self.output.write(records)

    def summary(self):
        return (", ".join(f"{self.counts[kind]} {name}" for kind, name in RECORD_NAMES.items())
                + f", {self.heartbeats} heartbeats, {self.bad_frames} undecodable frames")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="SROT USB serial port, e.g. COM9")
    parser.add_argument("output", type=Path, help="new .bin file for icm_vibration.py")
    parser.add_argument("--seconds", type=float, default=60)
    parser.add_argument("--disarmed", action="store_true", help="fail if SROT reports arming")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("--seconds must be finite and positive")

    import serial
    from pymavlink.dialects.v20 import ardupilotmega as mav

    serial_port = serial.Serial(baudrate=1_000_000, timeout=0.1)
    serial_port.port, serial_port.dtr, serial_port.rts = args.port, False, False
    decoder = mav.MAVLink(None)
    decoder.robust_parsing = True
    try:
        with serial_port, args.output.open("xb") as output:
            capture = Capture(output, args.disarmed)
            deadline = time.monotonic() + args.seconds
            while time.monotonic() < deadline:
                chunk = serial_port.read(max(1, min(serial_port.in_waiting, 4096)))
                for message in decoder.parse_buffer(chunk) or ():
                    capture.accept(message)
            print(capture.summary())
            if capture.heartbeats == 0 or capture.counts[1] < 2:
                raise ValueError("Expected an ICM USB firmware heartbeat and at least two gyro records")
    except (OSError, ValueError) as exc:
        parser.exit(1, f"{exc}\n")


if __name__ == "__main__":
    main()
