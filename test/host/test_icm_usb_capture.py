#!/usr/bin/env python3
"""Check the collector against serialized MAVLink 2 frames."""

import io
from pathlib import Path
import struct
import sys
import unittest

from pymavlink.dialects.v20 import ardupilotmega as mav

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from icm_usb_capture import Capture

MAGIC = b"SROTICM2"
LOG_HEADER = MAGIC + b"\x28\x00"


def record(stamp, kind):
    return struct.pack("<QIB27x", stamp, 1, kind)


class CaptureTests(unittest.TestCase):
    def setUp(self):
        self.output = io.BytesIO()
        self.capture = Capture(self.output, disarmed=True)
        self.sender = mav.MAVLink(None, srcSystem=1, srcComponent=1)
        self.decoder = mav.MAVLink(None)

    def accept(self, message):
        packet = message.pack(self.sender)
        self.assertIsNone(self.decoder.parse_char(packet[:6]))
        self.capture.accept(self.decoder.parse_char(packet[6:]))

    def tunnel(self, records, length=None, payload_type=0, magic=MAGIC):
        payload = magic + records
        return mav.MAVLink_tunnel_message(
            0, 0, payload_type, len(payload) if length is None else length,
            payload.ljust(128, b"\0"),
        )

    def test_trailing_zero_trimming_and_mixed_rates(self):
        batch = record(4000, 2) + record(2000, 1) + record(3000, 3)
        self.accept(self.tunnel(batch))
        self.accept(self.tunnel(record(5000, 1)))
        self.assertEqual(self.output.getvalue(), LOG_HEADER + batch + record(5000, 1))
        self.assertEqual(dict(self.capture.counts), {1: 2, 2: 1, 3: 1})

    def test_other_source_and_payload_type(self):
        self.sender.srcSystem = 42
        self.accept(self.tunnel(record(5000, 1)))
        self.sender.srcSystem = 1
        self.accept(self.tunnel(record(5100, 1), payload_type=1))
        self.accept(mav.MAVLink_tunnel_message(0, 0, 0, 48, bytes(128)))
        self.assertEqual(self.output.getvalue(), b"")

    def test_notch_formats_and_mid_capture_format_changes(self):
        pair = record(5000, 4)
        for version in (b"SROTICM3", b"SROTICM4"):
            with self.subTest(version=version):
                self.setUp()
                self.accept(self.tunnel(pair, magic=version))
                self.assertEqual(self.output.getvalue(), version + b"\x28\x00" + pair)
                with self.assertRaisesRegex(ValueError, "format changed"):
                    self.accept(self.tunnel(record(6000, 1)))

    def test_malformed_length_or_kind(self):
        with self.assertRaisesRegex(ValueError, "packet length"):
            self.accept(self.tunnel(record(4200, 1), length=49))
        with self.assertRaisesRegex(ValueError, "record type"):
            self.accept(self.tunnel(record(4200, 4)))
        self.assertEqual(self.output.getvalue(), b"")

    def test_refuses_a_restart_and_an_armed_heartbeat(self):
        self.accept(self.tunnel(record(4200, 1)))
        with self.assertRaisesRegex(ValueError, "clock restarted"):
            self.accept(self.tunnel(record(200, 1)))
        with self.assertRaisesRegex(ValueError, "armed heartbeat"):
            self.accept(mav.MAVLink_heartbeat_message(
                12, 3, mav.MAV_MODE_FLAG_SAFETY_ARMED, 0, 4, 3,
            ))


if __name__ == "__main__":
    unittest.main()
