"""Exercise the mount verifier with serialized MAVLink 2 telemetry."""

import io
from pathlib import Path
import sys
import unittest

from pymavlink.dialects.v20 import ardupilotmega as mav

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from icm_mount_verify import AXIS, Evidence, replay


def recording(axis, fault=None):
    buffer = io.BytesIO()
    encoder = mav.MAVLink(buffer, srcSystem=1, srcComponent=1)
    for elapsed in range(0, 3100, 100):
        stamp = (0xfffffb00 + elapsed) & 0xffffffff
        if elapsed % 1000 == 0:
            flags = mav.MAV_MODE_FLAG_SAFETY_ARMED if fault == "armed" and elapsed == 2000 else 0
            encoder.heartbeat_send(12, 3, flags, 19, 4)
        if elapsed % 500 == 0 and fault != "legacy":
            encoder.named_value_float_send(stamp, b"ICM_CTRL", 1)
            encoder.named_value_float_send(stamp, b"ICM_REF", 1)
            encoder.named_value_float_send(stamp, b"ICM_CTL_LO", int(fault == "loss" and elapsed >= 1500))

        rate = .42 if 500 <= elapsed <= 1000 else -.40 if 1500 <= elapsed <= 2000 else 0
        if fault == "negative_first":
            rate = -rate
        bno = [0., 0., 0.]
        bno[AXIS[axis]] = rate
        icm = [value * .97 for value in bno]
        if fault == "swapped":
            icm = icm[1:] + icm[:1]
        elif fault == "reversed":
            icm = [-value for value in icm]
        elif fault == "gain":
            icm = [value * 2 for value in icm]
        elif fault == "rest" and elapsed == 2500:
            icm[AXIS[axis]] = .15
        if fault != "missing" or elapsed != 800:
            encoder.attitude_send(stamp, 0, 0, 0, *icm)
        encoder.scaled_imu2_send(stamp, 0, 0, 0, *(round(value * 1000) for value in bno), 0, 0, 0)
    buffer.seek(0)
    return buffer


def verify(axis, fault=None):
    evidence = Evidence()
    replay(recording(axis, fault), evidence, mav.MAVLink(None))
    return evidence.report(axis)


class VerifyTests(unittest.TestCase):
    def test_same_snapshot_gyro_pairs_for_all_three_axes_and_clock_wrap(self):
        for axis in AXIS:
            with self.subTest(axis=axis):
                result = verify(axis)
                self.assertEqual(result["result"], "pass")
                self.assertEqual(result["positive_pairs"], 6)
                self.assertEqual(result["negative_pairs"], 6)
                self.assertAlmostEqual(result["max_rate_difference_rad_s"], .0126)

    def test_axis_sign_scale_and_order(self):
        for fault, reason in (("swapped", "opposite signs"), ("reversed", "opposite signs"),
                              ("gain", "disagree"), ("negative_first", "direction first"),
                              ("rest", "near rest")):
            with self.subTest(fault=fault), self.assertRaisesRegex(ValueError, reason):
                verify("pitch", fault)

    def test_refuses_armed_legacy_unpaired_and_readiness_loss(self):
        for fault, reason in (("armed", "reported armed"), ("legacy", "reference are ready"),
                              ("missing", "Missing ICM"), ("loss", "readiness changed")):
            with self.subTest(fault=fault), self.assertRaisesRegex(ValueError, reason):
                verify("yaw", fault)


if __name__ == "__main__":
    unittest.main()
