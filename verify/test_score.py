import socket
import struct
import unittest

from master import hardware_ns
from score import score


class Verification(unittest.TestCase):
    def run_case(self, offset, forward=20, reverse=20, mode="bound"):
        t1 = 1_800_000_000_000_000_000
        t2 = t1 + forward + offset
        t3 = t2 + 500
        t4 = t3 - offset + reverse
        return score({"k": [t1, t4]}, {"k": [t2, t3, 1, 1]}, 1, 30, 0, mode)

    def test_known_offsets(self):
        for offset in (-8, 0, 8):
            report = self.run_case(offset)
            self.assertEqual(report["result"], "PASS")
            self.assertEqual(report["mean_signed_offset_ns"], offset)
        self.assertEqual(self.run_case(-90)["result"], "FAIL")

    def test_asymmetry(self):
        self.assertEqual(self.run_case(40, 10, 90, "symmetric")["peak_abs_offset_ns"], 0)
        self.assertEqual(self.run_case(40, 10, 90)["worst_bound_ns"], 50)

    def test_incomplete_and_steps(self):
        for board in ({}, {"k": [11, 12, 1, 2]}, {"k": [19, 40, 1, 1]}):
            with self.assertRaises(ValueError):
                score({"k": [10, 20]}, board, 1, 100, 0, "bound")

    def test_hardware_only(self):
        def controls(*values):
            return [(socket.SOL_SOCKET, 37, struct.pack("=6q", *values))]
        self.assertIsNone(hardware_ns(controls(5, 100, 0, 0, 0, 0)))
        self.assertEqual(hardware_ns(controls(0, 0, 0, 0, 5, 100)), 5_000_000_100)


if __name__ == "__main__":
    unittest.main()
