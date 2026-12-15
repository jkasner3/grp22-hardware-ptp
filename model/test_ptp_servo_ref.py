"""Unit tests for the bit-accurate servo model.

    python -m unittest discover -s model -p "test_*.py"

The RTL-vs-model equivalence itself is checked in xsim by tb/tb_ptp_servo_vectors.sv;
these tests pin the model to the hand-computed answers in tb_ptp_servo_core.sv and
make sure the committed vector file matches the generator.
"""
import random
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gen_servo_vectors                                   # noqa: E402
from clock_loop import Loop                                # noqa: E402
from ptp_servo_ref import (KI_DEFAULT, KP_DEFAULT, ServoCore, gain_to_ppb,  # noqa: E402
                           offset_delay, ppb_to_gain, wrap)


class Math(unittest.TestCase):
    def test_directed_vectors_from_core_tb(self):
        cases = [
            (((100, 0), (100, 1500), (100, 5000), (100, 5600)), 450, 1050),
            (((100, 0), (100, 200), (100, 5000), (100, 6800)), -800, 1000),
            (((99, 999_999_900), (100, 100), (100, 1000), (100, 1200)), 0, 200),
            (((1_700_000_000, 10), (1_700_000_001, 10), (1_700_000_001, 50),
              (1_700_000_000, 50)), 1_000_000_000, 0),
            (((1_700_000_000, 0), (0, 1000), (0, 2000), (1_700_000_000, 3000)),
             -1_700_000_000_000_000_000, 1000),
            (((100, 1000), (100, 900), (100, 2000), (100, 1900)), 0, -100),
        ]
        for ts, off, dly in cases:
            self.assertEqual(offset_delay(*ts), (off, dly), ts)

    def test_odd_sums_floor_like_the_rtl(self):
        # d21 - d43 = -3 -> RTL takes bits [64:1] of the 65-bit sum, i.e. floor(-1.5) = -2
        self.assertEqual(offset_delay((0, 0), (0, 0), (0, 0), (0, 3))[0], -2)

    def test_seconds_difference_saturates(self):
        off, _ = offset_delay((0, 0), ((1 << 48) - 1, 0), (0, 0), (0, 0))
        self.assertEqual(off, ((2**33 - 1) * 10**9) >> 1)

    def test_register_defaults_are_linuxptp_gains(self):
        self.assertAlmostEqual(gain_to_ppb(KP_DEFAULT), 0.7, places=5)
        self.assertAlmostEqual(gain_to_ppb(KI_DEFAULT), 0.3, places=5)
        self.assertEqual(ppb_to_gain(0.7), 3006477)
        self.assertEqual(wrap(0xFFFFFFFF, 32), -1)


class Servo(unittest.TestCase):
    def test_disabled_measures_only(self):
        s = ServoCore(enabled=False)
        r = s.sample((100, 0), (100, 1500), (100, 5000), (100, 5600))
        self.assertFalse(r.freq_valid or r.step_valid or r.locked)
        self.assertEqual(r.sample_count, 1)

    def test_first_sample_steps_then_pi(self):
        s = ServoCore()
        r = s.sample((1000, 0), (1000, 100_500), (1000, 200_000), (1000, 100_500))
        self.assertTrue(r.step_valid and r.locked and r.last_was_step)
        self.assertEqual(r.step, -r.offset)
        r = s.sample((1001, 0), (1001, 600), (1001, 2000), (1001, 2400))
        self.assertTrue(r.freq_valid and not r.step_valid)

    def test_frequency_saturates(self):
        s = ServoCore(max_freq=655_360, first_step=0)
        for _ in range(10):     # slave 5 us ahead: integrator runs to +limit, output to -limit
            r = s.sample((10, 0), (10, 5000), (10, 10_000), (10, 5000))
        self.assertEqual(r.freq, -655_360)
        self.assertEqual(s.iacc, 655_360 << 16)

    def test_reset_clears_lock_and_integrator(self):
        s = ServoCore(first_step=0)
        s.sample((10, 0), (10, 900), (10, 2000), (10, 2400))
        s.reset()
        self.assertFalse(s.locked)
        self.assertEqual(s.iacc, 0)


class ClosedLoop(unittest.TestCase):
    def test_converges_like_core_tb_test2(self):
        loop = Loop(ServoCore(), 50_000, s_rel0=5_000, rng=random.Random(1))
        offs = [loop.step()[0] for _ in range(120)]
        self.assertEqual(loop.steps, 0)
        self.assertLess(max(abs(o) for o in offs[60:]), 25.0)

    def test_epoch_zero_slave_steps_once(self):
        loop = Loop(ServoCore(), -30_000, s_base=0, rng=random.Random(2))
        offs = [loop.step()[0] for _ in range(120)]
        self.assertEqual(loop.steps, 1)
        self.assertLess(max(abs(o) for o in offs[60:]), 25.0)


class Vectors(unittest.TestCase):
    def test_committed_vector_file_is_current(self):
        self.assertEqual(gen_servo_vectors.OUT.read_text(), gen_servo_vectors.build(),
                         "rerun python model/gen_servo_vectors.py")


if __name__ == "__main__":
    unittest.main()
