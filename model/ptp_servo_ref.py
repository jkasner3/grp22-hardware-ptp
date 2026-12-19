"""Bit-accurate reference model of rtl/ptp_servo_core.sv.

Every intermediate value has the same width, rounding and saturation as the RTL,
so for the same inputs this model produces exactly the same offset, delay,
frequency and step outputs. tb/tb_ptp_servo_vectors.sv checks that claim against
the RTL with vectors written by model/gen_servo_vectors.py.

Units (same as docs/servo.md):
  timestamps   (seconds, nanoseconds), seconds 48-bit, nanoseconds 32-bit
  offset/delay signed ns, offset = slave - master
  kp, ki       signed Q16.16, scaled_ppm per ns of offset, per sample
  freq         scaled_ppm (ppm * 2^16), absolute, positive = run faster
  step         signed ns to add to the slave clock
"""
from dataclasses import dataclass

# linuxptp hardware-timestamping defaults (0.7 / 0.3 ppb per ns), as in the RTL registers
KP_DEFAULT = 3006493
KI_DEFAULT = 1288497
MAX_FREQ_DEFAULT = 13107200      # 200 ppm
FIRST_STEP_DEFAULT = 20000       # ns
STEP_THRESH_DEFAULT = 0          # ns, 0 = never step after lock

SCALED_PPM_PER_PPB = 65.536
SEC_MAX = (1 << 33) - 1
SEC_MIN = -(1 << 33)


def wrap(x, bits):
    """Two's-complement wrap of x to a signed value of the given width."""
    x &= (1 << bits) - 1
    return x - (1 << bits) if x >> (bits - 1) else x


def ppb_to_gain(ppb_per_ns):
    """Gain in ppb/ns -> Q16.16 scaled_ppm/ns register value (rounded)."""
    return round(ppb_per_ns * SCALED_PPM_PER_PPB * 65536)


def gain_to_ppb(reg):
    return wrap(reg, 32) / (SCALED_PPM_PER_PPB * 65536)


def _clamp(x, lim):
    return lim if x > lim else -lim if x < -lim else x


def _sat_sec(x):
    return SEC_MAX if x > SEC_MAX else SEC_MIN if x < SEC_MIN else x


def _sat32(x):
    return min(max(x, -(1 << 31)), (1 << 31) - 1)


def offset_delay(t1, t2, t3, t4):
    """Offset and delay exactly as the RTL computes them (floor of the halves).

    Each t is (seconds, nanoseconds). Seconds differences saturate at +/-2^33.
    """
    (s1, n1), (s2, n2), (s3, n3), (s4, n4) = t1, t2, t3, t4
    for s, n in (t1, t2, t3, t4):
        if not (0 <= s < 1 << 48 and 0 <= n < 1 << 32):
            raise ValueError("timestamp fields out of range")
    d21 = _sat_sec(s2 - s1) * 1_000_000_000 + (n2 - n1)
    d43 = _sat_sec(s4 - s3) * 1_000_000_000 + (n4 - n3)
    return (d21 - d43) >> 1, (d21 + d43) >> 1


@dataclass
class Result:
    offset: int
    delay: int
    locked: bool
    neg_delay: bool
    last_was_step: bool
    freq_valid: bool          # a new frequency was sent this sample
    freq: int                 # held value of freq_scaled_ppm
    step_valid: bool          # a step was sent this sample
    step: int                 # held value of step_ns
    sample_count: int


class ServoCore:
    """State and behavior of ptp_servo_core. Config fields mirror the RTL ports."""

    def __init__(self, kp=KP_DEFAULT, ki=KI_DEFAULT, max_freq=MAX_FREQ_DEFAULT,
                 first_step=FIRST_STEP_DEFAULT, step_thresh=STEP_THRESH_DEFAULT,
                 enabled=True):
        self.kp, self.ki = kp, ki
        self.max_freq, self.first_step, self.step_thresh = max_freq, first_step, step_thresh
        self.enabled = enabled
        self.iacc = 0
        self.locked = False
        self.freq = 0
        self.step = 0
        self.sample_count = 0
        self.last_was_step = False

    def reset(self):
        """servo_reset pulse: unlock and clear the integrator."""
        self.locked = False
        self.iacc = 0

    def sample(self, t1, t2, t3, t4):
        off, dly = offset_delay(t1, t2, t3, t4)
        kp, ki = wrap(self.kp, 32), wrap(self.ki, 32)
        max_freq = self.max_freq & 0xFFFFFFFF
        first_step = self.first_step & 0xFFFFFFFF
        step_thresh = self.step_thresh & 0xFFFFFFFF
        abs_off = abs(off)
        freq_valid = step_valid = False

        if not self.enabled:
            self.last_was_step = False
        elif ((not self.locked and first_step and abs_off > first_step) or
              (self.locked and step_thresh and abs_off > step_thresh)):
            step_valid = True
            self.step = wrap(-off, 64)
            # integrator kept across a step (it is 0 before the first lock)
            self.locked = True
            self.last_was_step = True
        else:
            self.locked = True
            off32 = _sat32(off)
            pterm = kp * off32
            self.iacc = _clamp(self.iacc + ki * off32, max_freq << 16)
            adj = _clamp(-((pterm + self.iacc) >> 16), max_freq)
            self.freq = wrap(adj, 32)
            freq_valid = True
            self.last_was_step = False

        self.sample_count = (self.sample_count + 1) & 0xFFFFFFFF
        return Result(off, dly, self.locked, dly < 0, self.last_was_step,
                      freq_valid, self.freq, step_valid, self.step, self.sample_count)
