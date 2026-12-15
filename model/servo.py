"""Two-step E2E reference. Positive offset means the FPGA clock leads."""
from fractions import Fraction


def estimate(t1, t2, t3, t4, forward_correction=0, reverse_correction=0):
    """Integer timestamps in ns. Corrections in signed wire units (2^-16 ns).

    Forward correction sums Sync and Follow_Up. Reverse uses Delay_Resp
    for a locally generated Delay_Req with zero correction.
    """
    forward = t2 - t1 - Fraction(forward_correction, 65536)
    reverse = t4 - t3 - Fraction(reverse_correction, 65536)
    return (forward - reverse) / 2, (forward + reverse) / 2


class Servo:
    def __init__(self, kp, ki, limit_ppb):
        if kp < 0 or ki < 0 or limit_ppb <= 0:
            raise ValueError("expected nonnegative gains and positive adjustment limit")
        self.kp = kp
        self.ki = ki
        self.limit = limit_ppb
        self.integral = 0.0

    def update(self, offset_ns, elapsed_s):
        """Return signed frequency adjustment in ppb; positive runs faster."""
        if elapsed_s <= 0:
            raise ValueError("elapsed time must be positive")
        error = -float(offset_ns)
        candidate = self.integral + self.ki * error * elapsed_s
        output = self.kp * error + candidate
        if abs(output) <= self.limit or output * error < 0:
            self.integral = candidate
        return max(-self.limit, min(self.limit, output))
