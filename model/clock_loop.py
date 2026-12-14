"""Closed-loop PTP plant: a master clock, a drifting slave clock and the servo.

This is a Python port of the behavioral clock model in tb/tb_ptp_servo_core.sv
(independent epochs, 500 ns path delay, Delay_Req 1 ms after Sync, correction
applied 2 ms after Sync, timestamps truncated to whole ns plus uniform jitter),
plus optional oscillator wander (random-walk frequency) that the TB does not model.
"""
import math
import random

GAP_NS = 1.0e6      # Delay_Req sent 1 ms after Sync
APPLY_NS = 2.0e6    # servo output reaches the clock 2 ms after Sync


class Loop:
    def __init__(self, servo, drift_ppb, *, m_base=1_700_000_000, s_base=1_700_000_000,
                 s_rel0=0.0, path_ns=500.0, jitter_ns=4, sync_ns=1.0e9,
                 wander_ppb=0.0, rng=None):
        self.servo = servo
        self.drift = drift_ppb          # slave oscillator error, ppb
        self.adj = 0.0                  # servo correction currently applied, ppb
        self.m_base, self.s_base = m_base, s_base
        self.s_rel, self.s_tt = s_rel0, 0.0   # slave rel time valid at true time s_tt
        self.path, self.jitter, self.sync = path_ns, jitter_ns, sync_ns
        self.wander = wander_ppb
        self.rng = rng or random.Random(0)
        self.next_sync = 0.0
        self.steps = 0

    def _slave_rel(self, t):
        return self.s_rel + (t - self.s_tt) * (1.0 + (self.drift + self.adj) * 1e-9)

    def _advance(self, t):
        self.s_rel, self.s_tt = self._slave_rel(t), t

    def _jit(self):
        return self.rng.randint(-self.jitter, self.jitter) if self.jitter else 0

    @staticmethod
    def _ts(base, rel):
        fl = math.floor(rel / 1e9)
        sec, ns = base + fl, math.floor(rel - fl * 1e9)
        if ns >= 1_000_000_000:
            ns, sec = ns - 1_000_000_000, sec + 1
        if ns < 0:
            ns, sec = ns + 1_000_000_000, sec - 1
        return sec, ns

    def true_offset(self, t):
        return (self.s_base - self.m_base) * 1e9 + (self._slave_rel(t) - t)

    def step(self):
        """One Sync/Delay_Req exchange. Returns (true offset at Sync, timestamps, servo Result)."""
        tau = self.next_sync
        true_off = self.true_offset(tau)
        ts = (self._ts(self.m_base, tau + self._jit()),
              self._ts(self.s_base, self._slave_rel(tau + self.path) + self._jit()),
              self._ts(self.s_base, self._slave_rel(tau + GAP_NS) + self._jit()),
              self._ts(self.m_base, tau + GAP_NS + self.path + self._jit()))
        r = self.servo.sample(*ts)
        self._advance(tau + APPLY_NS)
        if r.step_valid:
            self.steps += 1
            q = int(r.step / 1_000_000_000)          # truncate toward zero, as the TB does
            self.s_base += q
            self.s_rel += r.step - q * 1_000_000_000
        if r.freq_valid:
            self.adj = r.freq / 65.536
        if self.wander:
            self.drift += self.rng.gauss(0.0, self.wander)
        self.next_sync = tau + self.sync
        return true_off, ts, r
