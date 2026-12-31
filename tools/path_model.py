#!/usr/bin/env python3
"""Two-wheel plant for path programs (straight legs and turns).  SIMULATION, not a measurement.

Each wheel is the fitted model of tools/stop_model.py (coasting fitted to the floor runs of 2026-12-25), so a turn behaves as before.
Taken from the user's overhead videos of 2026-12-26 (X76): cruise rate about 180 deg/s, wheel about 75-90 mm from the rotation axis.
ASSUMED: difference between the wheels, scatter of every start, disturbance of the heading. No straight run on the floor exists yet."""
import math
import os
import random
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from stop_model import Plant  # noqa: E402


class Wheels:
    """right / left: factor on the speed of each wheel.  bump: standard deviation of a slow heading disturbance (deg/s).
    fail = (wheel, from, until, ms, factor): wheel 0 right / 1 left keeps only this factor of its speed for ms after each switch-on, from the
    n-th to the last switch-on given (1 = first; every relay lead time, pulse and coarse turn counts)."""

    def __init__(self, right=1.0, left=1.0, half_track=0.08, bump=0.0, seed=1, lag_left=None, fail=None, **plant):
        rng = random.Random(seed)
        self.half, self.bump, self.rng = half_track, bump, random.Random(seed + 1)
        self.gain = (right, left)
        self.wheel = [Plant(rng=rng, **plant), Plant(rng=rng, **{**plant, **({} if lag_left is None else {"lag": lag_left})})]
        self.sign = [1, 1]
        self.x = self.y = self.yaw = 0.0                  # axle centre in m, x to the right, y forward at the start; yaw in deg, CCW positive
        self.w = self.noise = self.v = 0.0
        self.fail, self.starts, self.on_ms = fail, 0, 0.0

    def step(self, m1, m2, dt):
        """m1 right, m2 left: duties -160..160, positive = forward (spec/robot_link.json)."""
        rate, gain = [], list(self.gain)
        if self.fail:
            which, first, last, ms, factor = self.fail
            full = abs((m1, m2)[which]) > 1               # duty 1 (relay lead time) gives no torque
            self.starts += full and self.on_ms == 0
            self.on_ms = self.on_ms + 1000 * dt if full else 0.0
            if full and first <= self.starts <= last and self.on_ms <= ms:
                gain[which] *= factor
        for i, m in enumerate((m1, m2)):
            p = self.wheel[i]
            if m and (m > 0) != (self.sign[i] > 0):
                self.sign[i] = 1 if m > 0 else -1
                p.w = 0.0                                 # the program reverses only after a standstill (checked by rate_at_reversal)
            p.step(abs(m), abs(m), dt)
            rate.append(self.sign[i] * p.w * gain[i])
        self.v = math.radians(rate[0] + rate[1]) / 2 * self.half
        moving = max(abs(r) for r in rate) > 20
        self.noise += -self.noise * dt / 0.15 + self.bump * math.sqrt(2 * dt / 0.15) * self.rng.gauss(0, 1) if moving else -self.noise * dt / 0.02
        self.w = (rate[0] - rate[1]) / 2 + self.noise
        a = math.radians(self.yaw + self.w * dt / 2)
        self.x -= self.v * math.sin(a) * dt
        self.y += self.v * math.cos(a) * dt
        self.yaw += self.w * dt
