#!/usr/bin/env python3
"""Fast timing model of a turn, for choosing the stopping strategy.  SIMULATION fitted to hardware data, not a measurement.

Modelled: gyro 10 ms, telemetry 20 ms (+1.1 ms), FPGA loop 20 ms at an arbitrary phase, command 0.9 ms, ESP task 5 ms, M2 relay 100 ms.
Fitted: coasting so that the hardware displacement after the stop decision (E-20261225-03) is reproduced, for two friction laws, because
the data cannot tell them apart:  viscous (rate decays exponentially) and dry (rate falls linearly).
  python tools/stop_model.py            fit check + comparison of strategies"""
import math
import random
import sys
from concurrent.futures import ProcessPoolExecutor

# 2026-12-25, v11_motion_floor_cal2, left 90, duty 160: prediction ms, brake duty (None: not stated), yaw at decision, settled yaw (typed by the user)
HW = [(0, 0, 95.7, 141.2), (0, 35, 90.7, 135.7), (0, 35, 90.8, 136.6), (40, 0, 81.4, 129.9), (40, None, 83.5, 129.9), (80, None, 68.6, 111.5)]
KICK_MS = 140                           # both wheels must be driven before the cruise duty (relay of M2: 100 ms)
RATE = (300, 330)                       # range of W stated for these runs


class Plant:
    def __init__(self, law="viscous", wss=325.0, tau=0.07, coast=0.123, dead=60.0, rng=None, stick=100.0, lag=0, scatter=0.0, jump=0.0):
        self.law, self.wss, self.tau, self.coast, self.dead = law, wss, tau, coast, dead
        self.w = self.y = 0.0
        self.stick, self.lag, self.push = stick, lag, 0.0      # start from rest: a duty above 'stick' for 'lag' ms (friction, gear backlash)
        self.jump = jump                          # stick-slip: burst of rate at every start from rest, worth this angle
        self.scatter, self.rng, self.k = scatter, rng or random.Random(0), 1.0

    def step(self, u1, u2, dt):
        """u: duties 0..160 of the two wheels (same turning direction)."""
        u = sum(max(0.0, x - self.dead) for x in (u1, u2)) / 2
        target = self.k * self.wss * u / (160 - self.dead)
        if self.w < 0.5 and (self.stick or self.lag):
            self.push = self.push + 1000 * dt if max(u1, u2) > self.stick else 0.0
            if self.push <= self.lag:
                target = 0.0
            elif self.push - 1000 * dt <= self.lag:
                self.w += self.jump / self.coast
                self.k = 1 + self.rng.uniform(-self.scatter, self.scatter)       # every start is a little different
        if target > self.w:
            self.w += (target - self.w) * dt / self.tau
        elif self.law == "viscous":
            self.w += (target - self.w) * dt / self.coast
        else:                           # dry friction: constant deceleration, same angle from 315 deg/s as 'viscous'
            self.w = max(target, self.w - 315 / (2 * self.coast) * dt)
        self.y += self.w * dt


def turn(plant, angle, T, strat, rng, trace=None):
    """strat: dict(hold rate limit or None, low duty, accel compensation, fine timing). Returns (settled angle, decision yaw, rate, motor ms)."""
    dt = 0.001
    ph_loop, ph_tel, ph_esp, ph_imu = rng.randrange(20), rng.randrange(20), rng.randrange(5), rng.randrange(10)
    cmd, queue, imu, frames, latest, relay_at = 160, [], (0.0, 0.0), [], None, None
    out = (0, 0)
    prev, stop_at, stopped, dec, t_on, acc = None, None, False, None, None, 0.0
    cmd, cruise = 0, False
    for ms in range(4000):
        if ms % 10 == ph_imu:
            imu = (plant.y, plant.w)
        if ms % 20 == ph_tel:
            frames.append((ms + 2, imu))
        if frames and frames[0][0] <= ms:
            latest = (ms, frames.pop(0)[1])
        if stop_at is not None and ms >= stop_at and not stopped:
            queue.append((ms + 1, 0))
            stopped = True
        if ms % 20 == ph_loop and latest and stop_at is None and ms > 40:
            age = ms - latest[0]
            y, w = latest[1]
            if prev is not None and strat.get("acc"):
                acc = max(0.0, w - prev)            # gain of rate during one telemetry period
            prev = w
            we = w + acc * strat.get("acc", 0)
            Ti = T + (age if strat.get("fine") else 0)
            left = angle - y - we * Ti / 1000
            k = None
            if left <= 0:
                k = 0
            elif strat.get("fine") and we > 20 and left <= we * 0.020:
                k = math.ceil(left / we * 1000)
            if k is not None:
                stop_at, dec = ms + k, (y, w)
                if k == 0:
                    queue.append((ms + 1, 0))
                    stopped = True
            if stop_at is None or k:
                d = 160
                if strat.get("limit") and we > strat["limit"]:
                    d = strat["low"]
                if strat.get("cruise"):         # kick until the robot turns, then one constant lower duty; kick again if it nearly stops
                    cruise = (w > 100 and t_on is not None and ms - t_on > KICK_MS) or (cruise and w > 40)
                    d = strat["cruise"] if cruise else 160
                queue.append((ms + 1, d))
        if ms % 5 == ph_esp:
            while queue and queue[0][0] <= ms:
                cmd = queue.pop(0)[1]
            if cmd and relay_at is None:
                relay_at = t_on = ms
            if not cmd:
                relay_at = None
            out = (cmd, cmd if relay_at is not None and ms - relay_at >= 100 else 0)
        plant.step(*out, dt)
        if stopped and plant.w < 0.5 and not cmd:
            break
        if t_on is not None and ms - t_on > 2000 and cmd:
            return None
    return plant.y, dec[0], dec[1], stop_at - t_on


def stats(angle, T, strat, n=60, **kw):
    v = []
    for i in range(n):
        r = random.Random(i)
        res = turn(Plant(**kw), angle, T, strat, r)
        if res is None:
            return None
        v.append(res)
    e = [x[0] - angle for x in v]
    m = sum(e) / n
    return m, max(abs(x - m) for x in e), sum(x[2] for x in v) / n, sum(x[0] - x[1] for x in v) / n, max(x[3] for x in v)


def main():
    coast = float(sys.argv[1]) if len(sys.argv) > 1 else 0.123
    laws = ("viscous", "dry")
    print("fit: displacement after the decision, full speed, no fine timing")
    for p, b, d, y in HW:
        print(f"  hardware T={p:2d} D={d:5.1f} moved {y - d:5.1f} deg  -> equivalent time {1000 * (y - d) / RATE[1]:3.0f}-{1000 * (y - d) / RATE[0]:3.0f} ms")
    for law in laws:
        for a, T in ((90, 0), (90, 40), (90, 80), (45, 0)):
            s = stats(a, T, {}, law=law, coast=coast)
            print(f"  model {law:8s} L{a} T={T:2d}: settled {a + s[0]:6.1f} moved {s[3]:5.1f} rate at decision {s[2]:5.0f}")
    strategies = {"full speed": {}, "full+fine": dict(fine=1), "full+fine+acc0.5": dict(fine=1, acc=0.5), "full+fine+acc1": dict(fine=1, acc=1.0),
                  "bang-bang 150 deg/s": dict(limit=150, low=60, fine=1)}
    for c in (135, 120, 110):
        for k in (0, 1.0):
            strategies[f"cruise {c} acc{k}"] = dict(cruise=c, fine=1, acc=k)
    print("best common T for L90 and L45 (mean error / largest deviation from the mean); best single T per angle in brackets")
    with ProcessPoolExecutor(16) as ex:
        jobs = [(n, law, dead, ex.submit(best, st, law, coast, dead)) for n, st in strategies.items() for law in laws
                for dead in ((60,) if n.startswith("full") else (40, 80, 105))]
        for n, law, dead, j in jobs:
            print(f"  {n:20s} {law:8s} dead {dead:3d}: {j.result()}")


def best(st, law, coast, dead):
    tab = {}
    for T in range(60, 200, 10):
        q = [stats(a, T, st, n=20, law=law, coast=coast, dead=dead) for a in (90, 45)]
        if None not in q:
            tab[T] = q
    if not tab:
        return "always stopped by the 2 s limit"
    T = min(tab, key=lambda t: max(abs(x[0]) + x[1] for x in tab[t]))
    q = tab[T]
    one = [min(tab, key=lambda t: abs(tab[t][i][0])) for i in (0, 1)]
    return (f"T={T:3d}  L90 {q[0][0]:+5.1f}/{q[0][1]:4.1f} (W {q[0][2]:3.0f}, {q[0][4]:4d} ms)  L45 {q[1][0]:+5.1f}/{q[1][1]:4.1f} (W {q[1][2]:3.0f})"
            f"  [{one[0]}, {one[1]}]")


if __name__ == "__main__":
    main()
