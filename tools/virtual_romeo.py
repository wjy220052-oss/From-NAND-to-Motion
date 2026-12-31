#!/usr/bin/env python3
"""Virtual Romeo robot for closed-loop simulation.  ALL OUTPUT IS SIMULATED.

Two parts:
 1. The REAL firmware decision logic: firmware/romeo_bridge/main/bridge_core.c,
    compiled to build/firmware/bridge_core.dll and called through ctypes
    (protocol parsing, calibration, yaw integration, arming, safety, outputs).
 2. A deliberately simple plant model replacing motors + chassis + BMI160:
       u      = (sign1*M1 + sign2*M2) / 2           (CCW drive component)
       w_cmd  = gain * (|u| - deadband) * sign(u)    (deg/s; 0 inside deadband)
       w     -> first-order lag towards w_cmd (tau), also when coasting to 0
       raw_gz = (w * imu_sign) * 65.6 + bias + noise  (B004 scale; bias from B004)
    Parameters are guesses for exercising the software, NOT measured robot data.
"""
import ctypes
import math
import os
import random

import ftnm_spec as S

DLL = os.path.join(S.ROOT, "build", "firmware", "bridge_core.dll")


class Cfg(ctypes.Structure):
    _fields_ = [("lease_ms", ctypes.c_int32), ("imu_stale_ms", ctypes.c_int32),
                ("max_motion_ms", ctypes.c_int32), ("duty_max", ctypes.c_int16),
                ("yaw_sign", ctypes.c_int8), ("gyro_lsb_per_dps", ctypes.c_float),
                ("cal_samples", ctypes.c_int32), ("cal_max_mean_dps", ctypes.c_float),
                ("cal_max_sd_dps", ctypes.c_float), ("dir_pause_ms", ctypes.c_int32),
                ("relay_settle_ms", ctypes.c_int32), ("auth_hold_ms", ctypes.c_int32),
                ("auth_valid_ms", ctypes.c_int32), ("motion_rest_ms", ctypes.c_int32),
                ("arm_session_ms", ctypes.c_int32)]


_LIB = None


def load_core():
    """Load the firmware core once per process (each VirtualRomeo has its own state buffer)."""
    global _LIB
    if _LIB is not None:
        return _LIB
    if not os.path.exists(DLL):
        raise FileNotFoundError(f"{DLL} missing - run: python firmware/romeo_bridge/test/run_host_tests.py")
    # load a private copy: Windows locks a loaded DLL, which would block rebuilds
    import shutil
    import tempfile
    tmp = os.path.join(tempfile.gettempdir(), f"ftnm_bridge_core_{os.getpid()}.dll")
    shutil.copy(DLL, tmp)
    lib = ctypes.CDLL(tmp)
    i64, p = ctypes.c_int64, ctypes.c_void_p
    sig = {
        "bridge_sizeof": ([], ctypes.c_int), "bridge_default_cfg": ([ctypes.POINTER(Cfg)], None),
        "bridge_init": ([p, ctypes.POINTER(Cfg), i64], None),
        "bridge_rx_byte": ([p, ctypes.c_uint8, i64], None),
        "bridge_imu_sample": ([p, ctypes.c_int16, ctypes.c_bool, i64], None),
        "bridge_button": ([p, ctypes.c_bool, i64], None), "bridge_tick": ([p, i64], None),
        "bridge_motor_error": ([p], None),
        "bridge_outputs": ([p, ctypes.POINTER(ctypes.c_int16), ctypes.POINTER(ctypes.c_int16),
                            ctypes.POINTER(ctypes.c_bool)], None),
        "bridge_telemetry": ([p, ctypes.c_char_p], None), "bridge_flags": ([p], ctypes.c_uint8),
        "bridge_yaw_0p1": ([p], ctypes.c_int16), "bridge_fault": ([p], ctypes.c_uint8),
    }
    for name, (args, res) in sig.items():
        f = getattr(lib, name)
        f.argtypes, f.restype = args, res
    _LIB = lib
    return lib


class VirtualRomeo:
    def __init__(self, seed=1, gain=0.9, deadband=40, tau=0.12, imu_sign=1, bias_dps=0.385,
                 noise_dps=0.08, yaw_sign_cfg=1, coast_tau=None, hand_rate_dps=0.0, hand_start_s=None, hand_stop_s=None, fit=None, wheels=None):
        self.lib = load_core()
        self.fit = self.wheels = None
        if wheels is not None:               # two wheels with position (tools/path_model.py)
            from path_model import Wheels
            self.wheels = Wheels(**{"seed": seed, **wheels})
        if fit is not None:                  # plant of tools/stop_model.py, fitted to the floor runs of 2026-12-25 (keywords of Plant)
            from stop_model import Plant
            self.fit, self.fit_sign = Plant(**fit), 1
        self.buf = ctypes.create_string_buffer(self.lib.bridge_sizeof())
        self.cfg = Cfg()
        self.lib.bridge_default_cfg(ctypes.byref(self.cfg))
        self.cfg.yaw_sign = yaw_sign_cfg
        self.lib.bridge_init(self.buf, ctypes.byref(self.cfg), 0)
        self.rng = random.Random(seed)
        self.gain, self.deadband, self.tau = gain, deadband, tau
        self.coast_tau = coast_tau or tau    # decay with PWM 0 (DRV8220 autosleep: outputs off, motors freewheel)
        self.imu_sign, self.bias, self.noise = imu_sign, bias_dps, noise_dps
        self.w = 0.0          # true yaw rate, deg/s
        self.yaw_true = 0.0   # true chassis angle, deg (ground truth of the SIMULATION)
        self.imu_ok = True
        self.t_s = 0.0
        # external "hand" rotation (observation-mode tests: robot turned by hand, motors off)
        self.hand_rate, self.hand_start, self.hand_stop = hand_rate_dps, hand_start_s, hand_stop_s
        self.t_us = 0

    # firmware inputs
    def rx(self, data, t_us):
        for b in data:
            self.lib.bridge_rx_byte(self.buf, b, int(t_us))

    def button(self, pressed, t_us):
        self.lib.bridge_button(self.buf, bool(pressed), int(t_us))

    def outputs(self):
        m1, m2, rel = ctypes.c_int16(), ctypes.c_int16(), ctypes.c_bool()
        self.lib.bridge_outputs(self.buf, ctypes.byref(m1), ctypes.byref(m2), ctypes.byref(rel))
        return m1.value, m2.value, rel.value

    def telemetry(self):
        out = ctypes.create_string_buffer(S.TEL["length"])
        self.lib.bridge_telemetry(self.buf, out)
        return out.raw

    def flags(self):
        return self.lib.bridge_flags(self.buf)

    def fault(self):
        return self.lib.bridge_fault(self.buf)

    def yaw_est(self):
        return self.lib.bridge_yaw_0p1(self.buf) / 10.0

    # plant + periodic firmware calls
    def physics(self, dt_s):
        m1, m2, _ = self.outputs()
        if self.wheels is not None:
            self.wheels.step(m1, m2, dt_s)
            self.yaw_true, self.w, self.w_hand = self.wheels.yaw, self.wheels.w, 0.0
            self.t_s += dt_s
            return
        if self.fit is not None:
            a, b = S.ROBOT["turn_ccw_m1_sign"] * m1, S.ROBOT["turn_ccw_m2_sign"] * m2
            if a * b < 0:                    # straight: no rotation (translation is not modelled)
                a = b = 0
            if a + b:
                sign = 1 if a + b > 0 else -1
                if sign != self.fit_sign:
                    self.fit.w = 0.0 if self.fit.w < 5 else self.fit.w      # turns start from standstill
                    self.fit_sign = sign
            y = self.fit.y
            self.fit.step(max(0, a * self.fit_sign), max(0, b * self.fit_sign), dt_s)
            self.yaw_true += self.fit_sign * (self.fit.y - y)
            self.w = self.fit_sign * self.fit.w
            self.t_s += dt_s
            self.w_hand = 0.0
            return
        u = (S.ROBOT["turn_ccw_m1_sign"] * m1 + S.ROBOT["turn_ccw_m2_sign"] * m2) / 2.0
        mag = max(0.0, abs(u) - self.deadband)
        w_cmd = math.copysign(self.gain * mag, u) if mag > 0 else 0.0
        tau = self.coast_tau if m1 == 0 and m2 == 0 else self.tau
        self.w += (w_cmd - self.w) * (1 - math.exp(-dt_s / tau))
        self.t_s += dt_s
        hand = 0.0
        if self.hand_start is not None and self.hand_start <= self.t_s < (self.hand_stop or 1e9):
            hand = self.hand_rate
        self.w_hand = hand
        self.yaw_true += (self.w + hand) * dt_s

    def imu_sample(self, t_us):
        if not self.imu_ok:
            self.lib.bridge_imu_sample(self.buf, 0, False, int(t_us))
            return
        dps = (self.w + getattr(self, "w_hand", 0.0)) * self.imu_sign + self.bias + self.rng.gauss(0, self.noise)
        raw = max(-32768, min(32767, int(round(dps * 65.6))))
        self.lib.bridge_imu_sample(self.buf, raw, True, int(t_us))

    def tick(self, t_us):
        self.lib.bridge_tick(self.buf, int(t_us))
