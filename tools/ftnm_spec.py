#!/usr/bin/env python3
"""Loader for spec/robot_link.json + reference protocol functions (Python).

Everything (addresses, bits, ops, faults, frame layout, timing) comes from the
JSON file so the Python model, RTL, firmware, Hack/Jack programs cannot drift.
"""
import json
import os
import struct

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
with open(os.path.join(ROOT, "spec", "robot_link.json"), encoding="utf-8") as _f:
    SPEC = json.load(_f)

ADDR = {m["name"]: m["addr"] for m in SPEC["mmio"]}
STATUS = SPEC["status_bits"]
OPS = SPEC["ops"]
FLAGS = SPEC["flag_bits"]
FAULTS = SPEC["faults"]
TIMING = SPEC["timing_ms"]
CMD = SPEC["frames"]["command"]
TEL = SPEC["frames"]["telemetry"]
LIMITS = SPEC["limits"]
ROBOT = SPEC["robot"]
REASONS = SPEC["hack_stop_reasons"]
UART = SPEC["uart"]
ROBOT_BASE = ADDR["ROBOT_OP"]
ROBOT_LAST = max(m["addr"] for m in SPEC["mmio"])


def asm_symbols():
    """Predefined assembler symbols: MMIO names, OP_*, ST_*, FL_* masks, FAULT_*."""
    s = dict(ADDR)
    s.update({f"OP_{k}": v for k, v in OPS.items()})
    s.update({f"ST_{k}": 1 << v for k, v in STATUS.items()})
    s.update({f"FL_{k}": 1 << v for k, v in FLAGS.items()})
    s.update({f"FAULT_{k}": v for k, v in FAULTS.items()})
    s.update({f"SR_{k}": v for k, v in REASONS.items()})
    s["SAMPLE_TIMEOUT_MS"] = SPEC["hack_sample_timeout_ms"]
    return s


def crc8(data, crc=SPEC["crc"]["init"]):
    poly = SPEC["crc"]["poly"]
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ poly) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc ^ SPEC["crc"]["xorout"]


def encode_command(seq, op, m1, m2):
    body = bytes([CMD["type"], seq & 0xFF, op & 0xFF]) + struct.pack("<hh", m1, m2)
    return bytes(CMD["sync"]) + body + bytes([crc8(body)])


def encode_telemetry(ack, flags, yaw, gz, sample, fault):
    body = bytes([TEL["type"], ack & 0xFF, flags & 0xFF]) + struct.pack(
        "<hhH", yaw, gz, sample & 0xFFFF) + bytes([fault & 0xFF])
    return bytes(TEL["sync"]) + body + bytes([crc8(body)])


def decode_command(frame):
    """Return dict or None (wrong length/sync/type/CRC)."""
    if len(frame) != CMD["length"] or list(frame[:2]) != CMD["sync"] or frame[2] != CMD["type"]:
        return None
    if crc8(frame[2:-1]) != frame[-1]:
        return None
    m1, m2 = struct.unpack("<hh", frame[5:9])
    return {"seq": frame[3], "op": frame[4], "m1": m1, "m2": m2}


def decode_telemetry(frame):
    if len(frame) != TEL["length"] or list(frame[:2]) != TEL["sync"] or frame[2] != TEL["type"]:
        return None
    if crc8(frame[2:-1]) != frame[-1]:
        return None
    yaw, gz, sample = struct.unpack("<hhH", frame[5:11])
    return {"ack": frame[3], "flags": frame[4], "yaw": yaw, "gz": gz, "sample": sample, "fault": frame[11]}


class StreamParser:
    """Byte-stream frame finder (same algorithm as the RTL and firmware):
    hunt for the 2 sync bytes, collect the fixed length, check type + CRC.
    On a bad frame, resume hunting at the next byte after the frame."""

    def __init__(self, kind):
        self.f = TEL if kind == "telemetry" else CMD
        self.dec = decode_telemetry if kind == "telemetry" else decode_command
        self.buf = bytearray()
        self.good = self.bad = 0

    def reset(self):
        self.buf.clear()

    def feed(self, b):
        """Feed one byte; return decoded dict when a valid frame completes."""
        s0, s1 = self.f["sync"]
        if not self.buf:
            if b == s0:
                self.buf.append(b)
            return None
        if len(self.buf) == 1:
            if b == s1:
                self.buf.append(b)
            elif b != s0:
                self.buf.clear()
            return None
        self.buf.append(b)
        if len(self.buf) < self.f["length"]:
            return None
        frame = bytes(self.buf)
        self.buf.clear()
        r = self.dec(frame)
        if r is None:
            self.bad += 1
        else:
            self.good += 1
        return r
