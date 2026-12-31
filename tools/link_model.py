#!/usr/bin/env python3
"""Frame-level Python model of rtl/robot_link.v for the Hack reference model.

Same register semantics as the RTL (verified separately by sim/tb_robot_link.v):
command registers, SEND doorbell with sequence numbers, TX busy/overrun,
telemetry parser (sync, type, CRC), latest/snapshot registers, RX_NEW/RX_ERR,
age and freshness. Timing is modelled per frame (10 bits per byte at the spec
baud rate), not per clock cycle.
"""
import ftnm_spec as S

BYTE_US = 10 * 1_000_000 / S.UART["baud"]


class LinkModel:
    def __init__(self, now_us_fn, on_tx_frame):
        """now_us_fn(): current time in microseconds (CPU clock domain).
        on_tx_frame(bytes, t_done_us): called when a command frame leaves the FPGA."""
        self.now = now_us_fn
        self.on_tx = on_tx_frame
        self.reset()

    def reset(self):
        self.op = self.m1 = self.m2 = 0
        self.seq = 0
        self.tx_busy_until = -1.0
        self.overrun = False
        self.parser = S.StreamParser("telemetry")
        self.latest = dict(ack=0, flags=0, yaw=0, gz=0, sample=0, fault=0)
        self.snap = dict(self.latest)
        self.rx_new = self.rx_err = self.rx_ever = False
        self.last_rx_us = None
        self.last_byte_us = None
        self.good = self.bad = 0

    # ---------------- telemetry bytes arriving from the ESP32 ----------------
    def rx_bytes(self, data, t_us):
        """Deliver bytes whose last stop bit ended at t_us."""
        to = S.TIMING["half_frame_timeout"] * 1000
        if self.parser.buf and self.last_byte_us is not None and t_us - len(data) * BYTE_US - self.last_byte_us > to:
            if len(self.parser.buf) >= 2:
                self._bad()
            self.parser.reset()
        for b in data:
            r = self.parser.feed(b)
            if r is not None:
                self.latest = r
                self.rx_new = True
                self.rx_ever = True
                self.last_rx_us = t_us
                self.good += 1
            elif self.parser.bad:
                self.parser.bad = 0
                self._bad()
        self.last_byte_us = t_us

    def _bad(self):
        self.rx_err = True
        self.bad += 1

    # ---------------- CPU side ----------------
    def age_ms(self):
        if self.last_rx_us is None:
            return 0x7FFF
        return min(0x7FFF, int((self.now() - self.last_rx_us) // 1000))

    def status(self):
        st = S.STATUS
        fresh = self.rx_ever and self.age_ms() < S.TIMING["rx_fresh"]
        bits = {"TX_BUSY": self.now() < self.tx_busy_until, "RX_FRESH": fresh, "RX_NEW": self.rx_new,
                "RX_ERR": self.rx_err, "TX_OVERRUN": self.overrun, "RX_EVER": self.rx_ever}
        return sum(1 << st[k] for k, v in bits.items() if v)

    def read(self, addr):
        A = S.ADDR
        s = self.snap
        table = {
            A["ROBOT_OP"]: self.op, A["ROBOT_M1"]: self.m1 & 0xFFFF, A["ROBOT_M2"]: self.m2 & 0xFFFF,
            A["ROBOT_SEND"]: self.seq, A["ROBOT_STATUS"]: self.status(),
            A["ROBOT_FLAGS"]: (s["fault"] << 8) | s["flags"], A["ROBOT_YAW"]: s["yaw"] & 0xFFFF,
            A["ROBOT_GZ"]: s["gz"] & 0xFFFF, A["ROBOT_SAMPLE"]: s["sample"], A["ROBOT_ACK"]: s["ack"],
            A["ROBOT_AGE"]: self.age_ms(), A["ROBOT_RXOK"]: self.good & 0xFFFF, A["ROBOT_RXBAD"]: self.bad & 0xFFFF,
        }
        return table.get(addr, 0)

    def write(self, addr, v):
        A = S.ADDR
        sv = v - 0x10000 if v & 0x8000 else v
        if addr == A["ROBOT_OP"]:
            self.op = v & 0xFF
        elif addr == A["ROBOT_M1"]:
            self.m1 = sv
        elif addr == A["ROBOT_M2"]:
            self.m2 = sv
        elif addr == A["ROBOT_SEND"]:
            now = self.now()
            if now < self.tx_busy_until:
                self.overrun = True
                return
            self.seq = (self.seq + 1) & 0xFF
            frame = S.encode_command(self.seq, self.op, self.m1, self.m2)
            self.tx_busy_until = now + len(frame) * BYTE_US
            self.on_tx(frame, self.tx_busy_until)
        elif addr == A["ROBOT_SNAP"]:
            self.snap = dict(self.latest)
            self.rx_new = self.rx_err = self.overrun = False
