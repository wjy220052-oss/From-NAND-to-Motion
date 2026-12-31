#!/usr/bin/env python3
"""Instruction-level Hack reference model with this project's memory map.

Written independently of the RTL from the Hack ISA definition. Produces one
trace line per committed instruction in the same format as sim/tb_hack.v, so
the two can be diffed exactly.

Memory map (word addresses, see ARCHITECTURE.md):
  0x0000-0x3FFF RAM16K        0x4000-0x5FFF Screen RAM (storage only)
  0x6000 KBD (reads 0)        0x6001 LED  (R/W)   0x6002 SW (R)
  0x6003 SEG (R/W)            0x6004 BTN  (R)     0x6005 TICK_MS (R)
  everything else in 0x6000-0x7FFF: reads 0, writes ignored
"""
import sys

IO_KBD, IO_LED, IO_SW, IO_SEG, IO_BTN, IO_TICK = 0x6000, 0x6001, 0x6002, 0x6003, 0x6004, 0x6005
M16 = 0xFFFF


def alu(x, y, c):
    zx, nx, zy, ny, f, no = [(c >> (5 - i)) & 1 for i in range(6)]
    if zx: x = 0
    if nx: x = ~x & M16
    if zy: y = 0
    if ny: y = ~y & M16
    out = ((x + y) & M16) if f else (x & y)
    if no: out = ~out & M16
    return out, int(out == 0), (out >> 15) & 1


class Hack:
    def __init__(self, rom, sw=0, btn=0):
        self.rom = list(rom) + [0] * (32768 - len(rom))
        self.ram = [0] * 0x6000           # RAM16K + screen
        self.led = 0
        self.seg = 0
        self.sw, self.btn = sw, btn
        self.A = self.D = self.PC = 0
        self.link = None            # optional robot link model (tools/link_model.py)
        self.touched_link = False   # set if a program accesses 0x6010-0x601F without a link model
        self.steps = 0

    def read(self, addr):
        if addr < 0x6000:
            return self.ram[addr]
        if 0x6010 <= addr <= 0x601F:
            if self.link is None:
                self.touched_link = True
                return 0
            return self.link.read(addr)
        return {IO_LED: self.led, IO_SW: self.sw, IO_SEG: self.seg,
                IO_BTN: self.btn}.get(addr, 0)     # KBD, TICK (frozen in sim) -> 0

    def write(self, addr, v):
        if 0x6010 <= addr <= 0x601F:
            if self.link is None:
                self.touched_link = True
            else:
                self.link.write(addr, v)
            return
        if addr < 0x6000:
            self.ram[addr] = v
        elif addr == IO_LED:
            self.led = v
        elif addr == IO_SEG:
            self.seg = v

    def step(self):
        self.steps += 1
        pc, ins = self.PC, self.rom[self.PC]
        we, addr, wdata = 0, 0, 0
        if not (ins >> 15):
            self.A = ins & 0x7FFF
            self.PC = (pc + 1) & 0x7FFF
        else:
            a_old = self.A
            y = self.read(a_old & 0x7FFF) if (ins >> 12) & 1 else a_old
            out, zr, ng = alu(self.D, y, (ins >> 6) & 0x3F)
            j = ins & 7
            jump = ((j >> 2) & ng) | ((j >> 1) & 1 & zr) | (j & 1 & (1 - ng) & (1 - zr))
            if ins & 0x08:
                we, addr, wdata = 1, a_old & 0x7FFF, out
                self.write(addr, out)
            if ins & 0x20:
                self.A = out
            if ins & 0x10:
                self.D = out
            self.PC = (a_old & 0x7FFF) if jump else (pc + 1) & 0x7FFF
        return f"{pc:04x} {ins:04x} {we} {addr:04x} {wdata:04x} {self.A:04x} {self.D:04x} {self.PC:04x}"


def load_hack(path):
    with open(path) as f:
        return [int(l.strip(), 2) for l in f if l.strip()]


if __name__ == "__main__":
    rom = load_hack(sys.argv[1])
    n = int(sys.argv[2]) if len(sys.argv) > 2 else 100
    h = Hack(rom, sw=0x1234)
    for _ in range(n):
        print(h.step())
