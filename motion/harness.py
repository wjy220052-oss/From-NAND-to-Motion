"""In-process build + run helpers for Motion Language tests (no files left behind except build/).

build(paths)  -> (words, symbols, program)   compile with motionc, translate with the user's
                                              VM translator, assemble with tools/hackasm.py
run(words, symbols) -> Hack emulator with the OLED text model attached, stopped at Sys.init$HALT
"""
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, ROOT)
import hackasm  # noqa: E402
import hackemu  # noqa: E402
from motion.compiler import compile_program  # noqa: E402
from motion.oled_text import OledText  # noqa: E402
import motion_build  # noqa: E402

HALT_LABEL = "Sys.init$HALT"


def build(paths, optimize=False, workdir=None):
    prog = compile_program(paths, optimize=optimize)
    work = workdir or tempfile.mkdtemp(prefix="motion_", dir=os.path.join(ROOT, "build"))
    vmdir = os.path.join(work, "vm")
    motion_build.write_vm(prog, vmdir)
    asm = motion_build.translate(vmdir, os.path.join(work, "prog.asm"))
    words, syms, _ = motion_build.assemble_fit(asm)
    return words, syms, prog


class Run:
    def __init__(self, words, syms, tick_per_steps=0, sw=0):
        self.cpu = hackemu.Hack([int(w, 2) for w in words], sw=sw)
        self.oled = OledText()
        self.halt = syms[HALT_LABEL]
        self.syms = syms
        cpu, oled = self.cpu, self.oled
        orig_write, orig_read = cpu.write, cpu.read

        def write(addr, v):
            if not oled.write(addr, v):
                orig_write(addr, v)
        cpu.write = write
        if tick_per_steps:                       # TICK advances with executed instructions
            def read(addr):
                if addr == hackemu.IO_TICK:
                    return (cpu.steps // tick_per_steps) & 0xFFFF
                return orig_read(addr)
            cpu.read = read

    def until_halt(self, max_steps=5_000_000):
        while self.cpu.PC != self.halt:
            if self.cpu.steps >= max_steps:
                raise RuntimeError(f"no halt after {max_steps} instructions (PC={self.cpu.PC})")
            self.cpu.step()
        return self


def expectations(path):
    text = open(path, encoding="utf-8").read()
    scr = {int(m.group(1)): m.group(2).rstrip() for m in re.finditer(r"//\s*EXPECT-SCREEN\s+(\d+):\s?(.*)", text)}
    seg = re.search(r"//\s*EXPECT-SEG:\s*(0x[0-9a-fA-F]+|\d+)", text)
    return scr, (int(seg.group(1), 0) if seg else None)


def git_short():
    return subprocess.run("git rev-parse --short HEAD", cwd=ROOT, shell=True, capture_output=True,
                          text=True).stdout.strip()
