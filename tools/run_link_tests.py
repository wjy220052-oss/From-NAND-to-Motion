#!/usr/bin/env python3
"""Robot link RTL unit test (sim/tb_robot_link.v) in Vivado xsim.
Expected bytes are produced by the Python reference protocol (tools/ftnm_spec.py).
Report: artifacts/sim/link_report.txt"""
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import ftnm_spec as S  # noqa: E402
from run_sim import VIVADO_BIN, sh  # noqa: E402

WORK = os.path.join(ROOT, "build", "sim_link")


def main():
    os.makedirs(WORK, exist_ok=True)
    tx = (S.encode_command(1, S.OPS["STOP"], 0, 0) + S.encode_command(2, S.OPS["ARM"], 0, 0) +
          S.encode_command(3, S.OPS["ZERO"], 0, 0) + S.encode_command(4, S.OPS["DRIVE"], 160, -160) +
          S.encode_command(5, S.OPS["STOP"], 0, 0))
    golden = S.encode_telemetry(4, 0x5F, 900, -125, 100, 0)
    bad_crc = golden[:-1] + bytes([golden[-1] ^ 0xFF])
    body = bytes([0x82]) + golden[3:12]
    wrong_type = golden[:2] + body + bytes([S.crc8(body)])
    rx = [golden, bad_crc, wrong_type,
          S.encode_telemetry(255, 0x80, -32768, 32767, 65535, 8),
          S.encode_telemetry(1, 0x03, 1234, 10, 2, 0),
          S.encode_telemetry(2, 0x03, -900, -10, 3, 0)]
    with open(os.path.join(WORK, "tx_expect.mem"), "w", newline="\n") as f:
        f.write("\n".join(f"{b:02x}" for b in tx) + "\n")
    with open(os.path.join(WORK, "rx_frames.mem"), "w", newline="\n") as f:
        f.write("\n".join(f"{b:02x}" for fr in rx for b in fr) + "\n")
    srcs = " ".join(f'"{os.path.join(ROOT, p)}"' for p in
                    ["rtl/uart_tx.v", "rtl/uart_rx.v", "rtl/robot_link.v", "sim/tb_robot_link.v"])
    inc = os.path.join(ROOT, "rtl")
    sh(f'"{VIVADO_BIN}\\xvlog.bat" -i "{inc}" {srcs}', WORK)
    sh(f'"{VIVADO_BIN}\\xelab.bat" tb_robot_link -s tb_link -debug off', WORK)
    out = sh(f'"{VIVADO_BIN}\\xsim.bat" tb_link -R', WORK)
    lines = [l for l in out.splitlines() if l.startswith(("CHECK", "SUMMARY", "DONE", "TIMEOUT"))]
    m = re.search(r"SUMMARY checks=(\d+) fails=(\d+)", out)
    ok = m is not None and m.group(2) == "0" and "DONE" in out and "FAIL" not in out
    text = ("Robot link RTL unit test (xsim, CLKS_PER_BIT=16)\n" + "\n".join(lines) +
            f"\nRESULT: {'ALL PASS' if ok else 'FAILURES'}\n")
    print(text)
    os.makedirs(os.path.join(ROOT, "artifacts", "sim"), exist_ok=True)
    with open(os.path.join(ROOT, "artifacts", "sim", "link_report.txt"), "w", newline="\n") as f:
        f.write(text)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
