#!/usr/bin/env python3
"""Cross-check the UART link pin assignment everywhere it appears.

Expected (single wiring truth, see hardware/WIRING.md):
  FPGA TX  = port uart_tx = package pin B11 = J5-15  ->  Romeo GPIO20 (ESP RX)
  FPGA RX  = port uart_rx = package pin A11 = J5-16  <-  Romeo GPIO21 (ESP TX)
  GND      = J5-33 / J5-34                           --  Romeo GND
"""
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EXPECT = {"fpga_tx_pin": "B11", "fpga_rx_pin": "A11", "esp_tx_gpio": 21, "esp_rx_gpio": 20,
          "j5_tx": 15, "j5_rx": 16}


def read(p):
    with open(os.path.join(ROOT, p), encoding="utf-8") as f:
        return f.read()


def main():
    errs, ok = [], []
    xdc = read("board/ego1_link.xdc")
    tx = re.search(r"PACKAGE_PIN\s+(\w+)[^\n]*\[get_ports uart_tx\]", xdc)
    rx = re.search(r"PACKAGE_PIN\s+(\w+)[^\n]*\[get_ports uart_rx\]", xdc)
    for name, m, exp in (("XDC uart_tx", tx, EXPECT["fpga_tx_pin"]), ("XDC uart_rx", rx, EXPECT["fpga_rx_pin"])):
        (ok if m and m.group(1) == exp else errs).append(f"{name} = {m.group(1) if m else None} (expect {exp})")
    if "LVCMOS33" not in xdc or "PULLUP TRUE" not in xdc:
        errs.append("XDC: LVCMOS33 / RX pull-up missing")
    main_c = read("firmware/romeo_bridge/main/main.c")
    etx = re.search(r"#define\s+LINK_TX\s+GPIO_NUM_(\d+)", main_c)
    erx = re.search(r"#define\s+LINK_RX\s+GPIO_NUM_(\d+)", main_c)
    for name, m, exp in (("firmware LINK_TX", etx, EXPECT["esp_tx_gpio"]), ("firmware LINK_RX", erx, EXPECT["esp_rx_gpio"])):
        (ok if m and int(m.group(1)) == exp else errs).append(f"{name} = GPIO{m.group(1) if m else None} (expect GPIO{exp})")
    # manual table (from the EGo1 manual): J5-15 = B11, J5-16 = A11
    hw = read("hardware/PINS.md")
    for frag in ("J5-15 = B11", "J5-16 = A11", "GPIO20", "GPIO21"):
        (ok if frag in hw else errs).append(f"hardware/PINS.md mentions '{frag}'")
    tops = read("board/ego1_tops.v")
    (ok if "J5-15 (B11)" in tops and "J5-16 (A11)" in tops else errs).append("ego1_tops.v comment J5-15 (B11) / J5-16 (A11)")
    # firmware must not touch GPIO7 except as the relay
    for f in ("main.c", "motor.c", "imu_bmi160.c"):
        src = read(f"firmware/romeo_bridge/main/{f}")
        for m in re.finditer(r"GPIO_NUM_7\b", src):
            line = src[src.rfind("\n", 0, m.start()) + 1: src.find("\n", m.start())]
            (ok if "RELAY" in line else errs).append(f"{f}: GPIO7 use: {line.strip()}")
    # V1.1 OLED: J5-17 = E15 (SCL), J5-18 = E16 (SDA), open drain, no conflict with the UART pins
    oxdc = read("board/ego1_oled.xdc")
    for port, pin in (("oled_scl", "E15"), ("oled_sda", "E16")):
        m = re.search(r"PACKAGE_PIN\s+(\w+)[^\n]*\[get_ports " + port + r"\]", oxdc)
        (ok if m and m.group(1) == pin else errs).append(f"XDC {port} = {m.group(1) if m else None} (expect {pin})")
    probe = read("board/j5_probe_pullup.xdc")
    for j5, pin in ((17, "E15"), (18, "E16")):
        (ok if re.search(rf"PACKAGE_PIN {pin} .*# J5-{j5}\b", probe) else errs).append(
            f"J5-{j5} = {pin} in the independent J5 probe map")
    (ok if not ({"E15", "E16"} & {tx.group(1), rx.group(1)}) else errs).append("OLED pins differ from UART pins")
    for f in ("board/ego1_tops_v11.v", "board/oled_test_top.v"):
        v = read(f)
        (ok if "1'bz" in v and "1'b1 : 1'bz" not in v else errs).append(f"{f}: SCL/SDA open drain (0 or Z only)")
    print("\n".join("[ok]   " + o for o in ok))
    print("\n".join("[FAIL] " + e for e in errs))
    print("RESULT:", "ALL PASS" if not errs else "FAILURES")
    sys.exit(1 if errs else 0)


if __name__ == "__main__":
    main()
