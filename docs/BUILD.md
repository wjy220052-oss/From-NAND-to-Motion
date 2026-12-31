# Build and run

## 1. Software

| Task | Needs | Tested with |
|---|---|---|
| compile, simulate | Python 3.10+, NumPy, GCC | Python 3.13, GCC (MSYS2), Windows 11 |
| FPGA configuration, Verilog simulation | AMD Vivado; set `VIVADO_BIN` to its `bin` folder | 2026.1, free edition |
| firmware | ESP-IDF | 6.1 |

The tools were written and tested on Windows. Linux has not been tried.

**Some files are missing on purpose** ([COURSE_PARTS.md](COURSE_PARTS.md)): CPU, ALU, memory, computer, assembler and VM translator. Steps that need them are marked **[needs own parts]**. The robot can be run without them, with the ready FPGA configuration `ego1_hack.bit` from the release.

## 2. Program to VM code

```
python tools/motion_build.py programs/motion/final_demo.mo --vm-only
```

Result: `build/motion/final_demo/vm/`, one file per module. Compare it with the filmed version; the answer must be `True`:

```
python -c "import filecmp; c = filecmp.dircmp('build/motion/final_demo/vm', 'prebuilt/v11_motion_final_demo/vm'); print(not (c.diff_files or c.left_only or c.right_only))"
```

**[needs own parts]** Without `--vm-only` the script goes on: VM translator, a step that shares common code, assembler. The author's tools give exactly `prebuilt/v11_motion_final_demo/v11_motion_final_demo.hack` (21,819 lines). Other correct tools may give different, equally correct code.

## 3. Tests without hardware

```
python firmware/romeo_bridge/test/run_host_tests.py    # firmware core
python tools/gen_spec.py --check                       # generated constants are up to date
python tools/check_pins.py                             # pins in constraints and firmware agree
python tools/run_link_tests.py                         # Verilog of the serial link (needs Vivado)
```

**[needs own parts]** `motion/tests/test_motionc.py` and `tools/run_oled_sim.py` (they run compiled programs), `tools/test_final_demo.py` (closed-loop simulation) and `tools/run_sim.py` (CPU). The author's results are in [VERIFICATION.md](VERIFICATION.md). Passed simulations are no proof of safety and do not predict accuracy on a real floor.

## 4. FPGA configuration

Load `ego1_hack.bit` from the release over USB. **This is lost at power-off:**

```
vivado -mode batch -source scripts/program_fpga.tcl -tclargs ego1_hack.bit
```

**[needs own parts]** `python tools/motion_deploy.py programs/motion/final_demo.mo` compiles, simulates one run and builds the configuration.

For the filmed runs the configuration was stored in the flash of the board, so that the robot could run without a PC. **If the board is not yours, back up its flash first and compare the backup.** Vivado's Hardware Manager can read and write it; no script for this is included.

## 5. Firmware

```
cd firmware/romeo_bridge
idf.py set-target esp32c3
idf.py build
idf.py -p PORT flash
```

Battery off while flashing. Do not hold BOOT while the board starts.

## 6. Run

1. Wire as in [hardware/WIRING.md](../hardware/WIRING.md). DIP switches all down.
2. Set the switches **before** the program starts; `final_demo` reads them once, when the CPU starts: SW2-0 `000` N, `001` square, `010` one leg, `011` two 135° turns, `100` N with 90° + 45°. SW3 up = heading hold off. SW6-4 length of the legs (`100` was used). SW7 down.
3. Power the FPGA board. **Before every new run, switch it off and on again** (see known problem 1). With the configuration in flash, the board starts by itself. With a configuration loaded over USB, load it again after switching on.
   The reset button S4 only restarts the CPU: it reads the switches again, but old values stay in the memory.
4. Switch the battery on and leave the robot still for 3 seconds. The display shows `WAIT BOOT AUTH`.
5. Hold BOOT on the controller for one second, release, step back. The robot starts after 1.5 seconds.
6. BOOT, or the battery switch, stops it.
