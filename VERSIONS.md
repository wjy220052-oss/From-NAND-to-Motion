# Versions

| | `v11_motion_final_demo` | `v11_motion_final_demo2` |
|---|---|---|
| State | **ran on the robot** on 26 December 2026: 19 filmed runs, 15 finished, 4 stopped by protection | **offline only**: never ran on the robot |
| Program | `programs/motion/final_demo.mo`, `motion/std/Drive.mo` | `final_demo2.mo`, `Drive2.mo` |
| Shared, unchanged | `Move.mo` (turning method CAL4), compiler, Verilog, firmware | the same |
| Machine code | 21,819 words | 22,295 words |
| Circuit | verified on the board | identical except for the program memory (compared frame by frame) |
| Timing | worst slack +1.296 ns at 100 MHz, 0 rule violations | the same |
| Checks (no safety approval) | 36 of 36 simulated cases, board-level simulation, 7 release checks | 42 of 42 simulated cases, board-level simulation, 7 release checks |

`final_demo2` changes three things: the switches are read after the start button and not at reset; a stop names the wheel that fell behind; and values from the run before are cleared.

The files `prebuilt/*/release.json` were written before the first run. That is why the one of `final_demo` still says `"hardware_tested": false`, and counts 31 simulated cases; five were added later. They are kept as they were.

The article, the video and the report use only results of `v11_motion_final_demo`.

## Release

| Tag | Content |
|---|---|
| `v1.1` | contest version. Release files: FPGA configuration and machine code of `v11_motion_final_demo` (ran on the robot), experiment report, checksums. `final_demo2` is in `prebuilt/`, marked as not tested on hardware |

This repository is a selection from a private development repository. Its first commit is therefore a snapshot; the real course of the work is listed in [docs/DEVELOPMENT_HISTORY.md](docs/DEVELOPMENT_HISTORY.md).
