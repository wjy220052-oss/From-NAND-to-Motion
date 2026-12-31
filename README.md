![From NAND to Motion](media/banner_readme.png)

# From NAND to Motion

**A small robot whose program is written in its own language, compiled by its own tool chain, and run by a 16-bit computer built inside an FPGA.**

**The source code here is not complete, on purpose.** The CPU with its memory, the assembler, the VM translator and a code optimiser are missing. They correspond to exercises of the course *Nand to Tetris*, whose authors ask not to publish solutions. The compiler, the motion programs, the firmware, the serial link, the display driver and the evaluation are here in source; machine code and FPGA configuration only ready-made. [What can be reproduced](#what-can-be-reproduced) says what works.

The project follows one instruction through every layer: source text, compiler, stack code, machine code, CPU, memory map, serial wire, motors, and back through a gyro. It is meant for teaching and for reading, not as a competitor to a commercial robot controller.

> **Video:** [3:35, English](https://www.youtube.com/watch?v=7Q3nQIiMo5U) · **Contest:** PCBWay 9th Project Design Contest, Robotics

```
fn square() {
    var i = 0;
    while (i < 4) {
        forward(leg);
        turn(RIGHT, 900);      // tenths of a degree
        i = i + 1;
    }
}
```

## What it does

One FPGA configuration holds several programs, chosen with switches: the letter **N**, a **square**, a single straight leg and a turn test. The program in the FPGA compares the measured heading with its target 50 times per second and selects the motor commands.

![Letter N, five runs](docs/results/figures/letter_N.png)

| Result | Value | Source and sample |
|---|---|---|
| Heading error after the coarse part of a turn, mean absolute | 4.5° | camera; 37 finished turns, 26 December 2026 |
| Heading error after fine correction, mean absolute | **1.7°** (largest 5.3°) | camera; the same 37 turns |
| Runs finished | 15 of 19; the other 4 were stopped by the robot's own protection | video; all filmed runs, **not a reliability figure** |
| Overshoot of the first version | 52.4° | **gyro reading**; 15 turns of another program, 25 December 2026 |

The last line shows where the project started. It is another program and another measuring method, so it is not the "before" value of the 37 turns.

Full report with method, uncertainty, failures and data: [docs/results](docs/results/EXPERIMENT_REPORT.md).

## How it works

![System architecture](docs/figures/system_architecture.png)

- **FPGA (EGo1, Artix-7):** Hack CPU, ROM, RAM, memory-mapped devices, UART link with CRC-8, OLED driver. 1,301 LUTs used. At 100 MHz and three clock cycles per instruction, the nominal throughput is about 33 million instructions per second.
- **ESP32-C3 (Romeo mini):** estimates the heading from the gyro, drives the motors, and can stop them independently of the program. It never chooses a target or a direction.
- **Motion Language:** small typed language with functions, loops and modules; the compiler `motionc` produces code for the Nand to Tetris virtual machine.

Heading is a closed loop. **Distance is not:** a straight leg is a time, because the robot has no wheel encoders.

## Repository

| Folder | Content |
|---|---|
| `rtl/`, `board/`, `sim/` | Verilog of the serial link and the display driver, top level and pin constraints for the EGo1, test benches. **CPU, ALU, memory and computer are not included** |
| `motion/` | compiler `motionc`, standard library, motion library (`std/Move.mo`, `std/Drive.mo`), tests |
| `programs/motion/` | programs, among them `final_demo.mo` (ran on the robot) |
| `toolchain/vm_translator/` | place for a VM translator; **not included** |
| `firmware/romeo_bridge/` | ESP32-C3 firmware and its unit tests |
| `tools/` | reference CPU model, build scripts, closed-loop simulation, video measurement; **the assembler is not included** |
| `spec/` | one definition of registers and frames for FPGA, firmware and programs |
| `prebuilt/` | VM code, machine code and build reports of the two versions |
| `hardware/` | bill of materials and wiring |
| `docs/` | architecture, language, link protocol, build guide, safety, known problems, results |

## What can be reproduced

| What | With this repository | Needs |
|---|---|---|
| Turning errors, leg errors, counts and charts of the report | **yes** | Python, NumPy, Matplotlib |
| Motion Language to VM code, equal to the code of the filmed version | **yes** | Python |
| Unit tests of the ESP32 firmware core | **yes** | Python, GCC |
| Verilog tests of the serial link | **yes** | Vivado |
| ESP32 firmware | **yes** | ESP-IDF |
| Running the robot | **yes**, with the ready FPGA configuration of the release | the same boards |
| VM code to machine code; closed-loop simulation; tests of the display driver and tests that run compiled programs | **no**: VM translator and assembler are missing | your own, see [docs/COURSE_PARTS.md](docs/COURSE_PARTS.md) |
| FPGA configuration from source; Verilog simulation of the CPU | **no**: CPU, ALU, memory and computer are missing as well | your own |
| What a person read from the videos and the display (which program ran, how a run ended, gyro values); the step from video to data | **no**: the videos show a private room | |

With the missing files in place, the author rebuilt both programs and the FPGA configuration on 31 December 2026: the machine code was identical, and 0 of 5,420 configuration frames differed from the filmed version. **You cannot check this statement with the public files alone.**

Only one robot was built. Motors, floor and batteries will change the results.

### Try it

```
pip install -r requirements.txt
python docs/results/analysis/recompute_metrics.py                       # numbers of the report from the data
python docs/results/analysis/check_counts.py                            # runs, turns, exclusions
python firmware/romeo_bridge/test/run_host_tests.py                     # firmware core, needs GCC
python tools/motion_build.py programs/motion/final_demo.mo --vm-only    # Motion Language to VM code
```

Compare the VM code with that of the filmed version; the answer must be `True`:

```
python -c "import filecmp; c = filecmp.dircmp('build/motion/final_demo/vm', 'prebuilt/v11_motion_final_demo/vm'); print(not (c.diff_files or c.left_only or c.right_only))"
```

Building, wiring and first runs: [docs/BUILD.md](docs/BUILD.md).

## Hardware

Off-the-shelf modules, including a borrowed EGo1 board; **there is no custom circuit board**. [Bill of materials](hardware/BOM.md), [wiring](hardware/WIRING.md).

![Wiring](docs/figures/wiring_diagram.png)

**This robot moves by itself.** Read [docs/SAFETY.md](docs/SAFETY.md) first, and lift the wheels for the first run. **Switch the FPGA board off and on before every new run**; pressing reset is not enough ([known problem 1](docs/KNOWN_ISSUES.md)).

## Versions

| Version | State |
|---|---|
| `v11_motion_final_demo` | **ran on the robot**: all filmed runs, article and video |
| `v11_motion_final_demo2` | three corrections; **checked offline only, never ran on the robot** |

Details: [VERSIONS.md](VERSIONS.md). Known problems: [docs/KNOWN_ISSUES.md](docs/KNOWN_ISSUES.md).

## Own work and other people's work

**Made for this project:** the Verilog computer around the Hack instruction set, the robot link, the OLED driver, Motion Language and its compiler, the motion programs, the firmware, the simulation and the measuring tools.
**From others:** the Hack architecture, its assembly language and VM (Noam Nisan and Shimon Schocken, [nand2tetris.org](https://www.nand2tetris.org)), and all circuit boards and modules.
**AI assistance:** large parts of the code, tests, analysis and texts were developed with an AI coding assistant (Claude Code) under the author's direction. The author built, wired, ran and filmed the hardware, and decided the design.

See [AUTHORS.md](AUTHORS.md) and [THIRD_PARTY.md](THIRD_PARTY.md).

## Licence

Code: [MIT](LICENSE). Texts, drawings, data and photos: [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). The project video and its narration are not licensed for reuse. Details: [LICENSING.md](LICENSING.md).
