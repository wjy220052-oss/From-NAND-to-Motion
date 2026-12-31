# Architecture

![System architecture](figures/system_architecture.png)

## Who decides what

| Part | Does | Never does |
|---|---|---|
| Program on the Hack CPU | selects target headings and motor commands; compares heading and target; switches off early; corrects; stops when off course | read the gyro, drive a motor pin |
| Robot link (Verilog) | builds and checks frames, sequence numbers, age of the newest data | control decisions, repeated commands |
| ESP32 firmware | calibrates and integrates the gyro, drives motors and relay, enforces limits and stops the motors when one is exceeded | choose a target, a direction or a normal stop |

The heading is integrated on the ESP32, so it would be wrong to say that all computing is done in the FPGA.

## The computer

- **Instruction set:** standard Hack (16 bit, programmer-visible registers A and D, a program counter, one ALU).
- **CPU:** own Verilog (not published, see [COURSE_PARTS.md](COURSE_PARTS.md)), three clock cycles per instruction (fetch, latch, execute) because block RAM is read with one cycle of delay. 100 MHz / 3 gives a nominal 33 million instructions per second. "From NAND" describes the way of thinking, from logic to computer; the FPGA tool maps the Verilog to lookup tables, not to NAND gates.
- **Memory:** program 32K words, data 16K words, in block RAM. The program is part of the FPGA configuration.
- **Checked:** every executed instruction in simulation is compared with a reference model, with random pauses and random programs.

| Address | Device |
|---|---|
| 0x0000-0x3FFF | data memory (not cleared by reset) |
| 0x6001-0x6005 | LEDs, switches, 7-segment digits, buttons, millisecond counter |
| 0x6010-0x601D | robot link: operation, two duties, send, status, heading, rate, age, counters |
| 0x6020-0x6023 | text console on the OLED |

Registers and frames: [ROBOT_LINK_SPEC.md](ROBOT_LINK_SPEC.md).

## From source to machine code

`turn(RIGHT, 900);` becomes four VM commands (`push constant 1`, `neg`, `push constant 900`, `call final_demo.turn 2`). `push constant 900` alone becomes seven instructions at addresses 2052 to 2058. The language: [MOTION_LANGUAGE.md](MOTION_LANGUAGE.md).

The complete demo first needed more than 45,000 words, too many for the 32K ROM. A further step replaces the repeated call and return sequences of the VM translator by one shared copy: 21,819 words. It is checked on random machine states and on archived programs.

## Turning (`motion/std/Move.mo`)

1. Full duty until the robot turns, then a constant lower duty.
2. **Early switch-off:** the robot keeps rolling after the drive command ends. A trial to prolong the short braking of the motor drivers made no difference. The program switches off when heading + rate x T reaches the target. T starts at 140 ms and is corrected after every turn of a run.
3. **Fine correction:** stand still, measure, give one short pulse, again until the gyro is within 2.7° (45° turns: 2.0°). At most five pulses.
4. Targets are absolute headings, so the error of one step is corrected by the next.

## Straight legs (`motion/std/Drive.mo`)

Relay closed first, a short kick, then constant duty for a fixed time. Every 20 ms the heading error gives a small difference between the wheels (2.5 duty units per degree, look-ahead 125 ms, a slowly learned part, at most 35). More than 30° off: stop.
