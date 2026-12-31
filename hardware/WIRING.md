# Wiring

![Hardware wiring](../docs/figures/wiring_diagram.png)

This is how the purchased modules were connected for the filmed runs. It is not a schematic of a circuit board of our own: there is none. The diagram exists as [SVG](../docs/figures/wiring_diagram.svg), [PNG](../docs/figures/wiring_diagram.png) and [PDF](../docs/figures/wiring_diagram.pdf); its source is `figures/source/make_wiring.py`.

## Connections and evidence

**S** = source code or constraints file, **P** = visible in the photos of 2026-12-27, **F** = proven by function (it only works if connected this way), **M** = manual of the maker.

| # | From | To | Signal | Level | Evidence |
|---|---|---|---|---|---|
| 1 | EGo1 J5-15, FPGA pin B11 | Romeo GPIO20 | UART, commands | 3.3 V | S, P, F |
| 2 | Romeo GPIO21 | EGo1 J5-16, FPGA pin A11 | UART, telemetry | 3.3 V | S, P, F |
| 3 | EGo1 J5-33 | Romeo GND | common ground | 0 V | M, P, F |
| 4 | EGo1 J5-17, FPGA pin E15 | OLED SCL | I²C clock, only pulled low by the FPGA | 3.3 V | S, P, F |
| 5 | EGo1 J5-18, FPGA pin E16 | OLED SDA | I²C data, only pulled low by the FPGA | 3.3 V | S, P, F |
| 6 | EGo1 J5-34 | OLED GND | ground | 0 V | M, P, F |
| 7 | EGo1 J5-36 | OLED VCC | supply | 3.3 V | M, P, F |
| 8 | Romeo GPIO5 | BMI160 D | I²C data (green wire) | 3.3 V | S, P, F |
| 9 | Romeo GPIO6 | BMI160 C | I²C clock (blue wire) | 3.3 V | S, P, F |
| 10 | Romeo 3V3 at port 5 | BMI160 + | supply (red wire) | 3.3 V | P |
| 11 | Romeo GND at port 5 | BMI160 − | ground (black wire) | 0 V | P |
| 12 | Romeo GPIO7 | relay S | relay on, active high (yellow wire) | 3.3 V | S, P, F |
| 13 | Romeo VCC at port 7 | relay + | coil supply | 5 V (see note) | earlier project record; pin order **not recorded** |
| 14 | Romeo GND at port 7 | relay − | ground | 0 V | earlier project record; pin order **not recorded** |
| 15 | Romeo M1 +, M1 − | right motor | motor (red, black) | battery, PWM | P, F |
| 16 | Romeo M2 − | left motor | motor (black) | battery, PWM | P |
| 17 | Romeo M2 + | relay COM | motor | battery, PWM | P; contact name from the function |
| 18 | relay NO | left motor | motor (red) | battery, PWM | F: the motor runs only while the relay is on |
| 19 | battery holder, 4 x AA, switch | Romeo VIN +, VIN − | supply of motors and controller | about 6 V with alkaline cells, **not measured** | P, M |
| 20 | power bank | EGo1 J6, USB-C | supply of the FPGA board | 5 V | P, F |

How the direction of the UART was checked: the FPGA drives B11 (`uart_tx`) and listens on A11 (`uart_rx`) in `board/ego1_link.xdc`; the firmware uses GPIO20 as receiver and GPIO21 as transmitter in `main.c`. `tools/check_pins.py` compares these files.

The photo of J5 shows wires only in columns 8, 9, 17 and 18 of the header. These are pins 15/16, 17/18, 33/34 and 35/36, as in the table.

## Notes on the controller board

- **I²C for the gyro is on GPIO5 (SDA) and GPIO6 (SCL).** This is the mapping of this project, set in `imu_bmi160.c` (`SDA_PIN`, `SCL_PIN`). The I²C connector of the Romeo mini uses GPIO8 and GPIO9 according to the [manual](https://wiki.dfrobot.com/dfr1063/); it is not used, because GPIO9 is also the BOOT button.
- **VCC of the digital ports 6, 7, 20 and 21** is 5 V when the Servo supply terminal is not powered; otherwise it is the voltage at that terminal (manual). The photos show no wire in the Servo terminal, so port 7 should supply 5 V to the relay. The voltage was not measured.
- **Relay: check the printed order of S, + and − on your own module.** Do not copy it from the position of the lines in the drawing.
- Port 5 is an analogue port with 3.3 V, port 6 a digital port with 5 V. The gyro takes its supply from port 5; only the signal contact of port 6 is used.

## Rules

- The two supplies share only the ground wire (line 3).
- **Never connect a red (5 V) contact of the Romeo to the FPGA**, and never connect J5-35/36 to the Romeo.
- Power on: EGo1 first, then the battery. Power off: battery first. Otherwise a signal line can feed a board that is switched off.
- Do not hold the BOOT button while the controller starts.

## Known weak points

- The relay hangs on its wires, and one jumper plug is pushed into a screw terminal. A loose wire at this relay stopped the left motor during the experiments.
- The right motor (M1) also failed to start several times later. The cause has not been found.
- An earlier build used a breakout board between controller and gyro. The photos show the gyro cable plugged directly into the controller.
