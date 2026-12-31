# Bill of materials

Hardware that was really used for the filmed runs (robot state of 2026-12-26/27). Hardware versions and firmware: see `VERSIONS`.

- **No prices.** The project holds no purchase records, and the FPGA board was borrowed. Prices would be guesses.
- **Not recorded** marks what neither the records nor the photos prove. The column "If you use another part" says what a replacement must offer.
- Item 1.1 is the chip on item 1: installed once, nothing extra to buy.
- There is no custom circuit board and no custom mechanical part, so there are no Gerber or CAD files.

| Item | Component | Manufacturer / Model | Installed quantity | Quantity to buy for a rebuild | Function | Key Specifications | Connection / Interface | If you use another part | Ownership | Record | Notes |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | FPGA development board | E-Elements EGo1, board version EES-328-V2.2 | 1 | 1 | Holds the computer: Hack CPU, memory, serial link, display driver | Artix-7 XC7A35T-1CSG324C, 100 MHz clock, 8 MiB configuration flash (Micron N25Q064A, read from the chip), switches, LEDs, eight 7-segment digits | USB-C (J6) for supply and JTAG; 2 x 18 header J5, 3.3 V signals | another board needs a port of the design: pins, clock, reset, at least 28 block RAM tiles of 36 Kbit, 3.3 V signals | borrowed | recorded | The original flash content was restored before the return. |
| 1.1 | FPGA (part of item 1) | AMD (Xilinx) Artix-7 XC7A35T-1CSG324C | 1 | 0 | Logic of the computer | 20,800 LUTs, 50 block RAM tiles of 36 Kbit; used: 1,301 LUTs, 28 tiles | soldered on item 1 | see item 1 | part of item 1 | recorded | One chip is installed; none has to be bought, because it comes with item 1. |
| 2 | Robot controller | DFRobot Romeo mini ESP32-C3, SKU DFR1063 | 1 | 1 | Checks commands, estimates the heading, drives the motors, enforces the limits | ESP32-C3, 3.3 V logic, motor supply VIN 5-12 V, two on-board motor drivers (DRV8220) | UART on GPIO20/21; gyro on GPIO5 (SDA) and GPIO6 (SCL); relay on GPIO7; screw terminals M1, M2, VIN | another controller needs changed pins and motor code | author | recorded | GPIO5/6 for I²C is the choice of this project; the I²C connector of the board uses GPIO8/9 and stays free. Nothing is visible in the Servo supply terminal in the photos. |
| 3 | Inertial sensor | DFRobot Gravity BMI160, SKU SEN0250 | 1 | 1 | Measures the turning rate | Gyro range used: ±500 deg/s, read every 10 ms; module supply 3.2-6 V, used at 3.3 V | I²C, address 0x69: D to GPIO5, C to GPIO6, + and − at port 5 (3.3 V) | the driver reads BMI160 registers; another chip needs another driver | author | recorded | Only the gyro is used. The two signal wires go to two different ports of the controller. |
| 4 | OLED display | ZhongJingYuan ZJY096I0400WG41 (marking on the module), controller SSD1312 | 1 | 1 | Status, headings, results | 0.96 inch, 128 x 64, used at 3.3 V | I²C, address 0x3C, driven by the FPGA | SSD1312; an SSD1306 module was not tested and needs other start values. Must work at 3.3 V | author | recorded | The controller is an SSD1312, not the common SSD1306. |
| 5 | Relay module | one channel, blue relay; maker and type not recorded | 1 | 1 | Opens the line to the left motor whenever it is not driven | used with VCC of port 7 (5 V when the Servo supply terminal is not powered) and a 3.3 V signal | S to GPIO7; contacts COM and NO in series with M2 + | 5 V coil, closes with a 3.3 V high signal, contacts for at least the stall current of the motor; check the printed order of S, + and − before connecting | author | not recorded | The order of the + and − pins and the names of the contacts are not readable in the photos. |
| 6 | DC gear motor | yellow TT-type gear motor; maker not recorded | 2 | 2 | Drive the wheels: M1 right, M2 left | gear ratio and rated voltage not recorded | two wires each to the screw terminals M1, M2 | two equal motors for about 5 to 6 V, stall current below the limit of the controller (see its manual); the turning must be adjusted again | author | not recorded | No encoders. |
| 7 | Wheel with rubber tyre | yellow rim, fits the TT shaft; maker not recorded | 2 | 2 | Drive wheels | diameter not recorded | push fit on the motor shaft | two equal wheels for the motor shaft | author | not recorded | Distance between the wheels: about 160 mm (estimated from the video). |
| 8 | Caster wheel | small swivel caster; maker not recorded | 1 | 1 | Third support point | size not recorded | screwed to the lower plate | height that keeps the plate level | author | not recorded | One caster is visible in the photos; a second one at the other end cannot be excluded. |
| 9 | Robot chassis | three round acrylic plates; maker not recorded | 1 | 1 | Carries all modules | diameter not recorded | brass spacers | any stable chassis with two driven wheels | author | not recorded | Off-the-shelf parts, no own mechanical design. |
| 10 | Battery holder with switch | 4 x AA in series; maker not recorded | 1 | 1 | Supply of the motors and the controller; its switch is the physical power cut | VIN needs at least 5 V | two wires to VIN + and VIN − | 5 to 12 V according to the manual of the controller, with a switch within reach; the motors must allow the voltage | author | partly recorded | Voltage under load was not measured. |
| 11 | AA cells | chemistry not recorded | 4 | 4 | Energy for motors and controller |  | in item 10 | fresh alkaline cells (about 6 V); four NiMH cells give only about 4.8 V, below the 5 V that VIN needs | author | not recorded | Consumable. |
| 12 | Power bank | marked 'thinkplus', two USB-C ports marked '125W Max' and one USB-A port; model not recorded | 1 | 1 | Supply of the FPGA board | 5 V output is enough | USB cable to J6 of the EGo1 | any 5 V power bank that does not switch off at a small load | author | partly recorded | The high power rating is not needed. |
| 13 | USB cable | to USB-C (power bank to EGo1) | 1 | 1 | Supply; the same connector programs the board from a PC | plug at the power bank side not certain | J6 of the EGo1 | a data cable is needed for JTAG | author | partly recorded |  |
| 14 | USB-C data cable | not recorded | 1 | 1 | Programs the ESP32 (development only) |  | USB-C of the Romeo mini | must carry data | author | not recorded | Not connected during the runs. |
| 15 | Jumper wires, 2.54 mm | female-female | 7 | 7 | Connections EGo1 to Romeo (3) and EGo1 to OLED (4) | 10-20 cm | 2.54 mm pins |  | author | recorded | See WIRING.md, lines 1 to 7. |
| 16 | Jumper wires, relay | three on the control side, one from M2 + to the relay contact | 4 | 4 | Relay control and M2 + line |  | 2.54 mm pins, screw terminals | for the motor line better a stripped stranded wire in the screw terminal | author | partly recorded | Four is the smallest number that the photos show. The second contact is reached with the lead of the motor. |
| 17 | Spacers, nuts, screws | brass hexagonal spacers; size and number not recorded | 1 set | 1 set | Join the plates, hold the gyro |  |  | M3 is common for such plates; measure first | author | not recorded |  |

## Not used: possible later parts

| Part | Why |
|---|---|
| Wheel encoders | distance as a closed loop; also shows a wheel that does not turn |
| Motor connection without a separate relay, fixed wiring | removes the loose wires that caused at least one fault |
| One circuit board for display, sensor and connectors | mechanical reliability |
| An FPGA board of one's own with an XC7A35T or larger | the EGo1 was borrowed; the design must then be ported |

## Tools

PC with AMD Vivado 2026.1 (free licence is enough for this FPGA), ESP-IDF 6.1, Python 3, a C compiler; a phone for the videos.
