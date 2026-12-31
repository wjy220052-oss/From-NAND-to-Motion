# Robot link & MMIO specification (v1.0)

> GENERATED from spec/robot_link.json by tools/gen_spec.py - DO NOT EDIT. Status: v1.0 design. Derived from Romeo AGENT_HANDOFF proposal v0.1 (frames, CRC, ops, flags, faults unchanged; reference/protocol_vectors.txt still valid). Electrical/pin parameters NOT verified.

## Memory-mapped registers (Hack data addresses)

| name | addr (dec) | addr (hex) | access | meaning |
|---|---|---|---|---|
| `KBD` | 24576 | 0x6000 | R | standard Hack keyboard address, always 0 (no keyboard) |
| `LED` | 24577 | 0x6001 | RW | 16 board LEDs, bit i = LED i; cleared by reset |
| `SW` | 24578 | 0x6002 | R | {DIP[7:0], SW[7:0]} |
| `SEG` | 24579 | 0x6003 | RW | right 4 digits of the 7-segment display (hex); cleared by reset |
| `BTN` | 24580 | 0x6004 | R | bit0 S4(reset) bit1 S0 bit2 S1 bit3 S2 bit4 S3, debounced |
| `TICK` | 24581 | 0x6005 | R | free-running millisecond counter, wraps at 65536 |
| `ROBOT_OP` | 24592 | 0x6010 | RW | next command opcode (low 8 bits), see ops |
| `ROBOT_M1` | 24593 | 0x6011 | RW | next command M1 signed duty |
| `ROBOT_M2` | 24594 | 0x6012 | RW | next command M2 signed duty |
| `ROBOT_SEND` | 24595 | 0x6013 | RW | write any value: send one command frame {OP,M1,M2} with a new sequence number (dropped + TX_OVERRUN if TX busy). Read: sequence number of the last frame sent |
| `ROBOT_STATUS` | 24596 | 0x6014 | R | link status bits, see status_bits |
| `ROBOT_FLAGS` | 24597 | 0x6015 | R | snapshot: low 8 = ESP flags (flag_bits), high 8 = ESP fault code (faults) |
| `ROBOT_YAW` | 24598 | 0x6016 | R | snapshot: relative yaw, signed, 0.1 deg/LSB, CCW positive (sign to be confirmed on the real robot) |
| `ROBOT_GZ` | 24599 | 0x6017 | R | snapshot: yaw rate, signed, 0.1 deg/s per LSB |
| `ROBOT_SAMPLE` | 24600 | 0x6018 | R | snapshot: ESP IMU sample sequence number (wraps) |
| `ROBOT_ACK` | 24601 | 0x6019 | R | snapshot: sequence number of the last command the ESP processed (low 8 bits) |
| `ROBOT_SNAP` | 24602 | 0x601A | W | write any value: copy the newest valid telemetry frame into the snapshot registers atomically; clears RX_NEW, RX_ERR, TX_OVERRUN |
| `ROBOT_AGE` | 24603 | 0x601B | R | milliseconds since the newest valid telemetry frame (saturates at 32767; 32767 also = never received) |
| `ROBOT_RXOK` | 24604 | 0x601C | R | count of valid telemetry frames received (wraps) |
| `ROBOT_RXBAD` | 24605 | 0x601D | R | count of rejected frames: CRC, type, UART framing or half-frame timeout (wraps) |

Addresses 0x6006–0x600F and 0x601E–0x7FFF read 0, writes ignored. Reads never have side effects.

## ROBOT_STATUS bits

| bit | name | meaning |
|---|---|---|
| 0 | TX_BUSY | a command frame is being transmitted |
| 1 | RX_FRESH | a valid telemetry frame arrived less than rx_fresh_ms ago |
| 2 | RX_NEW | a valid frame newer than the current snapshot is waiting |
| 3 | RX_ERR | sticky: a frame was rejected since the last snapshot |
| 4 | TX_OVERRUN | sticky: a SEND was dropped because TX was busy |
| 5 | RX_EVER | at least one valid telemetry frame since reset |

## Command ops

| op | name |
|---|---|
| 0 | STOP |
| 1 | DRIVE |
| 2 | ZERO |
| 3 | ARM |
| 4 | CLEAR_FAULT |

## ESP flag bits (ROBOT_FLAGS low byte)

| bit | name |
|---|---|
| 0 | IMU_VALID |
| 1 | CAL_OK |
| 2 | ARMED |
| 3 | MOTOR_ACTIVE |
| 4 | RELAY_ON |
| 5 | FAULT_LATCHED |
| 6 | ACK_OK |
| 7 | OLED_OK |

## Fault codes (ROBOT_FLAGS high byte)

| code | name |
|---|---|
| 0 | NONE |
| 1 | COMM_TIMEOUT |
| 2 | IMU_FAULT |
| 3 | CAL_REJECTED |
| 4 | MOTOR_ERROR |
| 5 | LOCAL_STOP |
| 6 | MOTION_TIME_LIMIT |
| 7 | PROTOCOL |
| 8 | ANGLE_OVERFLOW |

## Hack program stop reasons (turn program `reason` variable, LED[3:0])

| code | name |
|---|---|
| 0 | NONE |
| 1 | TARGET_REACHED |
| 2 | LINK_STALE |
| 3 | SENSOR_INVALID |
| 4 | ESP_FAULT |
| 5 | HACK_TIMEOUT |
| 6 | ZERO_FAILED |
| 7 | SAMPLE_FROZEN |

## Frames (little-endian, two's complement)

- command, FPGA→ESP, 10 bytes: `A5 5A | TYPE=01 | SEQ | OP | M1 lo hi | M2 lo hi | CRC(bytes 2..8)`
- telemetry, ESP→FPGA, 13 bytes: `5A A5 | TYPE=81 | ACK_SEQ | FLAGS | YAW lo hi | GZ lo hi | SAMPLE lo hi | FAULT | CRC(bytes 2..11)`
- CRC: CRC-8/SMBUS poly 0x07, init 0, no reflection; CRC('123456789') = 0xF4
- UART 115200 8N1, idle high

## Timing (ms)

| item | value |
|---|---|
| telemetry_period | 20 |
| rx_fresh | 100 |
| half_frame_timeout | 20 |
| esp_command_lease | 200 |
| esp_imu_stale | 30 |
| esp_max_motion | 2000 |
| esp_motion_rest | 300 |
| esp_arm_session | 30000 |
| imu_period | 10 |

## Responsibilities

- **Hack program (FPGA)**: chooses target, direction and duty, compares yaw with the target, decides normal STOP.
- **Link RTL**: serialises commands, validates telemetry (sync, type, CRC, framing, half-frame timeout), atomic snapshot, freshness/age. No control logic, never re-sends commands on its own.
- **ESP32 bridge**: BMI160 sampling, bias calibration, yaw integration, PWM/DIR/relay, independent safety (lease timeout, IMU stale, max motion time, local stop). It never decides a normal stop angle.

Motor sign convention (H05 E-20261219-11: M1 right, M2 left): turn CCW = M1 +1, M2 -1.
