# romeo_bridge — ESP32-C3 bridge between the FPGA Hack CPU and the Romeo robot

## What it does
- Receives 10-byte command frames from the FPGA on UART1 (115200 8N1), validates
  sync / type / CRC-8 / sequence, and executes STOP, DRIVE, ZERO, ARM, CLEAR_FAULT.
- Samples the BMI160 gyro at 100 Hz, calibrates the bias (200 still samples),
  integrates relative yaw (0.1 deg) and sends a 13-byte telemetry frame every 20 ms.
- Drives M1/M2 (PWM + DIR) and the M2 relay, with a 100 ms relay settle and a
  100 ms direction-change pause.
- Enforces independent safety: 200 ms command lease, 30 ms IMU staleness,
  2 s maximum motion per ARM, BOOT-button local stop, latched faults.

Frame formats, flags and fault codes: `docs/ROBOT_LINK_SPEC.md`.

## Role boundary
The Hack program on the FPGA picks the direction and duty, reads yaw, and decides
when a turn should normally STOP. This firmware never decides a stop angle. It only
carries out validated commands, and it removes motion permission when there is a
fault, a timeout or a local stop.

## Layout
| file | purpose |
|---|---|
| `main/bridge_core.[ch]` | all logic, pure C99 (also used in host tests and as `bridge_core.dll`) |
| `main/ftnm_link_defs.h` | generated constants (do not edit) |
| `main/imu_bmi160.[ch]` | BMI160 init/read (reused from B004) |
| `main/motor.[ch]` | PWM/DIR/relay (reused from romeo_hw_check_v2) |
| `main/main.c` | tasks: 5 ms control, 10 ms IMU, 20 ms telemetry, 100 ms USB CSV log |
| `test/host_test.c`, `test/run_host_tests.py` | host unit tests |

## Host tests (verified on this PC)
```
python firmware/romeo_bridge/test/run_host_tests.py
```
This builds with `gcc -std=c99 -Wall -Wextra -Wpedantic -Werror -O2`, runs the tests,
and builds `build/firmware/bridge_core.dll`. The report goes to
`artifacts/firmware/host_test_report.txt`.

## Build / flash with ESP-IDF (NOT YET EXECUTED — ESP-IDF is not installed here)
```
cd firmware/romeo_bridge
idf.py set-target esp32c3
idf.py build
idf.py -p COMx flash monitor      # Ctrl+] exits the monitor
```
The USB console prints a CSV line every 100 ms:
`t_us,seq,flags,fault,yaw_0p1,rate_0p1,cmd_m1,cmd_m2,out_m1,out_m2,relay,rx_good,rx_bad`.

## First-run safety checklist
- [ ] Motors disconnected, or wheels lifted off the bench, for every first run.
- [ ] The battery/VIN switch is within reach. BOOT is a local stop, **not** a certified emergency stop.
- [ ] Do **not** flash B004 on this robot: it drives GPIO7 as a lamp, and GPIO7 is the M2 relay here.
- [ ] Before connecting the FPGA, check the UART pins (TX=GPIO21, RX=GPIO20 are **candidates**), the 3.3 V levels and a common GND. Do not connect the 5 V pin.
- [ ] Do the hand-rotation sign test first. Set `cfg.yaw_sign` in `main.c` if CCW reads negative.
- [ ] Check that M1/M2 forward levels and the left/right mapping match with the wheels lifted.
- [ ] Keep the robot still for about 2 s after reset (calibration). The green LED means calibrated with no fault; the red LED means a fault.
- [ ] To authorise: hold BOOT for at least 1 s with no motion, then release. The token is valid for 10 s and allows one ARM or one CLEAR_FAULT.

## Verified vs unverified
Verified (host only):
- CRC-8 and all golden frames in `spec/protocol_vectors_v0.1.txt` (commands and telemetry).
- Parser, calibration, yaw integration, command acceptance, all safety faults, and relay/direction timing (see `test/host_test.c`).
- `bridge_core.dll` builds.
- `main.c`, `motor.c` and `imu_bmi160.c` pass a gcc syntax check against stub headers only.

Unverified:
- An ESP-IDF compile. API details such as the `uart_set_pin` prototype may need small fixes.
- Anything on real hardware: UART pins GPIO20/21, relay timing, motor directions, yaw sign, BMI160 on this unit, and task timing.
