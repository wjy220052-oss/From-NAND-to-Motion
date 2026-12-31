# Safety

This is a light robot, but it moves without a remote control.

| Protection | Where | Limit | Seen in a real run? |
|---|---|---|---|
| Start only after a button was held for 1 s; one run; 30 s | ESP32 | | yes |
| Duty limit | ESP32 | 160 of 255 | simulation, unit tests |
| Stop if commands stop | ESP32 | 0.2 s | simulation, unit tests |
| Stop if the gyro fails | ESP32 | 30 ms without a valid value | simulation, unit tests |
| Stop if the motors run without a pause | ESP32 | 2 s | yes |
| Button stops the robot while it moves | ESP32 | | simulation, unit tests |
| Off course in a straight leg | FPGA program | 30° | yes, three times |
| Battery switch | hardware | cuts motors and controller | yes |

**The ESP32 limits do not depend on the program in the FPGA.** A fault stays latched until the button is held.

- The button is not an emergency stop. Keep the battery switch within reach.
- First run with the wheels lifted. Clear floor, at least 1 m x 1 m.
- **A robot that turns correctly can still have a dead wheel**; the next straight leg then stops with OFF COURSE.
- The relay opens only the line of the left motor. It is not a main switch.
