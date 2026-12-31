# Known problems and limits

1. **Second run without power-off (version `final_demo`).** The CPU reset does not clear the memory, and the compiler writes only initial values other than zero. After a square, or after a run that was stopped, the next run can start with an old target heading and stop at once. **Power the FPGA board off and on between runs**; a configuration that was only loaded over USB must then be loaded again. Corrected in `final_demo2`, which has not run on the robot.
2. **Switches are read once, when the CPU starts (version `final_demo`).** A later change is ignored without a message until the next start. Corrected in `final_demo2`.
3. **Right side sometimes does not move forward.** Cause unknown (terminal, wire, motor or driver). A separate loose wire at the relay of the left motor was found and repaired.
4. **Distance is not measured.** Legs are timed; their length depends on battery and floor.
5. **The gyro reads about 0.9 % too little** compared with the camera.
6. **One wheel can finish a turn.** The program does not notice this until the next straight leg.
7. **The relay opens at the same moment as the motor signal goes to zero.** This may wear its contacts.
8. **No log on the robot.** The firmware prints values over USB only.
9. **Old remarks in source files.** Some comments ("not yet compiled", "candidate pins") were written before the hardware tests and were left as they are, so that the files stay identical to the tested version.
10. **Other boards:** the pin constraints, clock and reset fit the EGo1 only, and the design needs 28 block RAM tiles of 36 Kbit.
