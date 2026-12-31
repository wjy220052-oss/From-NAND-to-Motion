# What was checked, and how

These are the results of the author with the complete project. The lines on machine code, closed loop, CPU and FPGA build cannot be repeated with the public files alone ([COURSE_PARTS.md](COURSE_PARTS.md)).

| Level | What | Result |
|---|---|---|
| Software tests | compiler, code sharing, assembler, firmware core (host tests) | pass |
| Verilog simulation | CPU instruction by instruction against a reference model; link; display driver; complete board running one straight leg | pass |
| Closed-loop simulation | released machine code + firmware core + simple wheel model: 36 cases (`final_demo`), 42 cases (`final_demo2`), with faults | pass |
| FPGA build | timing met (+1.296 ns), no design rule violations; ROM content equals the machine code | pass |
| **Real robot** | `v11_motion_final_demo`: letter N, square, straight leg, turns | 19 filmed runs, 15 finished, 4 stopped by protection |
| Not checked on the robot | `final_demo2`; stop by button while moving; stop after loss of commands or gyro | only simulation and unit tests |

Accuracy was measured from video, see [results](results/EXPERIMENT_REPORT.md). Simulation results are never quoted as measurements, and passed simulations (also the 42 cases of `final_demo2`) are no safety approval for real hardware.
