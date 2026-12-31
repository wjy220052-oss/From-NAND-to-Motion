# Data dictionary

All files are UTF-8 CSV with a header line, decimal point, comma separated. **An empty cell means "not available"; nothing was filled in.** Angles in degrees, counter-clockwise positive. Lengths in millimetres at the floor. Times in seconds from the first frame of the clip.

**Source types:** C = camera (measured from video), G = gyro value of the robot, read from its display, P = program source, D = derived by `analysis/recompute_metrics.py`, I = inferred.

## runs.csv: one line per filmed run

| Column | Type | Meaning |
|---|---|---|
| session | | A, B, C in the order of recording |
| label | | name used in the report: N, NS, SQ, T, L, X + number |
| run_id | | name of the clip in the project. The digits come from file names given by the author and do **not** tell the program |
| program | C | program recognised from the motion |
| steps_seen | C | F forward, R right turn, L left turn, in order |
| result | C | `complete`, `OFF_COURSE` (program, stop code 8 on the status lights), `ESP32_MOTION_LIMIT` (fault 6 on the display) |
| frames, fps | C | length and rate of the clip |
| travel_direction_deg | C | direction of travel at heading 0 in the axes of `frames/`; 0 = +y |
| enlargement | C | apparent enlargement of the board above the floor plane, already removed from all lengths |
| end_offset_mm | C, D | letter N: distance between the real and the ideal end point; the size of the ideal shape is the mean measured leg |
| start_end_gap_mm | C | square: distance between start and end |

## steps.csv: one line per program step

| Column | Type | Meaning |
|---|---|---|
| step, action | C | number in the run; `forward`, `turn_left`, `turn_right` |
| target_heading_deg | P | heading the program wants after this step |
| start_s, end_s, start_frame, end_frame | C | first and last movement of the step |
| finished | C | False: the step was cut off by a protection |
| heading_uncertainty_deg | C | largest difference between three measuring methods, combined with 0.5° |
| length_uncertainty_mm | C | 1.3 % of the length combined with 1.5 mm |
| robot_display_deg | G | heading shown by the robot after the step, read from the video |
| robot_display_grade | G | A = read without using the camera value; B = only unambiguous within ±6° of the camera value. B is not used for results |

## frames/<label>.csv: one line per video frame

| Column | Type | Meaning |
|---|---|---|
| frame, t_s | C | number and time |
| heading_deg | C | heading relative to the first frame, not smoothed |
| axle_x_mm, axle_y_mm | C | position of the rotation centre between the wheels relative to its rest position before the first step |
| tracked_points, residual_px | C | quality of the optical flow |

## derived_turns.csv, derived_legs.csv (made by the script)

| Column | Type | Meaning |
|---|---|---|
| turn_deg | P | angle commanded by this step |
| coarse_heading_deg, final_heading_deg | D | heading after the coarse part, heading at rest |
| coarse_error_deg, final_error_deg | D | the two headings minus the target |
| hold | I | heading hold on or off. Off is known only from file names (L1-L3) |
| length_mm, sideways_mm | D | distance between the rest positions; its part across the wanted direction, right positive |
| heading_error_deg, swing_deg | D | error at rest; largest absolute error on the way |
| right_M1_start_delay_ms, left_M2_start_delay_ms | D | time after the first moving wheel until this wheel exceeds 60 mm/s; empty = never |
| right_M1_speed_mm_s, left_M2_speed_mm_s | D | **video-estimated wheel speed**, mean from 0.35 s after the start. Assumes 80 mm half track |
| right_M1_speed_per_duty, left_M2_speed_per_duty | D, I | the same divided by the duty that the program rules give for the measured heading. The duty itself was not recorded |
| wheel_flag | D | wheel marked as late (130 ms or more), slow (below 60 % of its median) or not driving |

## cal4_camera_check.csv

Eight turns in two recordings, results of the program Romeo Vision copied value by value. `camera_turn_deg` turned angle (direct comparison of first and last frame), `optical_flow_turn_deg` second method, `status` OK or WARN. The original result folder no longer exists; the values come from the working log of the project.

## baseline_2026-12-25.csv

Fifteen turns of the first version. `settled_imu_deg` is the **gyro** heading on the robot's display, typed by the author. No camera values exist.

## metrics.csv, metrics.json

Every number quoted in the report: name, value, unit, sample size `n`, and the selection it was computed from.

## Where the raw data are

The videos show a private room and are not published. `original_sha256.txt` in the project lists their checksums. Processing: `tools/romeo_vision_v0.2/batch` (stabilising, tracking, measuring), then `export_dataset.py`.
