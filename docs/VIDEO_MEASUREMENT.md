# Measuring the robot from video

`tools/romeo_vision_v0.2` measures a filmed robot after the run. It is independent of the robot and not part of the control loop.

- `app.py`: window for single turns: choose start and end frame, box the robot, mark four floor points. The user interface and part of the comments are in Chinese.
- `batch/`: the automatic analysis of the 19 filmed runs. File names, picture areas and the board length are fixed in `analyse_floor.py`; adapt them to your own videos.
- `tests/`: synthetic videos with known angles and lengths.

Steps: align every frame to the first one with the floor texture, remove the perspective with a floor tile, find the board, track it, average the pauses, and compare three methods for the heading. Output: heading and position for every frame. Limits and uncertainty: [experiment report](results/EXPERIMENT_REPORT.md), section 3.
