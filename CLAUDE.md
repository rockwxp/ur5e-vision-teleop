# ur5e-vision-teleop

Hand-tracking teleoperation of a real UR5e and Robotiq Hand-E. The workstation (`src/`) reads
a RealSense camera and sends targets over ROS 1; segbot (`robot/`) checks them and moves the robot.
Start with `README.md`; details are in `docs/` (real_robot, how_it_works, development, simulation).

## Commands (workstation)

```bash
~/miniforge3/envs/ur5e-vision-teleop/bin/python -m pytest -q   # offline, no hardware needed
~/miniforge3/envs/ur5e-vision-teleop/bin/python -m ruff check .
```

The base conda Python has no pytest. The Isaac venv is for simulation only.

## Code rules

- `robot/` runs on segbot with Python 2.7 and ROS Melodic: no f-strings, no `@`, no type
  hints; keep the `from __future__` imports. It cannot be run here, only tested with stubs.
- `robot/` and `src/` deploy separately. Topic names (`/ur5e_teleop/`), message fields and
  the 200 ms timeout exist on both sides: change both together.
- Keep math free of ROS (`servo_math.py`, `pose_control.py`, `smoothing.py`) so it stays testable.
- Motion amplitude and speed settings are listed in `docs/real_robot.md` ("Tuning amplitude
  and speed"). Update that table when one of them changes.

## Real robot

- This code moves real hardware. Never relax the target checks, timeouts or speed limits
  without saying so explicitly.
- I run everything on segbot myself (`ssh test@10.66.171.191`); there is no key access from
  here. After a change in `robot/`, tell me to copy the whole folder:
  `scp robot/*.py test@10.66.171.191:~/ur5e-vision-teleop/robot/`.
- Passing offline tests do not prove the robot is safe. New versions start in preview mode.

Learning notes and exercises go to ../robotics-ai-notes, never into this repo.
