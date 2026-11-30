# Development

## Environments

There are three Python environments. Do not mix them.

| Where | Python | Used for | Path |
| --- | --- | --- | --- |
| Workstation | 3.11 (conda `ur5e-vision-teleop`) | Camera, hands, real-robot sender, tests | `~/miniforge3/envs/ur5e-vision-teleop` |
| Workstation | 3.12 (Isaac venv) | Simulation only | `~/.local/share/isaac/current/.venv` |
| segbot | 2.7 (ROS Melodic) | `robot/` | system Python |

## Install (workstation)

```bash
conda env create -f environment.yml          # first time only
conda activate ur5e-vision-teleop
uv pip install --python "$(which python)" -r requirements/teleop-linux-py311.lock.txt
uv pip install --python "$(which python)" --no-deps -e .
# ROS 1 client for the real robot, from the ROS Python wheel index:
#   rospy==1.15.11  std-msgs==0.5.13.post0
curl -L -o models/hand_landmarker.task \
  https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task
```

segbot needs `numpy` and the `monotonic` package (both are installed).

Rebuild the lock file, keeping the current versions:

```bash
uv pip compile pyproject.toml --extra dev --extra camera --extra perception \
  --python "$(which python)" --constraint requirements/teleop-linux-py311.lock.txt \
  -o requirements/teleop-linux-py311.lock.txt
```

## Check the hardware without the robot

```bash
python -m vision_teleop.camera                        # list cameras
python -m vision_teleop.camera --capture 60 --preview
python -m vision_teleop.hands                         # hand detection preview, q to stop
```

## Tests

```bash
python -m pytest -q          # offline: no camera, ROS or robot needed
python -m ruff check .
```

| Test file | Covers |
| --- | --- |
| `test_servo_math.py` | UR5e Jacobian, OPEN/FIST servo convergence, speed and acceleration limits |
| `test_segbot_receiver.py` | Servo loop and target checks with stub ROS and a simulated controller |
| `test_real_robot.py` | Workstation target mapping and pose freshness |
| `test_smoothing.py` | Palm filter |
| `test_simulation_stream.py` | Hand selection, ZeroMQ messages, Isaac timeouts |
| `isaac_acceptance.py` | Isaac only; see [simulation.md](simulation.md) |

The tests do not prove the real robot is safe. Always start a new version in preview mode.

## Code rules

- `robot/` runs on Python 2.7: no f-strings, no `@`, keep `from __future__` imports. Ruff skips
  its Python 3 style rules there.
- `robot/` and `src/` are deployed separately. Topic names (`/ur5e_teleop/`) and the 200 ms
  timeout are defined on both sides. Change both together.
- Keep math free of ROS (`servo_math.py`, `pose_control.py`, `smoothing.py`) so it can be tested here.
- Put the main idea of each module in its docstring. Keep docs short and current; remove what
  is no longer true instead of adding history.
