# Development

## Environments

Three Python environments. Do not mix them.

| Machine | Python | Path | Runs |
| --- | --- | --- | --- |
| Workstation | 3.11, conda `ur5e-vision-teleop` | `~/miniforge3/envs/ur5e-vision-teleop` | `src/vision_teleop/`, tests, ruff |
| Workstation | 3.12, Isaac venv | `~/.local/share/isaac/current/.venv` | `src/vision_teleop/simulation/` only |
| segbot | 2.7, ROS Melodic system Python | — | `robot/` |

## Install (workstation, once)

```bash
cd ~/workspace/ur5e-vision-teleop
conda env create -f environment.yml
conda activate ur5e-vision-teleop
uv pip install --python "$(which python)" -r requirements/teleop-linux-py311.lock.txt
uv pip install --python "$(which python)" --no-deps -e .
uv pip install --python "$(which python)" --extra-index-url https://rospypi.github.io/simple/ \
  rospy==1.15.11 std-msgs==0.5.13.post0
curl -L -o models/hand_landmarker.task \
  https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task
```

segbot already has everything `robot/` needs (ROS Melodic, MoveIt, the UR and Robotiq drivers,
`numpy`, `monotonic`).

## Daily workflow

```bash
cd ~/workspace/ur5e-vision-teleop
conda activate ur5e-vision-teleop
python -m pytest -q          # offline: no camera, ROS or robot needed
python -m ruff check .
```

1. Change one thing. Run the tests and ruff.
2. If `robot/` changed, copy it to segbot (real-robot step 2) and run the receiver once in
   preview mode (no `--enable-*`) before enabling motion.
3. Commit.

Check the camera and hand detection without the robot:

```bash
python -m vision_teleop.camera                        # list cameras
python -m vision_teleop.camera --capture 60 --preview
python -m vision_teleop.hands                         # hand preview, q to stop
```

## Where to change what

| To change | Edit |
| --- | --- |
| Amplitude (how far the arm moves per hand movement) | `pose_control.py`, `FIST_GAIN` in `real_robot.py` |
| Speed and acceleration | Receiver options on segbot (no code change) |
| Gesture thresholds (OPEN/FIST) | `OPEN_MIN_ANGLE`, `FIST_MAX_ANGLE` in `hands.py` |
| Palm smoothing | `PalmFilter` defaults in `smoothing.py` |
| Grasp point | `--grasp-offset` on segbot |
| A topic, a message field or the 200 ms timeout | Both `real_robot.py` and `robot/` |

After an amplitude or speed change, update the tuning table in [real_robot.md](real_robot.md).

## Tests

| File | Covers |
| --- | --- |
| `test_servo_math.py` | UR5e Jacobian, OPEN/FIST servo convergence, speed and acceleration limits |
| `test_segbot_receiver.py` | Target checks, clock sync, servo loop with stub ROS and a simulated controller |
| `test_real_robot.py` | Workstation target mapping and pose freshness |
| `test_smoothing.py` | Palm filter |
| `test_simulation_stream.py` | Simulation link: hand selection, ZeroMQ messages, timeouts |
| `isaac_acceptance.py` | Isaac only; see [simulation.md](simulation.md) |

Passing tests do not prove the real robot is safe.

## Code rules

- `robot/` runs on Python 2.7: no f-strings, no `@`, no type hints; keep the `from __future__`
  imports. Ruff skips its Python 3 style rules there.
- Keep math free of ROS (`servo_math.py`, `pose_control.py`, `smoothing.py`).
- Never relax a target check, timeout or speed limit without saying so in the commit.
- Put each module's main idea in its docstring. Keep docs short and current: remove what is no
  longer true instead of adding history.

## Rebuild the lock file

```bash
uv pip compile pyproject.toml --extra dev --extra camera --extra perception \
  --python "$(which python)" --constraint requirements/teleop-linux-py311.lock.txt \
  -o requirements/teleop-linux-py311.lock.txt
```
