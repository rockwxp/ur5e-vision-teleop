# Development

How to change the code. What the components do is in [how_it_works.md](how_it_works.md).

## Code map

```
src/vision_teleop/                 Workstation
  real_robot.py                    Entry point. Sender: ROS node ur5e_hand_targets, HandSender
  camera.py                        Camera: RealSense capture, pixel_to_point
  hands.py                         Hand tracker: HandTracker, shape, palm XYZ, hand selection, preview
  smoothing.py                     Palm filter: PalmFilter (One Euro + jump guard)
  pose_control.py                  Motion mapper: RightHandPoseControl, amplitude constants
  simulation/                      Isaac Sim only, see simulation.md
robot/                             segbot. Copy the whole folder after any change
  segbot_receiver.py               Entry point: ROS node ur5e_teleop_receiver, options,
                                   pose publisher, HandEGripper
  target_inbox.py                  Target inbox: TargetInbox, target parsing
  arm_servo.py                     Arm servo, default: ArmServo (own Jacobian, MoveIt checks)
  moveit_servo_arm.py              Arm servo, trial: MoveItServoArm (twist to MoveIt Servo)
  moveit_servo.launch              MoveIt Servo and robot_state_publisher settings
  servo_math.py                    UR5e kinematics, GraspServo limits, trajectory points. No ROS
tests/                             Offline tests
scripts/run_isaac_teleop.sh        Simulation launcher
models/hand_landmarker.task        MediaPipe hand model (downloaded, not in git)
models/ur5e_isaac/                 UR5e files for Isaac
```

## Environments and dependencies

| Machine | Python | Path | Runs |
| --- | --- | --- | --- |
| Workstation | 3.11, conda `ur5e-vision-teleop` | `~/miniforge3/envs/ur5e-vision-teleop` | `src/vision_teleop/`, tests, ruff |
| Workstation | 3.12, Isaac venv | `~/.local/share/isaac/current/.venv` | `src/vision_teleop/simulation/` only |
| segbot | 2.7, system Python of ROS Melodic | — | `robot/` |

Workstation packages are pinned in `requirements/teleop-linux-py311.lock.txt`. The main ones:

| Package | Version | Used by |
| --- | --- | --- |
| `pyrealsense2` | 2.58.4 | Camera |
| `mediapipe` | 0.10.35 | Hand tracker |
| `opencv-contrib-python` | 4.14 | Preview window, rotation conversions |
| `numpy` | 2.4 | Everything |
| `rospy`, `std-msgs` | 1.15.11, 0.5.13.post0 | Sender (installed separately, not in the lock file) |
| `pyzmq`, `PyYAML` | 27.2, 6.0 | Simulation only |
| `pytest`, `ruff` | — | Tests and lint |

segbot uses ROS Melodic, MoveIt, `ur_robot_driver`, `robotiq_2f_gripper_control`, `numpy` and
`monotonic`. All are installed there.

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

## Workflow

```bash
cd ~/workspace/ur5e-vision-teleop
conda activate ur5e-vision-teleop
python -m pytest -q          # offline: no camera, ROS or robot needed
python -m ruff check .
```

1. Change one thing. Run the tests and ruff.
2. If `robot/` changed: copy it to segbot ([real_robot.md](real_robot.md#run) step 2), then run
   the segbot program once without `--enable-*` before enabling motion.
3. Commit.

Check the camera and hand tracker without the robot:

```bash
python -m vision_teleop.camera                        # list cameras
python -m vision_teleop.camera --capture 60 --preview
python -m vision_teleop.hands                         # hand preview, q to stop
```

## Where to change what

| To change | Edit |
| --- | --- |
| Amplitude, speed, smoothing, servo gains | See the tuning table in [real_robot.md](real_robot.md#tuning-amplitude-and-speed); keep it current |
| Gesture thresholds | `OPEN_MIN_ANGLE`, `FIST_MAX_ANGLE` in `hands.py` |
| Which hand does what | `select_control_hand`, `select_gripper_closure` in `hands.py` |
| A topic, a message field or the 200 ms timeout | `real_robot.py` and `robot/` together |
| Safety limits of the options | `parse_arguments` in `segbot_receiver.py` (say so in the commit) |

## Tests

| File | Covers |
| --- | --- |
| `test_servo_math.py` | UR5e Jacobian, OPEN/FIST servo convergence, speed and acceleration limits |
| `test_segbot_receiver.py` | Target checks, servo loop with stub ROS and a simulated controller |
| `test_moveit_servo_arm.py` | MoveIt Servo backend: OPEN, FIST about the grasp point, timeout, old tf |
| `test_real_robot.py` | Hand motion messages, and that segbot motion follows the hand wherever it anchors |
| `test_smoothing.py` | Palm filter |
| `test_simulation_stream.py` | Simulation link |
| `isaac_acceptance.py` | Isaac only, see [simulation.md](simulation.md) |

Passing tests do not prove the real robot is safe.

## Code rules

- `robot/` runs on Python 2.7: no f-strings, no `@`, no type hints; keep the `from __future__`
  imports. Ruff skips its Python 3 style rules there.
- Keep the math free of ROS (`servo_math.py`, `pose_control.py`, `smoothing.py`).
- Never relax a target check, timeout or speed limit without saying so in the commit.
- Put each module's main idea in its docstring. Keep docs short and current: remove what is no
  longer true instead of adding history.

## Rebuild the lock file

```bash
uv pip compile pyproject.toml --extra dev --extra camera --extra perception \
  --python "$(which python)" --constraint requirements/teleop-linux-py311.lock.txt \
  -o requirements/teleop-linux-py311.lock.txt
```
