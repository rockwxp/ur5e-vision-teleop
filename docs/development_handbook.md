# UR5e Visual Teleoperation: Development Handbook

Updated: 2026-10-09

## 1. Purpose and work agreement

This handbook is the only project document for design, procedures, and test results.
The README contains the project purpose and a link to this handbook.
Git contains the revision history.

The first objective is stable manual control of the UR5e arm and the Hand-E gripper.
Camera input provides hand measurements.
The operator selects the motion mode and controls movement.
Data collection, training, and policy deployment are later stages.

The project contains only an empty Python package at this stage.
Camera checks used temporary commands.
No camera module, hand detector, control module, or test suite exists.

### Work procedure

1. Explain the problem in the chat.
2. Show the proposed file list in the chat.
3. Explain the changes, their effects, and the test procedure.
4. Get user approval before a file creation, change, deletion, or dependency change.
5. Implement only the approved change.
6. Run the applicable checks.
7. Record the results in this handbook within the approved scope.

Each development step adds one small capability.
Permanent modules and fixed test commands replace repeated temporary scripts.
An absent module is a design proposal, not an implementation.

All project text uses English.
Technical text follows ASD-STE100 word, sentence, and procedure rules.
Code identifiers, commands, product names, and mathematical symbols retain their technical forms.
Chat explanations can use Chinese.

## 2. Terms and operator controls

| Term | Meaning |
|---|---|
| TCP | Tool center point: the point on the tool that the arm controls |
| Pose | Position and orientation together |
| Frame | One image, or a named coordinate system; each field specifies which meaning applies |
| Target | A requested position, orientation, or gripper state |
| Reference | The motion command for the current control cycle |
| Feedback | The device state that the system reads |
| Anchor | The hand position and actual TCP pose at the start of a mode |
| Backend | The module that communicates with a simulated or physical device |

| Operator input | Required result |
|---|---|
| Left hand open | Request gripper OPEN |
| Left hand closed | Request gripper CLOSE |
| Right hand open and moved | Change TCP XYZ; keep the anchored orientation |
| Right hand closed and moved | Change TCP orientation; keep the anchored position |
| Both hands closed | Valid input; no exit request |

The operator moves the right hand to control both modes.
The operator does not turn the palm to command orientation.
The two right-hand modes are mutually exclusive.
Roll, pitch, and yaw describe orientation; they are not arm joint angles.

### Required stop and hold behavior

| Condition | Required behavior |
|---|---|
| Mode change | Stop, confirm the stop, and set a new anchor |
| First target after an anchor | Keep the actual TCP pose; no position or orientation step |
| Right hand lost, uncertain, or stale | Stop arm motion and discard the old anchor |
| Right hand returns | Require explicit enable before motion resumes |
| Left hand lost or uncertain | Keep the gripper state; do not send a new request |
| Global enable off | Stop arm motion; block new arm and gripper commands |
| Device fault or stale feedback | Stop and block motion; do not reset the fault automatically |
| Program exit | Stop and close connections; do not move home or open the gripper automatically |

A right-hand fault can hold only the arm while global enable remains on.
A valid left-hand command can still operate the gripper in that condition.
A global fault blocks both channels.
The interface must show the difference.

## 3. Current repository and environment

Repository: `git@github.com:rockwxp/ur5e-vision-teleop.git`

Local path: `/home/xiaopeng/workspace/ur5e-vision-teleop`

The last confirmed package commit is `7794479`.
The user confirmed its push to GitHub.
The camera dependency changes are not yet committed.

```text
ur5e-vision-teleop/
  .gitignore
  README.md
  environment.yml
  pyproject.toml
  docs/
    development_handbook.md
  requirements/
    teleop-linux-py311.lock.txt
  src/
    vision_teleop/
      __init__.py
```

This tree shows maintained files, not Git internals or generated files.
Future modules appear only after approval.

| File or tool | Responsibility |
|---|---|
| Git / GitHub | Local revision history / remote repository |
| Conda / environment.yml | Python interpreter and base environment tools |
| uv / pyproject.toml | Python package resolution / direct dependency declarations |
| requirements/*.lock.txt | Exact resolved Python package versions |
| src/vision_teleop/ | Project source code |
| *.egg-info/ | Generated package metadata: name, version, dependencies, and file list |
| __pycache__/ | Generated Python bytecode cache |

The `.gitignore` excludes package metadata and caches.
These files are not source code.
An editable installation can create `.egg-info` under `src`.
Manual deletion can leave incomplete package metadata.

### Confirmed environment

| Item | Value |
|---|---|
| Operating system | Ubuntu 24.04.5 LTS, x86_64 |
| Conda environment | ur5e-vision-teleop |
| Python | 3.11.16 |
| Python executable | /home/xiaopeng/miniforge3/envs/ur5e-vision-teleop/bin/python |
| uv | 0.11.21 |
| Package name / import name | ur5e-vision-teleop / vision_teleop |
| Package version | 0.1.0 |

Conda provides one runtime environment.
uv installs Python packages into that environment.
There is no project `.venv`.
`uv run` and `uv sync` are outside this environment procedure.

### Environment check procedure

1. Open the repository directory.

   ```bash
   cd /home/xiaopeng/workspace/ur5e-vision-teleop
   ```

2. Activate the project environment.

   ```bash
   conda activate ur5e-vision-teleop
   ```

3. Check the interpreter path.

   ```bash
   which python
   ```

4. If the path differs from the confirmed path, stop before an installation.

The command `--python "$(which python)"` selects the interpreter active at that moment.
It does not select the project environment automatically.
A previous installation in `base` was removed.
The correct environment then passed the dependency and package import checks.

### Dependency groups

| Group | Packages | Use |
|---|---|---|
| Core | numpy, PyYAML | Arrays and later YAML configuration |
| dev | pytest, ruff | Automated tests and code checks |
| camera | pyrealsense2 | RealSense device access |
| perception | mediapipe, opencv-contrib-python | Later hand detection and image display |
| simulation | mujoco | Later physical simulation |

The current lock includes core, dev, and camera.
MediaPipe, OpenCV, and MuJoCo remain unverified for this project.
Only one OpenCV distribution can provide `cv2` in the selected environment.
Hardware control packages remain undecided.
LeRobot, PyTorch, and CUDA are not current requirements.

### Approved dependency change procedure

1. Update the approved dependency declarations.
2. Resolve the required groups with the project interpreter.

   ```bash
   uv pip compile pyproject.toml --extra dev --extra camera --python /home/xiaopeng/miniforge3/envs/ur5e-vision-teleop/bin/python -o requirements/teleop-linux-py311.lock.txt
   ```

3. Review the lock changes.
4. Install the resolved packages.

   ```bash
   uv pip install --python /home/xiaopeng/miniforge3/envs/ur5e-vision-teleop/bin/python -r requirements/teleop-linux-py311.lock.txt
   ```

5. If package metadata changed, install the project again.

   ```bash
   uv pip install --python /home/xiaopeng/miniforge3/envs/ur5e-vision-teleop/bin/python --no-deps -e .
   ```

6. Check dependency compatibility.

   ```bash
   uv pip check --python /home/xiaopeng/miniforge3/envs/ur5e-vision-teleop/bin/python
   ```

`--extra` includes a named optional dependency group.
`-e .` makes the repository source available as an installed package.
`--no-deps` preserves the runtime dependencies already installed from the lock.
Build tools can still use an isolated build environment.
The runtime lock does not freeze those build tools.

Resolution proves that package requirements can agree.
Import checks prove that selected modules can load.
Neither check proves camera or robot behavior.
`uv pip install -r` does not remove extra packages.
`uv pip sync` removes packages outside its selected lock; it requires a separate approved environment maintenance task.

## 4. Planned system and data flow

The following architecture is a design, not existing code.

```text
Camera
  -> RGB + aligned metric depth + source times
  -> Hand landmarks and hand identity
  -> Hand position + OPEN/FIST/UNKNOWN evidence
  -> Validity checks + filters + gesture confirmation
  -> Enable state + motion mode + anchor
  -> TCP target + independent gripper target
  -> Limits and target approval
  -> Continuous motion reference
  -> Mock, MuJoCo, or physical device backend
  -> Actual device feedback
```

RGB means red, green, and blue image channels.
Depth provides the distance along the camera Z axis.
Alignment maps depth values onto the color image grid.
Equal image sizes alone do not prove correct pixel correspondence.

| Layer | Input | Output | Responsibility boundary |
|---|---|---|---|
| Camera | Device frames | CameraFrame | No hand classification or robot commands |
| Perception | CameraFrame | Measurements and validity | No device control |
| Interaction | Measurements, enable, feedback | Mode and anchor decision | No hardware communication |
| Mapping | Valid input and anchor | Arm and gripper targets | No limit bypass |
| Supervision | Targets and feedback | Approved targets or rejection | No image interpretation |
| Reference generation | Approved target and time | Current-cycle reference | No repeated target integration |
| Backend | Reference | Execution result and feedback | No gesture interpretation |
| Diagnostics | State and measurements | Display and reports | No direct motion commands |

Each layer depends on shared data definitions and public interfaces.
The runtime connects the layers.
Only one component writes arm motion commands.
Camera waits, display updates, logs, and gripper communication must not block the arm stop path.

### Initial data and method design

| Object or interface | Required fields or methods |
|---|---|
| CameraFrame | Session, sequence, RGB, metric depth, intrinsics, source numbers, source times, receive time, coordinate system |
| FrameSource | start(), read(timeout), close() |
| RealSenseSource | FrameSource behavior, device selection, alignment, owned image memory |
| Hand observation | Source frame identity, landmarks, left/right identity, position, gesture evidence, validity |
| InteractionStateMachine | update(), request_enable(), request_disable(); stop confirmation and anchor selection |
| TeleopMapper | anchor(), map(), reset(); no device access |
| ArmBackend | observe(), send_reference(), request_stop(), stop_status(), close() |
| GripperBackend | set_target(), observe(), close(); independent communication |

Method details require approval before implementation.
Each method specification includes inputs, outputs, units, errors, and a maximum wait time.
Missing data must not become a valid zero position or an OPEN command.
Image ownership must prevent SDK buffer reuse from changing an earlier observation.

### Position, orientation, and time

The camera coordinate axes are X right, Y down, and Z forward.
Robot targets use the robot base coordinate system.
Internal length units are meters; internal angle units are radians.
An operator axis mapping is not a measured camera-to-robot calibration.

The proposed mapping uses an anchor: hand position `h0`, actual TCP position `p0`, and actual orientation `R0`.
Translation uses `p_target = p0 + A_position * (h - h0)` and keeps `R0`.
Orientation control keeps `p0` and uses `R_target = Exp(A_rotation * (h - h0)) * R0`.
`Exp` converts a rotation vector to a rotation matrix.
Axis signs, gains, and rotation limits require virtual-target tests.

This proposal uses fixed robot base axes.
RPY display values can interact after combined rotations.
Exact independent RPY control would require a separate rotation-order decision.
Repeated reads of one target must not add the same displacement again.

Each source stream retains its own frame number, timestamp, and timestamp domain.
A timestamp domain identifies the source clock.
The host uses a monotonic clock for local elapsed time.
Unrelated clock values cannot produce a valid latency measurement through direct subtraction.
Duplicate or stale source data must not create a new motion intent.

## 5. Models, devices, and later stages

MediaPipe Hand Landmarker is the candidate hand model.
Its model file is separate from its Python package.
The model can provide hand landmarks; it does not provide verified absolute hand depth.
RealSense depth and matching image intrinsics supply the candidate metric position.

Model approval includes the source, version, SHA-256 hash, license, and load test.
Large model files and recordings stay outside Git.
No model manifest exists yet.

Mock tests come before MuJoCo tests.
A Mock backend provides repeatable responses without physical dynamics.
MuJoCo needs an approved UR5e model, tool geometry, TCP, and inverse kinematics.
Inverse kinematics converts a TCP pose into joint positions.
Failure to find an allowed joint configuration must reject the target.

Physical control starts with read-only feedback and then limited motion tests.
The UR interface remains a candidate, not an approved implementation.
Hand-E communication depends on the actual wiring and controller integration.
Requested gripper state and measured gripper state remain separate.

The current repository can later contain collection, training, and deployment modules.
Each stage can use a separate environment.
LeRobot requires a separate evaluation before formal data collection.
A policy must use the same target checks and backend boundary as manual control.
Only one motion source can control the arm at a time.
Debug reports are not training datasets.

## 6. Evidence and remaining work

| Stage | Evidence | Limit |
|---|---|---|
| Repository and package | Commit 7794479; editable install, import, and dependency check passed | Empty package only |
| USB and SDK | D435i detected; firmware 5.15.1.55; USB 3.2; pyrealsense2 2.58.4.10922 | Device access only |
| Raw RGB-D | 60 groups; RGB 480x640x3 uint8; depth 480x640 uint16; stop completed | Short temporary check |
| Depth scale | 0.0010000000474974513 meters per integer unit | No independent precision test |
| Alignment | 60 groups; matching output sizes; nonzero fraction 0.9582975260416666 | No visual edge check |
| Intrinsics | fx 606.06146; fy 606.03015; ppx 317.68954; ppy 246.67073 | Current 640x480 aligned profile only |
| Distortion | inverse_brown_conrady; five zero coefficients | Reported profile, not a physical lens claim |
| Point conversion | Pixel 320,240; depth 5.904m; XYZ 0.0225075,-0.0649869,5.904m | Background sample, not hand accuracy |

The reported nonzero depth fraction is not an accuracy score.
Short checks do not prove sustained frame rate or control stability.
The user has not supplied the proposed time-check results.
Unapproved camera code, tests, and the separate P2 document were removed.
Their software test results do not describe the current empty package.

### Next proposed increment

The next task is a small permanent camera module with a fixed diagnostic command.
The file list and public methods require approval first.
No new implementation is part of this document change.

| Later step | Required evidence |
|---|---|
| Camera module | Start/read/close, alignment, metric depth, owned memory, clear failure, confirmed release |
| Camera quality | Source timing, repeated frames, near-object distance, visible edge correspondence, numeric replay |
| Hand perception | Both hands, identity ambiguity, OPEN/FIST/UNKNOWN, depth validity, source traceability |
| Interaction and mapping | Enable, hold, mode switch, new anchor, no first-target jump, independent gripper |
| Mock and simulation | Fixed position/orientation behavior, limits, stale input stop, explicit IK failure |
| Physical devices | Verified feedback, stop behavior, controlled motion, independent gripper communication |
| Stable teleoperation | Repeated tasks, measured delay, fault recovery, known limitations |

### Review procedure

1. Compare the changed files with the approved file list.
2. Check each field's source, unit, coordinate system, and invalid value.
3. Check module dependencies against Section 4.
4. Test normal behavior and applicable failure paths.
5. Record software and hardware evidence separately.
6. Check the Git diff for generated files, credentials, and unrelated changes.
7. Update this handbook within the approved scope.
8. Review the staged diff before a commit.

An empty test directory is not evidence of a passed test suite.
Document-only changes do not require camera or robot operation.

## 7. Source references

- [ASD-STE100](https://www.asd-ste100.org/): English technical writing rules and dictionary.
- [uv dependency procedures](https://docs.astral.sh/uv/pip/compile/): resolution, installation, and synchronization.
- [RealSense SDK](https://github.com/realsenseai/librealsense): camera interfaces and examples.
- [RealSense projection](https://github.com/realsenseai/librealsense/wiki/Projection-in-RealSense-SDK-2.0): image geometry and depth conversion.
- [MediaPipe Hand Landmarker](https://ai.google.dev/edge/mediapipe/solutions/vision/hand_landmarker/python): candidate perception interface.
- [xArm reference](https://github.com/pablofntdz/xarm-gesture-control): reference organization; not a UR5e or Hand-E backend.

References explain upstream capabilities.
Project tests must establish actual project behavior.
