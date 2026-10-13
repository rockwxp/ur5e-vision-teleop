# UR5e Visual Teleoperation: Development Handbook

Updated: 2026-10-13

## 1. Purpose and work agreement

This handbook is the only project document for design, procedures, and test results.
The README contains the project purpose and a link to this handbook.
Git contains the revision history.

The first objective is stable manual control of the UR5e arm and the Hand-E gripper.
Camera input provides hand measurements.
The operator selects the motion mode and controls movement.
Data collection, training, and policy deployment are later stages.

The project provides right-hand XYZ control of a simulated UR5e.
The user confirmed camera input, hand tracking, and simulated movement.
Right-hand orientation control and gripper control are not implemented.
No physical robot is connected.
No permanent automated test suite exists.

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

This table states the full design requirements.
It does not state that all requirements are implemented.
The current implementation is described in Sections 4 and 6.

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

Commit `8d6743d` contains the camera and hand perception modules.
That commit was pushed to GitHub.
This revision adds simulated XYZ teleoperation and its current evidence.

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
      camera.py
      hands.py
      simulation.py
      teleop.py
  models/                         # Local downloaded files
    hand_landmarker.task
    universal_robots_ur5e/
      scene.xml
      ur5e.xml
      assets/
      LICENSE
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
| camera | pyrealsense2, opencv-contrib-python | RealSense access and image display |
| perception | mediapipe | Hand detection and landmarks |
| simulation | mujoco | Simulated robot movement |

The current lock includes core, dev, camera, perception, and simulation.
Confirmed versions include MuJoCo 3.15.0 and MediaPipe 0.10.35.
OpenCV is supplied by opencv-contrib-python 4.14.0.94.
RealSense access uses pyrealsense2 2.58.4.10922.
The user confirmed imports, dependency compatibility, camera preview, and the simulation window.
Only one OpenCV distribution can provide `cv2` in the selected environment.
Hardware control packages remain undecided.
LeRobot, PyTorch, and CUDA are not current requirements.

### Approved dependency change procedure

1. Update the approved dependency declarations.
2. Resolve the required groups with the project interpreter.

   ```bash
   uv pip compile pyproject.toml --extra dev --extra camera --extra perception --extra simulation --python /home/xiaopeng/miniforge3/envs/ur5e-vision-teleop/bin/python --constraint requirements/teleop-linux-py311.lock.txt -o requirements/teleop-linux-py311.lock.txt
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

The first subsection describes the current implementation.
The later layer tables describe the full design and future interfaces.

### Current implementation

```text
Camera thread: RealSense RGB-D -> aligned depth -> HandTracker -> latest result queue
Main thread: latest hand result -> right-hand position target -> joint solve
             -> step_simulation -> MuJoCo state and both windows
```

The queue holds one result.
A new result replaces an unread old result.
The camera thread does not open windows or write robot state.
The main thread alone writes simulated arm targets.
The program does not send commands to a physical robot.

| Function or class | Input | Output or effect |
|---|---|---|
| camera.read_frame | Camera pipeline, alignment, depth scale | Owned RGB and depth arrays, metric depth, intrinsics, receive time |
| camera.pixel_to_point | Metric depth, intrinsics, pixel, optional window radius | Camera XYZ in meters, or None |
| HandTracker.process_frame | One camera frame dictionary | Marked RGB image; saves latest hands and receive time |
| hands.classify_hand_shape | 21 hand world landmarks | OPEN, FIST, or UNKNOWN; thumb excluded |
| simulation.load_robot | Local scene path defined in the module | Model and state at home |
| simulation.get_end_effector_pose | Model and state | Independent world position and 3x3 orientation matrix |
| simulation.solve_joint_positions | Model, current state, target XYZ and orientation matrix | Six absolute joint angles in radians; raises on failure |
| simulation.step_simulation | Model, state, six target angles | Updates control targets and advances one simulation step |
| teleop.read_hand_frames | Queue and stop event | Publishes latest hands, receive time, and marked image; closes devices |
| teleop.RightHandPositionControl.update | Hands, receive time, actual end-effector position | Target XYZ or None; stores or clears anchors |
| teleop.run_teleoperation | Model, state, latest result queue | Solves new targets, holds on invalid input, and updates windows |
| teleop.main | No arguments | Starts camera thread and simulation; requests cleanup on exit |

Right-hand OPEN enables XYZ following automatically.
Right-hand FIST currently stops following; it does not control orientation yet.
UNKNOWN, missing depth, ambiguous right-hand identity, or stale data clears the anchor.
On entry to hold, the current joint positions replace the old control target.
This requests hold; it does not guarantee an immediate physical stop.
A new valid OPEN sets new anchors from actual robot feedback.
Explicit enable and confirmed-stop transitions remain future work.
Left-hand input has no control effect yet.

The current position mapping is:

```text
hand displacement = current hand position - anchored hand position
robot displacement = movement_scale * [hand_dx, hand_dz, -hand_dy]
target position = anchored robot position + robot displacement
```

| Parameter | Current value | Meaning |
|---|---|---|
| movement_scale | 5 | Hand movement of 1 cm requests robot movement of 5 cm |
| maximum_displacement_meters | 0.3 | Maximum target distance from the current anchor |
| maximum_data_age_nanoseconds | 200000000 | Maximum host receive age: 0.2 seconds |
| joint_target_speed_radians_per_second | 0.9 | Maximum control target change per simulated second |
| Straight finger threshold | 130 degrees | Both measured joints of every long finger must meet this threshold |
| Bent finger threshold | 110 degrees | At least one measured joint of each long finger must meet this threshold |

These values come from the current source, including the user's later tuning.
They are simulation values, not approved physical robot limits.
The displacement limit is a sphere around each anchor, not a collision boundary.
Exceeding it clears the anchor; the next valid OPEN can set another anchor.
The loop is not a hard real-time controller.
Slow calculation or display can make simulated time run slower than elapsed time.

The solver uses a separate state and leaves actual joint positions unchanged.
It checks joint and control ranges, with 0.0001 m position and 0.001 rad orientation tolerances.
Its search uses at most 100 adjustments and 0.05 rad maximum adjustment per joint.
It does not check collision paths or guarantee a straight end-effector path.
step_simulation applies ideal bias-force compensation through qfrc_applied.
This includes gravity and motion-dependent forces, outside actuator force limits.
Simulation accuracy does not establish physical robot accuracy.

Run commands from the active project environment:

```bash
python -m vision_teleop.camera
python -m vision_teleop.hands
python -m vision_teleop.simulation
python -m vision_teleop.teleop
```

The camera command without --capture lists devices.
The hands command without --capture reads continuously and uses the default hand model.
The simulation command runs a fixed displacement demo, currently [0.08, 0.2, 0.0] m.
The teleop command controls simulated XYZ from right-hand OPEN movement.
Press q in the camera preview, or close the simulation window, to exit teleop.
Do not run two camera programs at the same time.

### Full design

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

The mapping uses an anchor: hand position `h0`, actual TCP position `p0`, and actual orientation `R0`.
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

MediaPipe Hand Landmarker is the current hand model.
Its model file is separate from its Python package.
The model can provide hand landmarks; it does not provide verified absolute hand depth.
RealSense depth and matching image intrinsics supply the candidate metric position.

The hand model is stored at models/hand_landmarker.task.
It was downloaded from the official MediaPipe model storage.
The user confirmed model load and close.
Its SHA-256 hash has not been recorded.
The UR5e model comes from google-deepmind/mujoco_menagerie, directory universal_robots_ur5e.
Only that model directory was downloaded.
Its LICENSE file remains with the local model.
The model source commit has not been recorded in this handbook.
Downloaded models and generated binaries are not included in this source commit.
No model manifest exists.

Artificial input checks preceded camera-driven simulated control.
No separate Mock backend exists.
The current UR5e model has six joints and no gripper.
Its attachment_site is the end-effector reference, not a calibrated gripper TCP.
Inverse kinematics converts a target pose into joint positions.
The current solver rejects a target when it cannot meet its error limits.
This solver supports MuJoCo; it does not replace a physical UR controller.
A physical UR interface can accept end-effector pose commands directly.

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

User reports and local checks are separate evidence sources.
The following checks did not establish physical robot control.

| Stage | Evidence | Limit |
|---|---|---|
| Camera | D435i, USB 3.2, RGB and depth 640x480, device reopen reported | No sustained source timing or precision study |
| Geometry | Alignment, metric depth, intrinsics, pixel XYZ, and depth-window checks passed | Background depth can enter a palm sample |
| Hands | Two hands, 21 landmarks each, correct labels and palm marker reported | No measured classification error rate |
| Gesture | User confirmed OPEN after threshold changed to 130 degrees; FIST also works | Four fingers only; no temporal confirmation |
| MuJoCo | 3.15.0 import, model window, home pose, close and reopen passed | No gripper or UR controller in the model |
| Solver | Unchanged pose and +2 cm along each axis passed; +10 m rejected; original state unchanged | Numeric tests do not check path collisions |
| Fixed movement | User reported position error 6.105649e-7 m, orientation error 1.095007e-7 rad, and zero control-target error | Ideal force compensation; simulated result only |
| Single-step extraction | Time advanced one step; control-target change check passed | Not a timing performance measurement |
| Mapping | Artificial right-hand inputs passed direction, gain, reset, stale, range, and ambiguity checks | Checks preceded later gain tuning |
| Live target preview | User confirmed target XYZ follows the right hand | No robot movement during that check |
| Camera thread | Two new frames and successful thread shutdown reported | That report contained zero detected hands |
| Integrated XYZ | User confirmed XYZ movement and improved range and speed | Stable task trials, measured latency, and fault recovery remain incomplete |

The nonzero depth fraction is not an accuracy score.
The receive timestamp is a host monotonic timestamp, not camera exposure time.
No source sequence or timestamp-domain check is implemented yet.
No permanent test files were created for the chat-based checks.

### Next proposed increment

Add right-hand FIST orientation control through hand translation.
Keep the anchored end-effector position in orientation mode.
Keep the anchored orientation in OPEN position mode.
Mode changes must cancel the old target and establish a new actual-pose anchor.
The first target in a new mode must not change the pose.
The axis mapping, rotation order, gain, and angle limit require user approval.
No orientation control is implemented by this document update.

| Later step | Required evidence |
|---|---|
| Orientation and mode switching | Correct axes, fixed target position, no first-target jump, hold and recovery |
| Gripper | Approved model and communication, independent left-hand commands |
| Stable simulated control | Repeated tasks, measured timing, jitter, stop behavior, and failure handling |
| Physical devices | Read-only feedback first, verified TCP and limits, then controlled movement |
| Data collection and training | Separate schema, synchronized observations and actions, approved framework |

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
