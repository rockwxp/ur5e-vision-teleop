# UR5e Visual Teleoperation: Development Handbook

Updated: 2026-10-20

## 1. Scope

Use a RealSense camera to control a UR5e in Isaac Sim 6.2.
The current task is stable right-hand control of position and orientation.
Left-hand gripper control, data collection, training, and deployment are not implemented.
Keep this handbook as the main design and operation document.
Keep system diagrams in [System Architecture and Flow Diagrams](system_architecture.md).
Use English in project files. Keep instructions short and explicit.

## 2. Architecture

Two programs run on this computer.
The vision program uses Python 3.11. The Isaac program uses Python 3.12.
They exchange single-part JSON messages through ZeroMQ PUB/SUB.
The vision publisher binds to `tcp://127.0.0.1:8765`.
The Isaac subscriber connects to that address. No separate message server is required.
Images stay in the vision program. No camera images cross the connection.

See [the system diagrams](system_architecture.md) for the current architecture, data pipeline,
mode logic, communication checks, and execution sequence.

| File | Responsibility |
| --- | --- |
| `camera.py` | Camera connection, depth alignment, frame reading, pixel-to-3D conversion |
| `hands.py` | Hand landmarks, four-finger shape classification, valid control-hand selection, preview |
| `hand_stream.py` | ZeroMQ publisher, subscriber, and received-message validation |
| `pose_control.py` | Convert valid hand displacement into a robot pose target |
| `isaac_simulation.py` | Scene, UR5e, motion algorithm, actual state, and simulation loop |
| `scripts/run_isaac_teleop.sh` | Start and close both programs |
| `tests/test_hand_stream.py` | Vision selection, packet validation, mapping, and recovery checks |
| `tests/isaac_acceptance.py` | Isaac version, model agreement, motion, recovery, and collision checks |
| `models/hand_landmarker.task` | Downloaded hand landmark model |
| `models/ur5e_isaac/robot.urdf` | Robot links and joints for motion calculation |
| `models/ur5e_isaac/robot.xrdf` | Active joints, tool frame, and collision spheres |
| `models/ur5e_isaac/rmp_flow.yaml` | RMPflow parameters |

There is one simulation backend and one combined launch command.
The old simulation backend, its model, and its entry point have been removed.

## 3. Vision and communication contract

RealSense color and depth streams use 640 by 480 pixels at 60 Hz.
Hand processing and rendering rates depend on processing time.
MediaPipe finds up to two hands. Four long fingers determine OPEN or FIST.
The thumb does not select the mode. Other shapes are UNKNOWN.
RealSense depth supplies the metric palm position; MediaPipe depth is not used for that position.
The depth sample uses a small region and rejects invalid values.

The vision program selects exactly one right hand with OPEN or FIST and finite XYZ.
It sends this structure for valid input:

```json
{
  "received_at_ns": 123456789,
  "hand_positions": [
    {
      "hand_label": "Right",
      "hand_shape": "OPEN",
      "camera_position_meters": [0.01, -0.02, 0.50]
    }
  ]
}
```

For UNKNOWN, no right hand, ambiguous right hands, or invalid depth, vision sends no message.
It sends no empty packet and no heartbeat.
Isaac retains the last accepted target when no new message arrives.
It continues toward that target and maintains the target after arrival.
Silence does not reset the hand anchor or cancel the target.
The timestamp is the frame receipt time from the host monotonic clock.
The receiver rejects malformed, duplicate, out-of-order, future, or more than 200 ms old packets.
The 200 ms limit applies at receipt only. Accepted targets do not expire.
Both sockets use CONFLATE to retain only the latest queued message.
Each message has one part. The subscriber accepts all messages on this dedicated endpoint.
The receiver checks queued data without waiting, so communication does not stop physics.
A malformed latest message is discarded; it does not replace the accepted robot target.
Subscription setup is asynchronous. Frames sent before connection can be lost.
PUB/SUB does not confirm delivery or replay a target to a new subscriber.
A new subscriber must wait for a new valid OPEN or FIST observation.
ZeroMQ reconnects when the publisher returns; message-age checks still apply.
Sockets use LINGER=0 so shutdown does not wait for queued messages.
A rejected packet does not change the accepted target.
If the stream stops while Isaac continues to run, the accepted target remains active.

Vision publishes valid results before drawing landmarks and palm labels.
Standalone preview uses process_frame(), which calls detect_frame() then draw_frame().
The preview retains landmarks and palm labels.
The bottom-left line shows OPEN/Position, FIST/Orientation, or INACTIVE/No message sent.
This line reports vision input. It does not claim that the robot reached a target.
The previous bottom-left robot-target panel belonged to the removed entry point.
There is no robot-to-vision feedback channel in the current design.

## 4. Target generation and motion

`RightHandPoseControl.update()` takes the selected hand list and the actual wrist pose.
It returns a target dictionary or None for an empty observation.
It has no camera, network, timing, or simulator dependency.
On first valid input or mode change, it records the current hand and actual wrist pose.
The first target equals the actual pose. The program does not wait for a joint-speed threshold.
Subsequent input in the same mode uses the same starting pose.

| Right hand | Hand movement | Robot target |
| --- | --- | --- |
| OPEN | Right / away / up | Positive X / Y / Z |
| FIST | Away / up / right | Positive roll / pitch / yaw |

OPEN uses a displacement scale of 5 and retains the starting orientation.
The target displacement is limited to a 0.3 m radius from the starting position.
At the limit, the target stays on the boundary. The anchor is not discarded.
Moving the hand back into range restores the corresponding target.
FIST uses 20 rad/m, with each rotation increment limited to 80 degrees.
FIST retains the starting position. The operator translates the hand; palm rotation is not required.

`IsaacRobot.accept_observation()` converts an observation into the current target.
`IsaacRobot.read_pose()` returns actual wrist position and a 3 by 3 orientation matrix.
`IsaacRobot.step()` passes the target and actual joints to RMPflow, applies joint commands,
and advances physics once.
`IsaacRobot.update_marker()` shows the target as a small green cube.

Before the first valid target, the robot maintains its initial joint position.
After a valid target, missing messages do not cancel motion.
Pause and motion-algorithm failure still clear the target.
The console prints OPEN, FIST, or NO INPUT only when that state changes.
No new console line by itself does not mean that the program has stopped.
A new valid observation can resume input without waiting for a velocity value.
A delayed simulation loop resets its schedule, not the hand anchor.

The control point is `wrist_3_link`, not a calibrated gripper TCP.
The base stays at the world origin with identity rotation.
Targets use world coordinates. Quaternions at the Isaac boundary use w, x, y, z order.
Physics uses 120 steps/s. The loop requests rendering at about 30 frames/s.
These rates are targets, not hard real-time guarantees.

## 5. Environment and operation

Perception interpreter:
`/home/xiaopeng/miniforge3/envs/ur5e-vision-teleop/bin/python`

Isaac interpreter:
`/home/xiaopeng/.local/share/isaac/current/.venv/bin/python`

The current link points to `/home/xiaopeng/IsaacLab-3.0.0` with Isaac Sim 6.2.
Do not install Isaac into the Python 3.11 perception environment.
The perception lock contains only the project, development, camera, and perception dependencies.
The old backend package is not required; removing code does not uninstall unrelated environment packages.

Both environments use `pyzmq==27.2.0`. The perception lock records this version.
For a new Isaac environment, install this dependency separately:

```bash
uv pip install --python /home/xiaopeng/.local/share/isaac/current/.venv/bin/python "pyzmq==27.2.0"
```

For an existing conda environment:

```bash
conda activate ur5e-vision-teleop
uv pip install --python "$(which python)" -r requirements/teleop-linux-py311.lock.txt
uv pip install --python "$(which python)" --no-deps -e .
uv pip check --python "$(which python)"
```

To rebuild the lock while retaining existing versions:

```bash
uv pip compile pyproject.toml --extra dev --extra camera --extra perception \
  --python "$(which python)" \
  --constraint requirements/teleop-linux-py311.lock.txt \
  -o requirements/teleop-linux-py311.lock.txt
```

Close other camera programs. Start teleoperation:

```bash
bash /home/xiaopeng/workspace/ur5e-vision-teleop/scripts/run_isaac_teleop.sh
```

The script selects both interpreters and uses the existing system EULA setting.
Wait for `UR5e ready`. Show the right hand near the center of the camera image.
Move slowly in OPEN. Switch to FIST to control orientation.
For inactive input, change back to OPEN or FIST with valid depth to resume.
Press q in the camera window, close Isaac, or press Ctrl+C to close both programs.
Isaac Stop ends the run. Pause clears input and resumes with a new anchor.

Standalone camera and vision checks:

```bash
python -m vision_teleop.camera --capture 60 --preview
python -m vision_teleop.hands
```

Optional bounded latency measurement:

```bash
bash /home/xiaopeng/workspace/ur5e-vision-teleop/scripts/run_isaac_teleop.sh \
  --steps 3600 --measure-latency
```

The flag adds timestamps and collects durations in memory. It adds no worker thread or screen text.
Each process prints one summary at shutdown. Normal runs do not collect these durations.
The step count bounds physics steps, not elapsed time. Slow steps extend the test.
Detection completion means that hand shape and palm position are ready, before drawing.
Publication time is recorded before JSON serialization and the ZeroMQ send call.
Receipt time is recorded after message validation in the Isaac main loop.
Command time is recorded after apply_action(), before the physics step.
Publication-to-receipt time includes serialization, transport, scheduling, and validation.
Receipt-to-command time includes target mapping and motion calculation.
It does not measure the time for the arm to reach the target or for a frame to appear on screen.
Frame-to-detection time starts after camera frame retrieval and includes depth alignment.
It does not include exposure or camera-driver buffering.


## 6. Robot asset and workspace

Official model:
`https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.2/Isaac/Robots/UniversalRobots/ur5e/ur5e.usd`

The local URDF and XRDF were adapted from the earlier NVIDIA UR5e descriptions.
Their source comments are attribution, not dependencies on an old installation.
The generic RMPflow configuration originated from the NVIDIA UR10 example;
robot dimensions and joints come from the local UR5e files.
Retain the included license and source attribution.
The unused gripper attachment is disabled only in the runtime stage.
The source USD is not overwritten.

| Workspace part | Center, meters | Full dimensions, meters |
| --- | --- | --- |
| Floor | [0, 0, -0.80] | [200, 200, 0.10] |
| Tabletop | [0, -0.25, -0.03] | [1.6, 1.2, 0.06] |
| Four legs | X = +/-0.70; Y = -0.75 or 0.25; Z = -0.405 | [0.06, 0.06, 0.69] |

All six objects have fixed physical collision shapes and matching RMPflow obstacles.
The requested obstacle margin is 10 mm; this is not a guaranteed clearance.
The background is gray. Materials have roughness 0.85 and metallic 0.
The dome intensity is 600. A 2 by 2 m overhead light has intensity 3000.
The base and control coordinates do not move when the scene is created.
A target inside the table can remain unreachable. RMPflow is a local motion algorithm.

## 7. Verification and current limits

```bash
/home/xiaopeng/miniforge3/envs/ur5e-vision-teleop/bin/python -B -m pytest \
  -q -p no:cacheprovider /home/xiaopeng/workspace/ur5e-vision-teleop/tests/test_hand_stream.py
/home/xiaopeng/.local/share/isaac/current/.venv/bin/python -B \
  /home/xiaopeng/workspace/ur5e-vision-teleop/tests/isaac_acceptance.py
```

The Isaac test must print `ISAAC_ACCEPTANCE_PASSED` and exit with code 0.
Tests cover vision selection, sender silence for UNKNOWN, packet age, packet order, and mode changes.
Isaac tests verify that silence preserves the accepted target, motion reaches it, and the arm stays there.
They also cover base pose, USD/URDF agreement, XYZ, orientation, tabletop avoidance, and rendering.
The recovery test includes the 0.0246 rad/s value observed in the reported stalled session.
Small-motion tests do not prove full-workspace performance or physical robot safety.
Human gesture acceptance must include input loss and recovery at several arm poses.

The earlier stop-speed gate could wait indefinitely after movement.
It has been removed. There is no pending mode or velocity gate in the current mapper.
The left gripper, recording, training, and deployment remain future work.

The IsaacLab environment overrides fsspec and urllib3 versions pinned by Isaac metadata.
Those existing overrides remain unchanged. Dependency checks can report those differences.
Keep the current IsaacLab directory, shared uv Python, asset caches, and perception environment.
No runtime component requires the old IsaacLab EA directory.


Verification on 2026-10-20:

- Seven vision, message, mapping, and recovery tests passed with ZeroMQ.
- Local PUB/SUB tests cover two subscribers and publisher restart.
- A Python 3.11 publisher delivered an observation to a Python 3.12 subscriber in a separate process.
- Isaac acceptance passed with ZeroMQ, including OPEN, FIST, target retention, and collision checks.
- The perception dependency check passed after installation of pyzmq 27.2.0.
- Real RGB-D capture completed 180 frames at 640 by 480 pixels with a 60 Hz configuration.
- After 60 warm-up frames, aligned-frame throughput measured 59.52 frames/s without hand detection.
- This measurement does not establish the MediaPipe processing rate.
- Isaac retained accepted targets after more than 200 ms without input.
- The arm reached the retained position target and stayed there.
- The restored preview status was rendered and inspected.
- Isaac acceptance passed, including recovery with a 0.0246 rad/s joint velocity.
- Small XYZ errors stayed below 0.81 mm. Rotation errors stayed below 0.002 rad.
- The extended recovery sequence exposed a 1.2 mm sphere overlap at the old 5 mm margin.
- At the revised 10 mm margin, the current blocked-target test passed with 5.8 mm minimum clearance.
- The real-camera launcher completed 360 physics steps and returned exit code 0.
- The launch test exercised NO INPUT. Sustained human OPEN/FIST operation still needs acceptance.
- Shutdown handlers now register after Kit initialization, which can replace earlier handlers.
- Python checks and Git whitespace checks passed.

ZeroMQ reference: https://libzmq.readthedocs.io/en/latest/zmq_setsockopt.html


Latency measurement on 2026-10-20:

The operator supplied real OPEN and FIST input. Both preview windows were active.
The run completed 3,600 physics steps and accepted 902 timed observations.
Seven regression tests passed, including publication before drawing and no publication for UNKNOWN.
No control gain, target rule, or worker-thread count changed.

| Stage | Samples | P50 ms | P95 ms | Maximum ms |
| --- | ---: | ---: | ---: | ---: |
| Frame retrieval to detection complete | 902 | 24.244 | 27.373 | 32.305 |
| Detection complete to publication | 902 | 0.008 | 0.009 | 0.015 |
| Publication to receipt | 902 | 4.737 | 8.422 | 10.542 |
| Receipt to joint command submission | 902 | 0.998 | 1.194 | 2.109 |
| Frame retrieval to joint command submission | 902 | 30.161 | 35.713 | 39.699 |
| Control step, including physics | 3600 | 2.209 | 2.778 | 4.992 |
| Marker update and Isaac render | 621 | 6.771 | 7.905 | 56.391 |
| Vision drawing | 1399 | 0.215 | 0.244 | 0.487 |

Vision processing before publication was the largest measured stage.
This test does not separate depth alignment from hand inference.
Publication-to-receipt time includes the wait for the Isaac loop; it is not pure transport time.
The drawing duration was small. No before-and-after latency reduction was measured.
Camera exposure, driver buffering, display presentation, and physical target settling are excluded.
The vision summary includes frames without a valid control hand and startup frames.
The first five rows use the same accepted observations for comparison.
