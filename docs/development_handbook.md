# UR5e Visual Teleoperation: Development Handbook

Updated: 2026-10-24

## 1. Scope

Use a RealSense camera to control a UR5e in Isaac Sim 6.2.
The system supports right-hand pose control and left-hand gripper control.
For physical robot operation, see [physical robot control](system_architecture.md#11-physical-robot-control).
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

For UNKNOWN, no right hand, ambiguous right hands, or invalid depth, omit right-hand data.
Select exactly one Left OPEN or FIST independently of right-hand input and depth.
Add `gripper_closure`: 0.0 for left OPEN, 1.0 for left FIST.
For left UNKNOWN, missing left hand, or ambiguous left hands, omit this field.
Use an empty `hand_positions` list for a gripper-only packet.
Send no packet when both inputs are absent.
Publish all valid input from one frame in one packet before drawing.
A missing field does not renew that hand timer.
It sends no empty packet and no heartbeat.
Isaac keeps separate left and right timers, measured from accepted input using its monotonic clock.
Each physics step checks both timers. Expiry occurs at 200 ms without accepted input for that hand.
Right expiry clears the pose target and anchor, then captures actual arm joints as hold targets.
Left expiry cancels the closure target and captures each actual finger position as its hold target.
Both hold commands use zero target velocity. The simulated body can still take time to settle.
Targets are captured once at expiry, not on every subsequent step.
New right input creates an anchor from the actual grasp-point pose, even after a gap with no physics step.
New left input resumes OPEN or FIST control. One hand cannot renew the other timer.
The timestamp is the frame receipt time from the host monotonic clock.
The receiver rejects malformed, duplicate, out-of-order, future, or more than 200 ms old packets.
Packet age and target timeout are separate 200 ms checks. Rejected packets renew neither timer.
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
If the stream stops, both old targets expire independently.

Vision publishes valid results before drawing landmarks and palm labels.
Standalone preview uses process_frame(), which calls detect_frame() then draw_frame().
The preview retains landmarks and palm labels.
The bottom-left line shows OPEN/Position, FIST/Orientation, or INACTIVE/No arm update.
This line reports vision input. It does not claim that the robot reached a target.
The previous bottom-left robot-target panel belonged to the removed entry point.
There is no robot-to-vision feedback channel in the current design.

## 4. Target generation and motion

`RightHandPoseControl.update()` takes the selected hand list and the actual grasp-point pose.
It returns a target dictionary or None for an empty observation.
It has no camera, network, timing, or simulator dependency.
On first valid input or mode change, it records the current hand and actual grasp-point pose.
The first target equals the actual pose. The program does not wait for a joint-speed threshold.
Subsequent input in the same mode uses the same starting pose.

| Right hand | Hand movement | Robot target |
| --- | --- | --- |
| OPEN | Right / away / up | Negative X / negative Y / positive Z |
| FIST | Away / up / right | Positive roll / pitch / yaw |

OPEN uses a displacement scale of 2 and retains the starting orientation.
The target displacement is limited to a 0.5 m radius from the starting position.
At the limit, the target stays on the boundary. The anchor is not discarded.
Moving the hand back into range restores the corresponding target.
FIST uses 5 rad/m, with each rotation increment limited to 80 degrees.
FIST retains the starting position. The operator translates the hand; palm rotation is not required.

`IsaacRobot.accept_observation()` converts an observation into the current target.
`IsaacRobot.read_pose()` returns actual grasp-point position and a 3 by 3 orientation matrix.
`IsaacRobot.step()` passes the target and actual joints to RMPflow, applies joint commands,
and advances physics once.
`IsaacRobot.update_marker()` shows the target as a small green cube.

Before the first valid target, the robot maintains its initial joint position.
After 200 ms without valid right input, cancel the pose target and hold actual joints.
Pause and motion-algorithm failure still clear the target.
The console prints OPEN, FIST, or NO INPUT only when that state changes.
No new console line by itself does not mean that the program has stopped.
A new valid observation can resume input without waiting for a velocity value.
A delayed simulation loop resets its schedule, not the hand anchor.

The control point is `grasp_point`, 0.15 m along wrist +Z between the standard finger tips.
Its orientation matches the wrist. This is a simulation tool point, not a measured real-tool calibration.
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
| Tabletop | [0, -0.25, -0.03] | [1.6, 1.2, 0.06] |
| Four legs | X = +/-0.70; Y = -0.75 or 0.25; Z = -0.405 | [0.06, 0.06, 0.69] |

The tabletop and four legs have fixed physical collision shapes and matching RMPflow obstacles.
The requested obstacle margin is 10 mm; this is not a guaranteed clearance.
The floor and visible dome are removed. The empty viewport background is black.
Tabletop color is warm ivory RGB [0.82, 0.80, 0.74], based on the operator reference photo.
Leg color is gray RGB [0.42, 0.44, 0.46].
Table materials have roughness 0.85 and metallic 0.
A 0.35 by 0.35 m overhead light has intensity 100000 and shadows enabled.
Two 2 by 2 m fill lights illuminate the front and side, with intensities 900 and 600.
These lights improve finger visibility without a visible dome or floor.
The base and control coordinates do not move when the scene is created.
A target inside the table can remain unreachable. RMPflow is a local motion algorithm.

### Hand-E assembly: stage 1

The arm now includes the official Isaac 6.2 Hand-E asset:
`https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.2/Isaac/Robots/Robotiq/Hand-E/Robotiq_Hand_E_base.usd`

The asset is referenced at runtime. The project does not copy or edit the shared USD asset.
`IsaacRobot.attach_hand_e()` attaches its base to `wrist_3_link` with a fixed joint.
The combined articulation has six arm joints and two Hand-E sliders.
The arm controller still commands only its original six joints.
The source asset has a 50 mm fingertip gap at joint zero.
Positive joint travel moves the fingers outward, despite source limits of 0 to 0.025 m.
The runtime stage overrides each limit to -0.025 through 0 m.
Zero is open; -0.025 m is closed. The shared USD asset is not modified.
The program starts with the gripper open.
`set_gripper_closure()` accepts a finite number from 0.0 (open) to 1.0 (closed).
The target for each slider is `-closure_ratio * 0.025` meters.
`step()` applies an ArticulationAction to `gripper_indices` through `robot.apply_action()`.
RMPflow controls only the arm. The PhysX drives move the fingers.
Each finger drive retains its 20 N force limit. This is not a calibrated hardware grip force.
Gripper-only input does not call the right-hand pose mapper or clear its anchor.
Arm-only input does not change the gripper target.
After 200 ms without valid left input, hold actual finger positions instead of the old closure target.

The model points its fingers along local +Y. Its mounting face lies at local -Y=-0.091 m.
The mount rotates the asset +90 degrees about X and places its origin 0.091 m along wrist Z.
This aligns the asset mounting face with the wrist flange. It is not a 91 mm adapter plate.
The physical wrist-camera housing and photographed finger dimensions are not reproduced yet.
This is a standard-model assembly, not a dimensionally matched copy of the photographed hardware.

The grasp point is the control point; base coordinates and arm gains stay unchanged.
The asset supplies physical colliders. Four additional spheres on wrist_3_link represent a conservative
fixed Hand-E envelope in RMPflow, with centers at Z=0.025, 0.065, 0.105, and 0.140 m and radius 0.065 m.
The acceptance test checks mesh coverage at both finger endpoints.
Adding the envelope can change avoidance paths near obstacles even though hand mapping is unchanged.

To inspect the assembly without a camera or hand input:

```bash
/home/xiaopeng/.local/share/isaac/current/.venv/bin/python -B \
  /home/xiaopeng/workspace/ur5e-vision-teleop/src/vision_teleop/isaac_simulation.py
```

Check that the gripper stays attached, its fingers point away from the flange, and no part falls.
Close the Isaac window to exit. Use the existing paired launcher for right-hand arm control and left-hand gripper control.

## 7. Verification and current limits

```bash
/home/xiaopeng/miniforge3/envs/ur5e-vision-teleop/bin/python -B -m pytest \
  -q -p no:cacheprovider /home/xiaopeng/workspace/ur5e-vision-teleop/tests/test_hand_stream.py
/home/xiaopeng/.local/share/isaac/current/.venv/bin/python -B \
  /home/xiaopeng/workspace/ur5e-vision-teleop/tests/isaac_acceptance.py
```

The Isaac test must print `ISAAC_ACCEPTANCE_PASSED` and exit with code 0.
Tests cover vision selection, sender silence for UNKNOWN, packet age, packet order, and mode changes.
Isaac tests verify timeout during travel, actual-position hold, and right-input recovery without a jump.
They also cover base pose, USD/URDF agreement, XYZ, orientation, tabletop avoidance, and rendering.
The recovery test includes the 0.0246 rad/s value observed in the reported stalled session.
Small-motion tests do not prove full-workspace performance or physical robot safety.
Human gesture acceptance must include input loss and recovery at several arm poses.

The earlier stop-speed gate could wait indefinitely after movement.
It has been removed. There is no pending mode or velocity gate in the current mapper.
Object grasping, recording, training, and hardware deployment remain future work.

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
- Historical result: Isaac retained targets without input. Superseded by independent 200 ms timeouts.
- Historical result: the arm reached the old target. This behavior is no longer used.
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


Initial Hand-E assembly verification on 2026-10-23 (historical):

- The official Hand-E asset loads with the existing Isaac 6.2 UR5e asset.
- The combined articulation has eight joints and one articulation root.
- The gripper mounting transform stays fixed after arm movement.
- Both finger centers lie farther from the flange than the gripper body center.
- Both sliders remain within 1 mm of their fixed zero target.
- Original XYZ, orientation, ZeroMQ, and retained-target tests pass.
- Tested XYZ errors stay below 1.02 mm; rotation errors stay below 0.00242 rad.
- The blocked-table test has a minimum configured-sphere clearance of 9.05 mm.
- Seven vision and communication tests pass.
- At this initial assembly stage, opening, closing, grasping, and left-hand control were not enabled.
  The later acceptance sections below record their implementation and verification.


### Left-hand control acceptance

Run the existing paired launcher. No new launch argument is required.
Show only the left hand: OPEN must open the fingers; FIST must close them.
Use UNKNOWN or remove the left hand during closure. After 200 ms, hold the actual finger positions.
Move the right hand while the left hand is absent. The gripper target must not change.
Operate both hands. Each hand must update only its assigned target.
The existing preview labels show each hand shape. No new diagnostic overlay is added.
Automated checks use synthetic messages and Isaac physics. Live hand acceptance is separate.
This change does not validate object contact, grip force, or resistance to slip.

Verification on 2026-10-23:
- Nine vision and message tests pass.
- Isaac physics reaches both finger endpoint targets within 1 mm.
- Closing produces a fingertip gap within 1 mm of zero; opening produces a 50 mm gap.
- Mesh vertices at both endpoints remain inside the existing collision spheres.
- Left-only input preserves the arm target. Right-only input preserves the gripper target.
- Original arm motion, silence behavior, table clearance, and rendering checks pass.
- Live left-hand operation remains to be accepted by the operator.

Closure correction on 2026-10-23:
The first test measured finger body centers, not the opposing fingertip surfaces.
It incorrectly accepted a 50 mm gap as closed and a 100 mm gap as open.
The test now measures the distal gripping surfaces in the gripper base frame.
Rendered endpoint images also confirm the corrected opening and closure.


### Independent input timeout: 2026-10-23

Both timers use `INPUT_TIMEOUT_NANOSECONDS = 200_000_000`.
`expire_hand_targets()` runs before new input is applied and before each physics update.
The arm stores six actual joint positions. The gripper stores two actual joint positions.
A stopped gripper has no closure target; it keeps individual finger hold positions.
Position hold is not a guarantee of constant grip force or resistance to slip.
No network heartbeat, UNKNOWN message, or extra thread is added.
The movement scale was 1 during this test.

Timeout verification results:
- Ten message and logic tests pass, including the exact 200 ms boundary.
- One hand does not renew the other timer.
- Isaac cancels both targets during motion and holds the captured actual positions.
- Right OPEN and FIST recovery anchor the actual pose without a target jump.
- Table avoidance and rendering checks pass.
- Real-hand acceptance remains to be performed after restart.


### Manual pick-and-place object

An orange dynamic block is placed at X=0.25 m and Y=-0.45 m on the table.
Its dimensions are 30 by 30 by 120 mm. Its mass is 50 g.
Static friction is 0.8, dynamic friction is 0.6, and restitution is zero.
The narrow width fits the 50 mm gripper opening. The height permits a grip above the table.
The object has physical collision and gravity. It is not attached to the fingers by a fixed joint.
It is not registered as a fixed RMPflow obstacle, because finger contact is intended.
Use right-hand motion to approach its upper section. Use left FIST to close, then lift with the right hand.
Place it back on the table and use left OPEN to release it.
Both independent 200 ms input timeouts remain active.
No floor catches objects pushed off the table. Restart the program to restore the initial scene.
Object settling is tested. Successful manual lifting and placement require operator acceptance.


### Wrist camera preview

A virtual camera is attached at `/World/ur5e/wrist_3_link/WristCamera`.
Its wrist-local position is [0.09, 0, 0.075] meters.
It points toward [0, 0, 0.22] meters with wrist +X as the image up reference.
This side mount clears the gripper body and shows the finger working area.
The focal length is 12 mm. The aperture is 20.955 by 15.71625 mm.
The clipping range is 0.005 to 10 m. Images use 640 by 480 pixels.
These are simulation settings, not calibration values for the real Robotiq camera.

The normal launcher opens a second Isaac viewport named `Wrist Camera`.
Keep the overview for arm motion. Use the wrist view to align the fingers with the object.
The viewport is movable and resizable. Close it without stopping robot control.
Restart the program to restore a closed wrist viewport.
Headless operation creates the camera but no viewport window.
The existing render loop updates both views; no camera stream is sent over ZeroMQ.
Additional rendering can reduce frame rate. No fixed camera rate is guaranteed.

The table is fixed and has collision with explicit friction and zero restitution.
The orange block has mass, gravity, collision, and friction.
Robot links retain their asset rigid-body properties and joint drives.
The camera has no added housing, mass, or collider. It is an optical observation component.
Lights and the target marker are rendering aids, not physical graspable objects.
The scene retains overhead, front, and side illumination without a floor or background dome.
Arm and gripper control, base coordinates, and independent 200 ms timeouts are unchanged.

Wrist camera verification on 2026-10-23:
- Ten message and timeout logic tests pass.
- Isaac motion, physical object settling, camera mount, and 640 by 480 RGB checks pass.
- Open, closed, and near-object images were inspected. Both tips and the object are visible.
- The second viewport opens, closes, and reopens without changing the overview camera.
- A short local test averaged 7.2 ms per physics-plus-two-view-render iteration over 30 iterations.
  This excludes live perception and network input and is not a latency guarantee.
- Manual pick-and-place and live-hand acceptance remain with the operator.


### Grasp-point orientation control

The URDF adds a fixed `grasp_point` link at wrist-local [0, 0, 0.15] m.
XRDF and RMPflow use this link as the controlled tool frame.
`read_pose()` computes its actual pose from the physical wrist pose and this offset.
The USD stage contains the same reference point. It has no mass or collision.
OPEN moves this point. FIST fixes its target position and changes its orientation.
The wrist moves as needed to compensate for the finger offset during rotation.
Actual tracking can have transient error, especially near obstacles or unreachable targets.
Independent left and right 200 ms expiry still holds actual joint positions.
After right timeout, the new anchor is the actual grasp-point pose.

The target marker is 6 mm wide to limit obstruction near the finger working area.
Grasp-point tests rotate each world axis by 0.3 rad and measure position throughout motion.
The first run measured at most 2.52 mm transient drift and less than 1 mm settled position error.
Ten message and logic tests, both 200 ms timeout checks, and camera rendering checks pass.


### Physical grasp contact settings

The table, block, and Hand-E colliders use a 0.002 m contact offset and a zero rest offset.
The contact offset starts contact detection near a surface. It is not a commanded air gap.
The fixed torsional patch radius and its minimum are zero. The old meter-scale defaults are removed.
The table and block retain static friction 0.8, dynamic friction 0.6, and zero restitution.
Finger colliders use static friction 1.0, dynamic friction 0.8, and zero restitution.
These are simulation settings, not measured Hand-E material properties.

Finger collision uses convex decomposition. A single convex hull filled the finger recess
and prevented the block from entering the gripping surfaces in the first grasp test.
The runtime stage makes Hand-E mesh instances editable before it applies these overrides.
The source USD assets do not change. Finger drive limits remain 20 N per joint.
Arm targets, hand messages, grasp-point mapping, and both 200 ms timeouts do not change.

The existing Isaac acceptance script now checks physical grasp and release:
1. Move the open fingers above the block at grasp-point height 0.24 m.
2. Lower the grasp point to 0.095 m with the fingers pointing down.
3. Close the fingers and check that the object prevents full closure.
4. Raise the grasp point to 0.25 m. Check that the block rises more than 0.14 m.
5. Hold for 3 s. Check that block drift stays below 0.002 m.
6. Lower to 0.095 m, open, and move up. Check that the block rests on the table.

This fixture sends direct pose targets through the same RMPflow and joint drives.
It does not move the block by setting its pose. It does not attach the block to the fingers.
It does not renew or bypass hand-message timers. Message timeout tests run separately.
The table-obstacle probe targets an empty area to avoid disturbing the grasp fixture.
A live operator must continue to provide valid left-hand input to retain the closing target.
After 200 ms without left input, the existing logic holds actual finger positions instead.
Automated grasp success does not establish real-hardware grip force or all-object reliability.

Verification on 2026-10-23:
- Full headless Isaac acceptance passed.
- The block rose 0.154839 m. Maximum drift during the 3 s hold was 0.00000421 m.
- The released block returned to the table and remained there after finger retreat.
- OPEN/FIST motion, independent 200 ms expiry, and right-input recovery passed.
- Table avoidance, the fixed base, gripper mount, and wrist RGB checks passed.
- All 10 communication and timeout tests passed. Code checks passed.
These results describe one controlled simulation sequence. Live hand-driven grasp remains
an operator acceptance step. No real hardware was operated.
