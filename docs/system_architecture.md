# System Architecture and Flow Diagrams

Updated: 2026-10-24

This document shows the implemented system.
Use the [development handbook](development_handbook.md) for installation, operation, and test results.
Update these diagrams when the corresponding code changes.
A solid arrow shows data or execution flow. A dotted arrow shows a configuration dependency.
The diagrams use Mermaid. View this file in a Markdown viewer with Mermaid support.

## 1. Scope and system boundary

The system controls a UR5e pose with the right hand and Hand-E closure with the left hand.
OPEN controls position. FIST controls orientation through hand translation.
UNKNOWN omits that hand input. If both inputs are absent, no message is sent.
An omitted input does not renew its timer. Each target expires after 200 ms without its own input.
Object grasping, recording, training, and real-robot deployment are not validated.

```mermaid
flowchart LR
    Operator["Operator: right-hand movement and left-hand shape"] --> Camera["RealSense D435i"]
    subgraph Computer["One computer"]
        Vision["Vision process: Python 3.11"]
        Link["ZeroMQ PUB/SUB over local TCP"]
        Isaac["Isaac process: Python 3.12 and Isaac Sim 6.2"]
        Preview["OpenCV camera preview"]
        View["Isaac scene window"]
        Vision --> Link --> Isaac
        Vision --> Preview
        Isaac --> View
    end
    Camera --> Vision
    Preview --> Operator
    View --> Operator
```

There is no robot-state feedback connection to the vision process.
The Isaac process reads robot state directly from its own simulation.
Each process runs its application loop sequentially; the project adds no worker thread.
ZeroMQ, the camera SDK, and other libraries can use internal threads.

## 2. Files and dependencies

```text
ur5e-vision-teleop/
├── README.md
├── pyproject.toml
├── environment.yml
├── requirements/teleop-linux-py311.lock.txt
├── docs/
│   ├── development_handbook.md
│   └── system_architecture.md
├── scripts/run_isaac_teleop.sh
├── src/vision_teleop/
│   ├── __init__.py
│   ├── camera.py
│   ├── hands.py
│   ├── hand_stream.py
│   ├── pose_control.py
│   └── isaac_simulation.py
├── models/
│   ├── hand_landmarker.task
│   └── ur5e_isaac/
│       ├── robot.urdf
│       ├── robot.xrdf
│       ├── rmp_flow.yaml
│       └── LICENSE
└── tests/
    ├── test_hand_stream.py
    └── isaac_acceptance.py
```

The tree shows maintained source files and model inputs. It omits generated metadata and caches.

```mermaid
flowchart TD
    Launch["run_isaac_teleop.sh"] --> Stream["hand_stream.main"]
    Launch --> Sim["isaac_simulation.main"]
    Stream --> Capture["camera.capture_frames"]
    Stream --> Tracker["hands.HandTracker"]
    Stream --> Publish["hand_stream.HandPublisher"]
    Tracker --> Point["camera.pixel_to_point"]
    Sim --> Receive["hand_stream.HandReceiver"]
    Sim --> Robot["isaac_simulation.IsaacRobot"]
    Robot --> Mapper["pose_control.RightHandPoseControl"]
    Robot --> Motion["NVIDIA RmpFlowController"]
    HandModel["hand_landmarker.task"] -.-> Tracker
    RobotFiles["URDF, XRDF, RMPflow YAML"] -.-> Motion
    Asset["Official Isaac 6.2 UR5e and Hand-E USD assets"] -.-> Robot
```

| File | Main responsibility |
| --- | --- |
| [camera.py](../src/vision_teleop/camera.py) | Read frames, align depth, convert a pixel to metric XYZ |
| [hands.py](../src/vision_teleop/hands.py) | Detect hands, classify shape, compute palm position, draw preview |
| [hand_stream.py](../src/vision_teleop/hand_stream.py) | Publish valid observations, receive and validate messages |
| [pose_control.py](../src/vision_teleop/pose_control.py) | Map hand displacement to a robot pose target |
| [isaac_simulation.py](../src/vision_teleop/isaac_simulation.py) | Create the scene, calculate joint commands, advance simulation |

The shared communication module does not import camera libraries in the subscriber path.
Its camera and MediaPipe imports occur inside the vision entry point.

## 3. Vision pipeline and publication order

```mermaid
flowchart TD
    Read["read_frame: obtain color and depth frames"] --> Stamp["Record received_at_ns"]
    Stamp --> Align["Align depth to color pixels"]
    Align --> Convert["Copy images and convert depth to meters"]
    Convert --> Detect["detect_frame: MediaPipe hand landmarks"]
    Detect --> Shape["Classify four long fingers: OPEN, FIST, UNKNOWN"]
    Shape --> Palm["Calculate palm pixel and metric XYZ"]
    Palm --> Select["Select right pose input and left closure independently"]
    Select --> Valid{"At least one valid input?"}
    Valid -- Yes --> Publish["Publish one combined packet"]
    Valid -- No --> Skip["Send nothing"]
    Publish --> Draw["draw_frame: draw saved results"]
    Skip --> Draw
    Draw --> Display["Display preview if enabled"]
    Display --> Exit{"q pressed or frame limit reached?"}
    Exit -- No --> Read
    Exit -- Yes --> Close["Stop camera and close resources"]
```

Color and depth are configured for 640 by 480 pixels at 60 Hz.
Recognition and publication rates depend on processing time.
Publication occurs before drawing. Display work still precedes the next frame read.
Standalone `hands` preview calls `process_frame()`, which performs detection and then drawing.

```mermaid
flowchart LR
    Points["Palm landmarks: 0, 5, 9, 13, 17"] --> Mean["Mean normalized image position"]
    Mean --> Pixel["Integer color pixel: u, v"]
    Pixel --> Window["Aligned depth window: radius 2 pixels"]
    Window --> Valid["Keep finite positive depth values"]
    Valid --> Enough{"At least half the clipped window is valid?"}
    Enough -- No --> Missing["No metric position"]
    Enough -- Yes --> Median["Median depth in meters"]
    Median --> Project["Deproject pixel with aligned intrinsics"]
    Project --> XYZ["Camera XYZ in meters"]
```

MediaPipe world landmarks support shape classification.
RealSense depth supplies the control position; MediaPipe landmark depth does not supply metric control XYZ.
The thumb does not select the mode.

## 4. Data contracts

| Boundary | Data | Units and shape |
| --- | --- | --- |
| Camera to tracker | `rgb`, `aligned_depth`, `depth_m`, `intrinsics`, `received_at_ns` | RGB: 480x640x3 uint8; aligned depth: 480x640 uint16; metric depth: float32 meters |
| Tracker to selection | Hand label, hand shape, palm pixel, camera position | Up to two detected hands; XYZ can be absent |
| Publisher to subscriber | Receipt timestamp, optional right-hand observation, optional gripper_closure | Single-part JSON; XYZ contains three finite numbers in meters |
| Mapper to robot | `mode`, `position_meters`, `orientation_matrix`, `rotation_angles_radians` | Position: length 3; orientation: 3x3 matrix; angles: length 3 |
| Robot to RMPflow | Actual joints, target grasp-point position and orientation, obstacles | Joint angles: radians; target position: meters; quaternion order: w, x, y, z |
| RMPflow to articulation | Six joint positions and velocities | Radians and radians per second |

Normal wire message:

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

The timestamp value above is an example, not a current timestamp.
The example contains right-hand input only.
Add `"gripper_closure": 0.0` for left OPEN or `1.0` for left FIST.
Use `"hand_positions": []` when only left input is valid.
Omit gripper_closure for left UNKNOWN or missing/ambiguous left input.
At least one valid control input is required. No image or robot feedback is sent.
Measurement mode adds `detection_completed_at_ns` and `published_at_ns` on the wire.
The subscriber adds `accepted_at_ns` locally in measurement mode.

## 5. ZeroMQ communication and validation

```mermaid
flowchart TD
    PUB["Vision PUB: bind tcp://127.0.0.1:8765"] --> Queue["CONFLATE: retain latest queued message"]
    Queue --> SUB["Isaac SUB: connect and subscribe to all messages"]
    SUB --> Read["Nonblocking receive: at most 128 reads per call"]
    Read --> Available{"Message available?"}
    Available -- No --> Return["Return latest valid result from this call, or None"]
    Available -- Yes --> Check{"Valid message?"}
    Check -- No --> Discard["Discard without changing accepted timestamp"]
    Discard --> Read
    Check -- Yes --> Save["Update accepted timestamp and latest result"]
    Save --> Read
    Return --> Update{"Valid result returned?"}
    Update -- Yes --> Target["Update robot target"]
    Update -- No --> Retain["Keep target until its independent timeout"]
```

Validation requires a JSON object no larger than 16,384 bytes, an integer timestamp,
and zero or one Right OPEN/FIST record with a finite three-number XYZ list.
An optional gripper_closure must be a finite number from 0 to 1, not a boolean.
An empty hand list requires a valid gripper_closure field.
Message age must be from 0 to 200 ms at receipt.
The timestamp must exceed the last accepted timestamp; duplicates and older messages are rejected.
A separate 200 ms timer cancels each target after its own last accepted input.

Both sockets use CONFLATE and LINGER=0. Messages have one part.
CONFLATE selects the latest arrival, not the latest valid observation; validation follows receipt.
If the latest arrival is invalid, it does not renew either target timer.
PUB/SUB does not confirm delivery or replay history to a new subscriber.
Connection setup and reconnection take time; a new subscriber needs a new valid publication.

## 6. OPEN and FIST business logic

An anchor is the saved hand position and actual grasp-point pose at the start of a mode.
A new valid mode sets a new anchor before it calculates displacement.
No input does not reset the anchor.

```mermaid
flowchart TD
    Input["Accepted hand observation and actual grasp-point pose"] --> Mode{"First input or mode changed?"}
    Mode -- Yes --> Anchor["Save current hand position and actual grasp-point pose"]
    Mode -- No --> Keep["Keep existing anchor"]
    Anchor --> Delta["Hand displacement = current position minus anchor position"]
    Keep --> Delta
    Delta --> Shape{"Hand shape"}
    Shape -- OPEN --> Translation["Map displacement to world XYZ; scale by 1"]
    Translation --> Clamp["Clamp displacement radius to 0.3 m"]
    Clamp --> Position["Target position = anchored position plus displacement; keep anchored orientation"]
    Shape -- FIST --> Rotation["Map displacement to roll, pitch, yaw; scale by 5 rad per meter"]
    Rotation --> Angles["Clamp each angle to plus or minus 80 degrees"]
    Angles --> Orientation["Target orientation = Rz times Ry times Rx times anchored orientation; keep anchored position"]
    Position --> Store["Replace accepted target"]
    Orientation --> Store
```

| Mode | Camera displacement mapping | Fixed part |
| --- | --- | --- |
| OPEN | World XYZ increment = `1 * [dx, dz, -dy]`, then radius clamp | Anchored orientation |
| FIST | Roll, pitch, yaw increments = `5 * [dz, -dy, dx]`, then angle clamp | Anchored position |

Camera X points right, Y points down, and Z points away from the camera.
The mapping is an explicit control convention, not a calibrated camera-to-robot transform.
FIST uses hand translation; the operator does not need to rotate the palm.
The controlled frame is `grasp_point`: wrist-local [0, 0, 0.15] m between the finger tips.
The standard Hand-E model is attached to this wrist. Left-hand input sets its closure target.

```mermaid
flowchart TD
    Wrist["UR5e wrist_3_link: physical mount"] --> Mount["Fixed Hand-E mounting joint"]
    Mount --> Base["Hand-E base_link"]
    Base --> Left["Slider_1: target = -closure * 0.025 m"]
    Base --> Right["Slider_2: target = -closure * 0.025 m"]
    Input["Left OPEN: 0; FIST: 1; UNKNOWN: no field"] --> Target["Stored gripper closure"]
    Target --> Drive["apply_action: gripper_indices only"]
    Drive --> Left
    Drive --> Right
    Planner["RMPflow: six arm joints"] --> Wrist
    Envelope["Fixed Hand-E collision envelope on wrist_3_link"] -.-> Planner
```

The articulation has eight movable joints. RMPflow commands only the six arm joints.
The two sliders follow the stored closure target through force-limited joint drives.
Runtime limits are -0.025 to 0 m: zero opens to 50 mm; negative travel closes the fingertips.
Only the runtime stage overrides the source asset limits.
Gripper-only packets leave the arm target and hand anchor unchanged.
The physical wrist-camera housing and photographed finger dimensions remain unmodeled.
A virtual side-mounted wrist camera supplies a second viewport.
See the handbook for the standard-model mounting transform and assembly limits.

```mermaid
stateDiagram-v2
    [*] --> NoTarget
    NoTarget --> PositionTarget: Valid OPEN; create anchor
    NoTarget --> OrientationTarget: Valid FIST; create anchor
    PositionTarget --> PositionTarget: Valid OPEN; update from existing anchor
    OrientationTarget --> OrientationTarget: Valid FIST; update from existing anchor
    PositionTarget --> OrientationTarget: Valid FIST; create new anchor
    OrientationTarget --> PositionTarget: Valid OPEN; create new anchor
    PositionTarget --> PositionTarget: No right input for less than 200 ms
    OrientationTarget --> OrientationTarget: No right input for less than 200 ms
    PositionTarget --> NoTarget: Right timeout, pause, or missing controller output
    OrientationTarget --> NoTarget: Right timeout, pause, or missing controller output
```

UNKNOWN is a vision result, not a robot control mode.
Before the first target, the robot maintains its initial joints.
After right timeout, capture actual joints and clear the anchor. Recovery starts from the actual pose.
If a target is unreachable, the controller can stop short of it; arrival is not guaranteed.

## 7. Isaac execution and local feedback

```mermaid
flowchart TD
    Loop["Main loop"] --> Playing{"Simulation playing?"}
    Playing -- No --> Pause["Clear target and anchor; render while paused"]
    Pause --> Loop
    Playing -- Yes --> Receive["Read latest valid observation if available"]
    Receive --> Update["Update target only when a valid observation arrives"]
    Update --> Timeout["Check independent 200 ms timers; capture actual joints on expiry"]
    Timeout --> Exists{"Arm target exists?"}
    Exists -- No --> Hold["Maintain initial joints or captured actual joints"]
    Exists -- Yes --> Actual["Read actual joint positions and velocities"]
    Actual --> Target["Convert target matrix to quaternion"]
    Target --> Reset{"Mode changed or controller reset required?"}
    Reset -- Yes --> Init["Reset RMPflow with actual state and target"]
    Reset -- No --> Motion["RMPflow forward calculation"]
    Init --> Motion
    Motion --> Output{"Joint output present?"}
    Output -- No --> Clear["Clear target and anchor; use hold path"]
    Clear --> Hold
    Output -- Yes --> Finite{"Joint commands finite?"}
    Finite -- No --> Error["Raise error and exit"]
    Finite -- Yes --> Apply["Apply joint positions and velocities"]
    Hold --> Apply
    Apply --> Fingers["Apply finger closure target or captured finger hold positions"]
    Fingers --> Physics["Advance physics once"]
    Physics --> Render["Render when due; update target marker"]
    Render --> Schedule["Wait for next scheduled step if time remains"]
    Schedule --> Loop
```

Isaac Stop exits the loop. A controller-reset failure also raises an error.
Actual robot state feeds the next RMPflow calculation inside the Isaac process.
Physics is scheduled at 120 steps/s; the main loop requests rendering about 30 times/s.
Rendering and control share the main loop. Render work can delay the next receive call.
The warm-ivory tabletop and four gray legs have physical collision shapes and matching RMPflow obstacles.
There is no floor or visible background dome. The overhead light and two broad fill lights illuminate the arm and fingers.
An orange dynamic block has gravity, mass, friction, and collision for manual pick and place.
It is not a fixed planner obstacle. Contact and friction must carry it; no attachment is created.
The base stays at the world origin. RMPflow currently uses CPU arrays for motion calculation.

## 8. Execution sequence and timing points

```mermaid
sequenceDiagram
    participant Camera
    participant Vision
    participant ZMQ as ZeroMQ
    participant Isaac
    participant Robot as Simulated UR5e
    Camera->>Vision: RGB-D frame
    Note over Vision: t0: received_at_ns after frame retrieval
    Vision->>Vision: Align depth, detect hands, classify, compute XYZ
    Note over Vision: t1: detection_completed_at_ns
    alt Valid right or left OPEN or FIST
        Note over Vision: t2: published_at_ns before JSON encoding
        Vision->>ZMQ: Publish observation
    else Neither hand has valid control input
        Note over Vision: No publication
    end
    Vision->>Vision: Draw results and display preview
    Isaac->>ZMQ: Nonblocking receive on next main-loop iteration
    alt Valid new message
        ZMQ-->>Isaac: Observation
        Note over Isaac: t3: accepted_at_ns after validation
        Isaac->>Isaac: Map hand position to target
    else No valid new message
        Note over Isaac: Retain accepted target
    end
    Isaac->>Isaac: Calculate joint commands from target and actual state
    Isaac->>Robot: Apply joint commands
    Note over Isaac: t4: last_command_applied_at_ns
    Isaac->>Robot: Advance physics
    Robot-->>Isaac: Actual state for subsequent calculations
    Isaac->>Isaac: Render when due
```

Timing fields are enabled only with `--measure-latency`.
Each process prints one summary at shutdown; the preview has no measurement text.
`t2 - t1` measures detection completion to publication.
`t3 - t2` includes encoding, transport, main-loop scheduling, and validation.
`t4 - t3` measures receipt to command submission, not target arrival.
The measured `t4 - t0` excludes exposure, driver buffering, display presentation, and settling time.
See the handbook for the 2026-10-20 measurement results.

## 9. Start and stop flow

```mermaid
flowchart TD
    Launch["Run run_isaac_teleop.sh"] --> Vision["Start vision Python process"]
    Launch --> Isaac["Start Isaac Python process"]
    Vision --> PUB["Bind publisher; load model; read camera"]
    Isaac --> SUB["Load scene and robot; connect subscriber"]
    PUB --> Run["Processes run independently"]
    SUB --> Run
    Run --> End{"Either process exits, or launcher is interrupted"}
    End --> Signal["Launcher sends TERM to remaining processes"]
    Signal --> Cleanup["Close camera, windows, sockets, and Isaac application"]
```

The launcher forwards `--measure-latency` to both processes.
The `--steps` limit applies to Isaac physics steps, not wall-clock duration.
Press q in the camera preview, close Isaac, or press Ctrl+C to end the paired run.
Automatic ZeroMQ reconnection applies while the subscriber remains running.
The launcher does not restart a failed process; it closes the pair.

## 10. Review rules

- Keep current behavior separate from planned work.
- Change these diagrams when message fields, execution order, or mode rules change.
- Keep setup commands and measured results in the development handbook.
- Keep UNKNOWN silent on the wire.
- Keep accepted targets active when no new valid message arrives.
- Publish before drawing.
- Do not describe configured camera rate as measured recognition rate.
- Do not describe command submission time as robot arrival time.


## Independent left and right timeout

```mermaid
flowchart TD
    Message["Accepted input"] --> Right{"Right data present?"}
    Message --> Left{"Closure present?"}
    Right -- Yes --> RightTime["Renew right timer only"]
    Left -- Yes --> LeftTime["Renew left timer only"]
    Step["Each physics step"] --> Check["Check elapsed time for each hand"]
    Check --> Arm["Right elapsed >= 200 ms: cancel pose and anchor; hold actual arm joints"]
    Check --> Gripper["Left elapsed >= 200 ms: cancel closure; hold actual finger joints"]
    Arm --> Resume["Next right input anchors the actual grasp-point pose"]
```

Times use the Isaac monotonic clock at input acceptance.
No new packet is needed to trigger expiry. Invalid packets renew neither timer.
The hold target is captured once. Hold velocity targets are zero; actual velocity can take time to settle.
The gripper retains two actual joint positions, not an averaged closure ratio.
New input is checked for a preceding timeout before its target is generated.


## Wrist view and physical scene

```mermaid
flowchart LR
    Wrist["Physical wrist_3_link"] --> Camera["Child USD Camera: fixed local transform"]
    Scene["Lit physical scene: arm, fingers, table, dynamic object"] --> Render["Isaac renderer"]
    Camera --> Render
    Render --> Overview["Existing overview viewport"]
    Render --> Preview["Wrist Camera viewport: 640 x 480"]
```

The camera follows the wrist transform. Its image does not enter the hand-control network.
Both viewports update in the existing render loop. Headless tests capture RGB without a window.
Lights and the camera have no physical housing. They do not introduce collision obstacles.
The table has fixed collision; the pick object has dynamic collision, gravity, mass, and friction.


## Fixed grasp-point rotation

```mermaid
flowchart LR
    Fist["FIST hand displacement: 5 rad/m"] --> Target["Fixed grasp position and new orientation"]
    Target --> RMP["RMPflow tool_frame: grasp_point"]
    RMP --> Joints["Six arm joint targets"]
    Joints --> Wrist["Wrist translates and rotates"]
    Wrist --> Tip["Finger midpoint tracks the fixed target position"]
```

The wrist and grasp point share orientation. Their position offset is 0.15 m along wrist +Z.
The camera remains mounted on the wrist. It moves with the compensated wrist motion.


## Physical grip and release

```mermaid
flowchart LR
    Left["Valid left OPEN or FIST"] --> Target["Existing finger target"]
    Target --> Drive["Two force-limited joint drives"]
    Drive --> Fingers["Finger colliders: convex decomposition"]
    Fingers --> Contact["Physical contact and friction with the block"]
    Contact --> Lift["Block follows when contact supports its weight"]
    Open["OPEN separates the fingers"] --> Release["Block is released and rests on the table"]
    Timeout["No valid left input for 200 ms"] --> Hold["Replace target with actual finger positions"]
    Hold --> Drive
```

The block remains a separate 0.05 kg rigid body throughout the grasp.
No fixed attachment, parent change, or object pose command creates the grip.
Contact offsets are 2 mm for the table, block, and Hand-E colliders; rest offsets are zero.
Finger static and dynamic friction are 1.0 and 0.8. Restitution is zero.
These settings do not change RMPflow obstacle margins or hand-control timing.
