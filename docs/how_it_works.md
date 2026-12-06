# How it works

How hand movement in front of a camera becomes UR5e and Hand-E motion. This page explains the
system; how to run it is in [real_robot.md](real_robot.md), and where the code lives is in
[development.md](development.md#code-map).

## 1. System

The **workstation** watches your hands and proposes how the robot should move. **segbot** is
the computer on the robot: it checks each proposal and moves the arm and gripper. They talk over
ROS 1. Blue boxes are this project's code; grey boxes are existing software; rounded boxes are
hardware.

```mermaid
flowchart LR
    subgraph WS["Workstation"]
        Cam(["RealSense camera"]) --> RSSDK["RealSense SDK"]
        RSSDK -->|"color + depth"| Sender["Hand teleop sender"]
        Sender <-->|"image → hand landmarks"| MP["MediaPipe<br/>Hand Landmarker"]
    end
    subgraph SB["segbot"]
        Receiver["Teleop receiver"]
        MoveIt["MoveIt"]
        URDrv["UR ROS driver"]
        RQDrv["Robotiq driver"]
    end
    Sender -->|"ROS 1: hand targets"| Receiver
    Receiver -->|"ROS 1: robot pose"| Sender
    Receiver <-->|"robot pose, FK,<br/>collision check"| MoveIt
    URDrv -->|"joint states"| MoveIt
    Receiver -->|"joint trajectory"| URDrv
    Receiver -->|"open / close"| RQDrv
    URDrv <-->|Ethernet| URBox(["UR control box<br/>+ External Control URCap"])
    URBox --> Arm(["UR5e"])
    RQDrv -->|"USB serial"| Grip(["Hand-E"])
    classDef ours fill:#dbeafe,stroke:#2563eb,color:#000
    classDef lib fill:#f3f4f6,stroke:#6b7280,color:#000
    class Sender,Receiver ours
    class RSSDK,MP,MoveIt,URDrv,RQDrv lib
```

Our code is two programs. The **sender** turns camera frames into hand targets. The **receiver**
checks the targets and runs the arm servo, using MoveIt for the robot model and the UR driver to
move the joints. Section 3 opens each of them up.

### Terms

| Term | Meaning |
| --- | --- |
| Servo (servo loop) | A loop that repeats measure → compare with the target → command a small correction. Ours runs every 20 ms |
| FK, forward kinematics | Joint angles → where the end of the arm is |
| IK, inverse kinematics | Where the end of the arm should be → joint angles |
| Jacobian | Converts small joint motions into small motions of the arm's end. Inverting it turns a wanted end velocity into joint velocities, a step-by-step form of IK |
| `tool0` | Name of the coordinate frame on the UR5e flange, from the standard UR robot model |
| Grasp point | 0.15 m in front of `tool0`, between the fingers. The point that hand targets move |
| Anchor | Hand and robot pose at the start of a gesture. Later motion is measured from it |
| ROS master | Registry where ROS programs find each other. It does not control anything |

### Hardware

segbot is one computer with one ROS master. It runs a driver for each device; the arm and the
wheels each also have their own controller that closes the motor loops.

| Device | Own controller | Driver on segbot | Link to segbot | Used by teleop |
| --- | --- | --- | --- | --- |
| UR5e arm | UR control box | UR ROS driver | Ethernet | Yes |
| Robotiq Hand-E | In the gripper | Robotiq 2F driver | USB serial | Yes |
| Segway RMP 110 base (wheels) | In the base | Segway driver | — | No (keyboard or navigation) |
| SICK TiM laser | In the laser | `sick_tim` | Ethernet | No (navigation) |
| RealSense head camera | — | `realsense2_camera` | USB | No |
| RealSense hand camera | — | On the workstation | USB to the workstation | Yes |

### External systems

| System | Provides |
| --- | --- |
| Intel RealSense SDK | Color and depth streams, depth-to-color alignment, pixel → 3D point |
| MediaPipe Hand Landmarker | Up to two hands per frame: Left/Right label, 21 image landmarks and 21 metric landmarks |
| ROS 1 (master on segbot) | Topics and services between all programs |
| UR ROS driver + External Control URCap | Joint trajectory controller and joint state of the UR5e |
| MoveIt (`manipulator` group) | General ROS motion framework (not a UR SDK). From the UR5e model: current pose, FK, collision and joint-limit checks |
| Robotiq 2F driver | Open/close commands to the Hand-E over USB serial |

## 2. Design

- **Relative control.** Only hand *movement* matters. Each gesture starts from where the robot
  is (the anchor), so the robot never jumps to the hand.
- **Grasp point.** Targets describe a point 0.15 m in front of the robot flange (`tool0`),
  between the fingers. A fist rotates about this point, so a held object stays in place.
- **segbot owns safety.** The workstation can send anything. segbot checks format, order and
  age, limits speed and acceleration, and asks MoveIt about collisions before each command.
- **Fail to rest.** Every arm command already ends at rest 0.25 s later. If anything stops
  (network, workstation, segbot program), the arm stops by itself.
- **Velocity streaming.** The arm servo sends a short trajectory every 20 ms and each replaces the
  previous one, so motion is continuous while targets keep coming.
- **Math without ROS.** Kinematics, servo limits, hand mapping and filtering are plain functions,
  so they are tested offline.

## 3. Pipeline

### Sender (workstation)

```mermaid
flowchart LR
    Camera["Camera"] --> Tracker["Hand tracker"]
    Tracker -->|"left hand: OPEN / FIST"| Out["Publisher"]
    Tracker -->|"right hand: palm XYZ"| Filter["Palm filter"]
    Filter --> Mapper["Pose mapper"]
    Latest["Latest robot pose"] -->|"fresh?"| Mapper
    Mapper --> Out
    Out -->|"left_target, right_target"| SB[["segbot"]]
    SB -->|"current_pose"| Latest
```

| Part | Job |
| --- | --- |
| Camera | Color and depth frames from the RealSense SDK |
| Hand tracker | MediaPipe hands → Left/Right, OPEN/FIST/UNKNOWN, palm XYZ |
| Palm filter | Removes jitter and depth spikes from the right palm |
| Pose mapper | Right-palm movement → grasp-point target pose |
| Latest robot pose | Last `current_pose` from segbot; answers its clock probe |

Every camera frame (up to 60 Hz):

1. **Capture.** 640×480 color and depth; depth aligned to color and converted to meters.
2. **Detect.** The hand model returns each hand's label and landmarks.
3. **Shape.** Four long fingers, thumb ignored. OPEN: every finger joint ≥ 130°.
   FIST: every finger has a joint ≤ 110°. Anything else is UNKNOWN and ignored.
4. **Palm XYZ.** Pixel = mean of the wrist and four finger bases. Depth = median of a 5×5
   window (at least half valid). Deprojected to camera meters.
5. **Left hand.** Exactly one left hand, OPEN or FIST → `left_target` (no depth needed).
6. **Right hand.** Exactly one right hand, OPEN or FIST, with a palm XYZ → palm filter.
   A one-frame jump over 8 cm is dropped (up to 3 frames in a row).
7. **Map.** Only if the latest robot pose is under 200 ms old: the pose mapper turns the palm
   change into a target pose → `right_target`.
8. **Reset.** No right target for 200 ms → anchor and filter reset. Frames older than 200 ms
   are skipped.

The camera window shows the hands, their shapes, palm XYZ and the right-hand status.

#### Hand → target pose

The first right-hand sample of a gesture is the **anchor**: palm position plus robot pose. Later
samples apply the palm change since the anchor. A new anchor is taken when the shape changes
or after a 200 ms gap. Palm change (dx, dy, dz) is in camera coordinates (x right, y down,
z away from the camera).

| Shape | Target change | Limit |
| --- | --- | --- |
| OPEN | Position += `1 × [−dx, −dz, −dy]` | 0.5 m from the anchor; orientation fixed |
| FIST | Rotate by roll, pitch, yaw = `3.5 rad/m × [dz, −dy, dx]` about the robot base axes | 80° per axis; position fixed |

Example: open hand 1 cm right → grasp point 1 cm along −X. Fist 1 cm right → 2.0° yaw.

The target is sent as a full pose (anchor robot pose + hand change), but segbot uses only the
change between targets (step 5 of the arm servo). The robot pose held by the workstation
therefore does not affect motion; it only gates sending: a fresh pose means segbot is running and
the clocks are synchronized.

### Receiver (segbot)

```mermaid
flowchart LR
    WS[["workstation"]] -->|"right_target, left_target"| Inbox["Target inbox"]
    Inbox -->|"latest right target"| Servo["Arm servo, 20 ms"]
    Inbox -->|"left target"| Grip["Gripper command"]
    Servo <-->|"FK, collision check"| MoveIt["MoveIt"]
    Servo -->|"joint trajectory"| UR["UR driver"]
    UR -.->|"desired joints"| Servo
    Grip --> RQ["Robotiq driver"]
    PosePub["Pose publisher, 25 ms"] -->|"current_pose + clock probe"| WS
    MoveIt -->|"tool0 pose"| PosePub
    WS -->|"clock_reply"| Inbox
    classDef lib fill:#f3f4f6,stroke:#6b7280,color:#000
    class MoveIt,UR,RQ lib
```

| Part | Job |
| --- | --- |
| Target inbox | Accepts or discards targets, keeps the clock offset, expires targets after 200 ms |
| Arm servo | Moves the grasp point toward the right-hand target with speed limits and collision checks |
| Gripper command | Opens or closes the Hand-E from the left-hand target |
| Pose publisher | Measured `tool0` pose + grasp offset → `current_pose`, with a clock probe |

Who enforces what: speed, acceleration and joint-speed limits are this project's servo math;
collision and joint-limit checks are MoveIt services; the UR control box keeps its own safety
limits and protective stop underneath.

#### Every target

Accepted only if all hold:

1. Well formed: right has mode OPEN/FIST, finite position and a unit quaternion; left has
   closure 0 or 1.
2. Newer `stamp` than the last accepted target of that side.
3. Age on segbot's clock between 0 and 200 ms (clock offset from section 5).

Otherwise it is discarded with a printed reason. A right target with a new mode stops the arm
first. Accepted targets go to the arm servo (right) or the gripper (left), or are printed as
`PREVIEW` when that mode is not enabled.

#### Arm servo, every 20 ms

1. Take the latest accepted right target. None or older than 200 ms → ramp to rest.
2. Read the controller's **desired** joints and predict them to now.
3. Forward kinematics from MoveIt gives `tool0`; add the grasp offset.
4. First cycle of a gesture: store the anchor (grasp pose and target) and wait.
5. Desired pose = anchor pose + (target − anchor target). segbot also uses only differences.
6. Grasp-point velocity toward it: proportional to the error, capped at the speed limit, braking
   before the goal, changed by at most the acceleration limit per cycle. Errors under
   0.5 mm / 0.3° are ignored.
7. Joint velocities by damped least squares on the UR5e Jacobian; all scaled down together if
   one joint exceeds the joint-speed limit.
8. MoveIt checks the pose at the end of the command. Collision or joint limit → ramp to rest.
9. Send a two-point trajectory: keep this velocity for 0.10 s, at rest at 0.25 s.

#### Gripper

Each accepted left target sets open or close. A command goes to the Hand-E only when the request
changes, with the configured speed and force.

## 4. Data formats

### Coordinate frames

| Frame | Where | Used for |
| --- | --- | --- |
| Camera | RealSense color optical frame: x right, y down, z forward, meters | Palm position |
| `base_footprint` | segbot base | All poses on the wire |
| `tool0` | UR5e flange | MoveIt forward kinematics |
| Grasp point | `tool0` + offset (default 0, 0, 0.15 m in `tool0` axes) | What the targets move |

### Hand observation (inside the workstation)

```json
{"hand_label": "Right", "hand_shape": "OPEN", "pixel_position": [322, 241],
 "camera_position_meters": [0.031, -0.044, 0.512]}
```

`camera_position_meters` is null without valid depth. `hand_shape` is OPEN, FIST or UNKNOWN.

### Messages

All topics are `std_msgs/String` carrying one JSON object, under `/ur5e_teleop/`. Positions are
meters in `base_footprint`; orientations are quaternions `[x, y, z, w]`; `stamp` is the camera
frame time in workstation wall-clock nanoseconds.

| Topic | Direction | Rate | Example |
| --- | --- | --- | --- |
| `current_pose` | segbot → workstation | up to 40 Hz | `{"probe": 812, "offset": 0.0123, "error": 0.0021, "read_at": 1764950000.12, "position": [0.41, -0.12, 0.93], "orientation": [0, 1, 0, 0]}` |
| `clock_reply` | workstation → segbot | one per `current_pose` | `[812, 1764950000.131]` |
| `right_target` | workstation → segbot | camera rate | `{"stamp": 1764950000123456789, "mode": "OPEN", "position": [0.42, -0.12, 0.93], "orientation": [0, 1, 0, 0]}` |
| `left_target` | workstation → segbot | camera rate | `{"stamp": 1764950000123456789, "closure": 1.0}` |

In `current_pose`, `read_at` is segbot wall time (s) of the measurement; `offset` and `error`
are segbot minus workstation wall time and its uncertainty (s), null before the first sync.

### Robot interfaces used by segbot

| Interface | Kind | Use |
| --- | --- | --- |
| `/scaled_pos_joint_traj_controller/state` | subscribe | Desired joint positions and velocities |
| `/scaled_pos_joint_traj_controller/command` | publish `JointTrajectory` | Two-point velocity trajectory |
| `/compute_fk` | MoveIt service | `tool0` pose for given joints |
| `/check_state_validity` | MoveIt service | Collision and joint-limit check |
| MoveIt group `manipulator` | MoveGroupCommander | Measured pose for `current_pose` |
| `/Robotiq2FGripperRobotOutput` | publish | Hand-E position 0 (open) or 255 (closed), speed, force |

## 5. Clock sync

Targets carry workstation time, but segbot judges their age on its own clock, so it measures the
offset between the two wall clocks:

1. Each `current_pose` carries a probe number; segbot remembers when it sent it.
2. The workstation answers on `clock_reply` with the probe and its wall time.
3. Round trips under 20 ms give an estimate: offset = segbot time at mid-trip − workstation
   time; uncertainty = half the round trip + 1 ms.
4. An estimate stays usable for 20 s, its uncertainty growing 0.5 ms per second. A more
   precise or disagreeing estimate replaces it. A step in segbot's own wall clock drops it.

Without a usable estimate, every target is discarded as `clock unavailable`. The workstation
uses the same offset to decide whether the robot pose it holds is fresh.

## 6. Safety behavior

| Event | Result |
| --- | --- |
| Mode not enabled at segbot start | Targets are only printed; nothing moves |
| No accepted right target for 200 ms | Arm ramps to rest within 0.15 s; anchor cleared |
| Right shape changes | Arm ramps to rest, then takes a new anchor |
| Next pose collides or breaks a joint limit | Arm ramps to rest |
| Controller state older than 200 ms, or a MoveIt service fails | Arm ramps to rest; servo retries |
| segbot program, workstation or network stops | The last command ends at rest within 0.25 s |
| No accepted left target for 200 ms | Request forgotten; gripper stays where it is |
| Speed limits above 0.25 m/s, 90 deg/s or 2 rad/s | segbot program refuses to start |
