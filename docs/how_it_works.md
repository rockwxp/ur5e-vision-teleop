# How it works

How hand movement in front of a camera becomes UR5e and Hand-E motion, from the big picture down
to the details. How to run it is in [real_robot.md](real_robot.md); where the code lives is in
[development.md](development.md#code-map).

## 1. Overview

Two computers. The **workstation** watches your hands with a camera and sends how the hand moved.
**segbot**, the computer on the robot, checks each message and moves the arm and gripper. They talk
over ROS 1; the ROS master runs on segbot.

```mermaid
flowchart TB
    subgraph WS["Workstation · teleop sender"]
        direction LR
        Cam["RealSense RGB-D<br/>color + depth"] --> MP["Hand tracker: MediaPipe<br/>palm pixel, hand shape"]
        MP --> XYZ["Hand tracker: palm XYZ<br/>depth at the palm pixel"]
        XYZ --> Map["Palm filter + mapper<br/>change since anchor"]
        Map --> Pub["Publisher<br/>right + left targets"]
    end
    subgraph SB["segbot · teleop receiver, every 20 ms"]
        direction TB
        Inbox["Target inbox<br/>latest per side"]
        URin["UR driver<br/>desired q (6)"]
        Grip["Gripper command<br/>→ Robotiq Hand-E"]
        Target["Target point<br/>anchor + hand change"]
        FK["MoveIt FK<br/>grasp point now"]
        J["MoveIt Jacobian<br/>J (6×6) at q"]
        Speed["Speed from error<br/>v (6), limited"]
        Qd["Joint speeds<br/>q̇ = J⁻¹ × v"]
        Traj["Two-point trajectory<br/>q + q̇·0.10, rest at 0.25 s"]
        Check["MoveIt collision check"]
        URout["UR driver + UR5e arm<br/>runs the trajectory"]
        Inbox -->|left| Grip
        Inbox -->|right| Target
        URin --> FK
        URin --> J
        FK -.->|anchor, once| Target
        Target --> Speed
        FK --> Speed
        Speed --> Qd
        J --> Qd
        Qd --> Traj --> Check --> URout
    end
    WS -->|"right_target, left_target (ROS)"| SB
    classDef ours fill:#dbeafe,stroke:#2563eb,color:#000
    classDef lib fill:#f3f4f6,stroke:#6b7280,color:#000
    class XYZ,Map,Pub,Inbox,Grip,Target,Speed,Qd,Traj ours
    class Cam,MP,URin,FK,J,Check,URout lib
    style WS fill:none,stroke:#9ca3af,stroke-dasharray:4 3
    style SB fill:none,stroke:#9ca3af,stroke-dasharray:4 3
```

Blue is this project's code; grey is existing software and hardware. Each computer runs one
program of ours; the boxes inside are its parts. The dashed arrow is used once per gesture: the
grasp point at the gesture's start becomes the anchor. No position-level IK is solved anywhere.

| Part | Runs on | Job |
| --- | --- | --- |
| RealSense RGB-D camera | workstation (USB) | Color image plus a depth value for every pixel, 60 frames per second |
| Hand tracker | workstation | MediaPipe finds the hands and their landmarks; our code labels each hand OPEN or FIST and gets the palm's 3D position from the depth |
| Palm filter | workstation | Smooths the right palm position and drops one-frame depth jumps |
| Motion mapper | workstation | Turns the right palm's change since the gesture began into a grasp-point translation (OPEN) or rotation (FIST) |
| Publisher | workstation | Sends `right_target` and `left_target` to segbot |
| Target inbox | segbot | Keeps only fresh, well-formed targets; forgets them 200 ms after the last one |
| Arm servo | segbot | Every 20 ms, moves the grasp point a small, speed-limited step toward the target |
| Gripper command | segbot | Opens or closes the Hand-E when the left hand changes |
| MoveIt | segbot | Holds the UR5e model. Answers: where is the flange for these joint angles, what is the Jacobian there, and do they collide |
| UR driver + UR5e arm | segbot (Ethernet to the arm) | Runs the joint trajectories and reports the joint angles |
| Robotiq driver + Hand-E | segbot (USB serial to the gripper) | Opens and closes the gripper |

| Your hand | Robot |
| --- | --- |
| Right hand open, moving | Gripper moves the same way |
| Right hand fist, moving | Gripper turns in place |
| Left hand open / fist | Gripper opens / closes |

## 2. One example, end to end

You hold your right hand open and move it 3 cm to the right. The arm numbers
come from the servo code, assuming the arm follows each command exactly.

```mermaid
flowchart LR
    A["Camera frame"] -->|"palm at x = 0.03 m"| B["Motion mapper"]
    B -->|"right_target<br/>translation [-0.03, 0, 0]"| C["Target inbox"]
    C -->|"accepted"| D["Arm servo"]
    D -->|"every 20 ms:<br/>joint trajectory"| E["UR driver + UR5e arm"]
```

1. **Camera → hand tracker** (workstation). Palm position in camera coordinates, meters. When
   the gesture began: `[0.00, 0.00, 0.50]` (the workstation's anchor). Now:
   `{"hand_label": "Right", "hand_shape": "OPEN", "camera_position_meters": [0.03, 0.00, 0.50]}`
2. **Motion mapper.** Palm change = `[0.03, 0, 0]`. Right in the camera is −X for the robot:
   `{"stamp": 1764950000123456789, "mode": "OPEN", "translation": [-0.03, 0, 0], "rotation": [0, 0, 0, 1]}`
3. **Target inbox** (segbot). Well formed, newer than the last one, 12 ms old → accepted.
4. **Arm servo.** segbot's anchor, stored on the first target of the gesture: grasp point at
   `[0.40, -0.10, 0.90]` in `base_footprint`, translation `[0, 0, 0]`. Target = anchor grasp
   point + (`[-0.03, 0, 0]` − `[0, 0, 0]`) = `[0.37, -0.10, 0.90]`. Every 20 ms it measures
   where the grasp point is and sends a short joint trajectory toward the target:

   | Time | Distance left | Grasp-point speed |
   | --- | --- | --- |
   | 0.02 s | 30 mm | 10 mm/s (speeding up) |
   | 0.20 s | 19 mm | 84 mm/s |
   | 0.60 s | 4 mm | 16 mm/s (braking) |
   | 1.1 s | 0.5 mm | stopped |

## 3. Design choices

- **Send only the hand motion.** The workstation never needs the robot's pose. segbot adds the
  hand motion to the anchor, so the arm never jumps when a gesture starts.
- **Move the grasp point.** Motion is for the point between the fingertips, 0.15 m in front of
  the flange. A fist turns about this point, so a held object stays in place.
- **segbot owns safety.** The workstation can send anything. segbot checks every message,
  limits speed and acceleration, and asks MoveIt about collisions before each command.
- **Small steps, not one big IK solve.** The hand keeps moving, so every 20 ms the arm servo takes
  a small, speed-limited step toward the latest target (section 5). This keeps motion smooth and
  never flips the elbow between IK solutions.
- **Fail to rest.** Every arm command ends at rest 0.25 s later. If anything stops (network,
  workstation, segbot program), the arm stops by itself.
- **No home-made robot model.** FK, the Jacobian and the collision check all come from MoveIt's
  UR5e model, so they always agree.
- **Math without ROS.** Servo limits, hand mapping and filtering are plain functions, tested
  offline.

## 4. Workstation: teleop sender

The workstation part of the section 1 diagram. Every camera frame (up to 60 Hz):

1. **Capture.** 640×480 color and depth; depth aligned to color, in meters.
2. **Detect.** MediaPipe returns each hand's label (Left/Right) and landmarks.
3. **Shape.** Four long fingers, thumb ignored. OPEN: every finger joint ≥ 130°. FIST: every
   finger has a joint ≤ 110°. Anything else is UNKNOWN and ignored.
4. **Palm XYZ.** Pixel = mean of the wrist and the four finger bases. Depth = median of a 5×5
   window (at least half valid). Converted to meters in camera coordinates.
5. **Left hand.** Exactly one left hand, OPEN or FIST → `left_target`.
6. **Right hand.** Exactly one right hand, OPEN or FIST, with a palm XYZ → palm filter (One Euro
   smoothing; a one-frame jump over 8 cm is dropped, up to 3 frames in a row).
7. **Map** the palm change since the anchor → `right_target`:

   | Shape | Motion sent (palm change dx, dy, dz in camera axes) | Limit |
   | --- | --- | --- |
   | OPEN | translation = `[−dx, −dz, −dy]` | 0.5 m |
   | FIST | rotation by roll, pitch, yaw = `3.5 rad/m × [dz, −dy, dx]` | 80° per axis |

   Camera axes: x right, y down, z away from the camera. Fist 1 cm right → 2.0° yaw.
8. **Reset.** A new anchor when the shape changes or after 200 ms without a right target. Frames
   older than 200 ms are not sent.

## 5. segbot: teleop receiver

The segbot part of the section 1 diagram.

### Target inbox

A target is accepted only if:

1. It is well formed: right has mode OPEN/FIST, a finite translation and a unit quaternion; left
   has closure 0 or 1.
2. Its `stamp` is newer than the last accepted one of that side.
3. It is under 200 ms old by segbot's clock (section 7).

Otherwise it is discarded with a printed reason. Each side expires 200 ms after its last accepted
target. Without `--enable-*` options, accepted targets are only printed as `PREVIEW`.

### Arm servo, every 20 ms

1. Take the latest right target. None → ramp to rest.
2. Read the joint angles the UR controller is executing (its **desired** joints, predicted to
   now). They lead the measured joints, so each command continues smoothly from the last.
3. Ask MoveIt for the `tool0` pose (FK) and add the grasp offset → where the grasp point is now.
   Ask MoveIt for the grasp point's Jacobian at these joints. On the first cycle after start,
   check this Jacobian against small joint steps through MoveIt FK; if they disagree, the arm
   never moves.
4. First cycle of a gesture: store the anchor (this grasp-point pose and this target) and wait.
5. Target pose = anchor pose moved by (this target − anchor target).
6. Grasp-point velocity toward the target: proportional to the distance left, at most the speed
   limit, braking before the goal, changing by at most the acceleration limit per cycle. Under
   0.5 mm / 0.3° counts as arrived.
7. Joint velocities = J⁻¹ × that velocity (damped near singularities). If one joint would exceed the
   joint-speed limit, all are scaled down together, so the direction stays the same.
8. MoveIt checks the joint angles at the end of the command. Collision or joint limit → ramp to
   rest.
9. Send a two-point trajectory: keep this velocity for 0.10 s, then slow down evenly to rest at
   0.25 s. The next cycle replaces it after 20 ms, so the rest point is reached only if commands
   stop.

**Ramp to rest** is a one-point trajectory: velocity zero at 0.15 s. It also clears the anchor,
so the next target starts a new gesture from wherever the arm stopped.

### Gripper

The latest left target sets open or close. A command goes to the Hand-E when the request
changes, or on the first request after a 200 ms gap, with the configured speed and force.

## 6. Messages and interfaces

### Coordinate frames

| Frame | Where | Used for |
| --- | --- | --- |
| Camera | RealSense color optical frame: x right, y down, z forward, meters | Palm position |
| `base_footprint` | segbot base | Axes of every translation and rotation on the wire |
| `tool0` | UR5e flange | MoveIt FK |
| Grasp point | `tool0` + (0, 0, 0.15 m) in `tool0` axes, set by `--grasp-offset` | What the motion moves |

### Topics between the computers

`std_msgs/String` carrying JSON, under `/ur5e_teleop/`. `stamp` is the camera frame time in
workstation wall-clock nanoseconds.

| Topic | Rate | Example |
| --- | --- | --- |
| `right_target` | camera rate | `{"stamp": 1764950000123456789, "mode": "OPEN", "translation": [-0.01, -0.03, 0.02], "rotation": [0, 0, 0, 1]}` |
| `left_target` | camera rate | `{"stamp": 1764950000123456789, "closure": 1.0}` |

`translation` (meters) and `rotation` (quaternion `[x, y, z, w]`) are the grasp-point motion since
the gesture began, in `base_footprint` axes. OPEN sends no rotation; FIST sends no translation.
`closure` is 0 (open) or 1 (closed).

### Robot interfaces used by segbot

| Interface | Kind | Use |
| --- | --- | --- |
| `/scaled_pos_joint_traj_controller/state` | subscribe | Desired joint angles and velocities |
| `/scaled_pos_joint_traj_controller/command` | publish `JointTrajectory` | Two-point trajectory |
| `/compute_fk` | MoveIt service | `tool0` pose for given joints |
| `get_jacobian_matrix` | MoveIt Python API (local, no service call) | Grasp-point Jacobian for given joints, in the frame of `ur5e_base_link` |
| `/check_state_validity` | MoveIt service | Collision and joint-limit check |
| `/Robotiq2FGripperRobotOutput` | publish | Hand-E position 0 (open) or 255 (closed), speed, force |

## 7. Safety

### How old is a target?

Each target carries its camera frame time (`stamp`, workstation clock). segbot computes
age = its own clock − `stamp` and discards targets 200 ms or older, so a target delayed on the way
cannot move the arm late. Both clocks are kept equal with NTP
([real_robot.md](real_robot.md#time-sync-once)). A stamp more than 5 ms in the future means the
clocks disagree, and the target is discarded.

### The 200 ms limits

| Check | Where | Age = now − ... | At 200 ms |
| --- | --- | --- | --- |
| Frame age | workstation | when the frame reached the workstation | Frame not sent |
| Target age | segbot, on arrival | the target's `stamp` | Target discarded |
| Target expiry | segbot, every 2 ms and every servo cycle | when segbot accepted the latest target of that side | Right: arm ramps to rest. Left: request forgotten |
| Controller state | segbot, every servo cycle | when the latest UR controller state arrived | Arm ramps to rest |
| Gesture gap | workstation | the last right target sent | New anchor |

### What happens when

| Event | Result |
| --- | --- |
| Mode not enabled at segbot start | Targets are only printed; nothing moves |
| Right targets stop for 200 ms | Arm ramps to rest within 0.15 s; anchor cleared |
| Right shape changes | Arm ramps to rest, then takes a new anchor |
| Next pose collides or breaks a joint limit | Arm ramps to rest |
| Controller state older than 200 ms, a MoveIt service fails, or the MoveIt Jacobian fails its check | Arm ramps to rest; servo retries next cycle |
| segbot program, workstation or network stops | The last command ends at rest within 0.25 s |
| Left targets stop for 200 ms | Request forgotten; gripper stays where it is |
| Speed limits above 0.25 m/s, 90 deg/s or 2 rad/s | segbot program refuses to start |

Underneath, the UR control box keeps its own safety limits and protective stop.

## 8. Reference

### Terms

| Term | Meaning |
| --- | --- |
| Flange | The round mounting plate at the end of the arm's last joint. The gripper is bolted to it |
| `tool0` | The coordinate frame on the flange. Its z axis points out toward the fingers |
| Grasp point | The point 0.15 m along `tool0` z, roughly between the fingertips |
| Anchor | The start of a gesture. The workstation stores the palm position; segbot stores the grasp-point pose and that first target |
| FK, forward kinematics | Joint angles → where the flange is |
| IK, inverse kinematics | Where the flange should be → joint angles |
| Jacobian | Converts joint velocities into flange velocity. Inverted, it turns a wanted velocity into joint velocities |
| Servo loop | Repeats: measure → compare with the target → command a small correction |

### Hardware

| Device | Driver on segbot | Link | Used by teleop |
| --- | --- | --- | --- |
| UR5e arm (UR control box) | UR ROS driver + External Control program on the pendant | Ethernet | Yes |
| Robotiq Hand-E | Robotiq 2F driver | USB serial | Yes |
| RealSense hand camera | — (on the workstation) | USB to the workstation | Yes |
| Segway RMP 110 base | Segway driver | — | No (keyboard or navigation) |
| SICK TiM laser | `sick_tim` | Ethernet | No (navigation) |
| RealSense head camera | `realsense2_camera` | USB | No |

### External software

| Software | What it does here |
| --- | --- |
| RealSense SDK | Streams color and depth, aligns them, turns a pixel + depth into a 3D point |
| MediaPipe Hand Landmarker | Finds up to two hands in an image: Left/Right and 21 landmarks each |
| ROS 1 | Carries topics and services between all programs |
| UR ROS driver + External Control | Runs the joint trajectory controller on segbot; the pendant program lets it command the arm |
| MoveIt | ROS motion framework with the UR5e model (URDF, SRDF). Only FK, the Jacobian and the collision check are used |
| Robotiq 2F driver | Talks to the Hand-E over USB serial |
