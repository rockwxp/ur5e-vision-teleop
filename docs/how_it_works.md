# How it works

How hand movement in front of a camera becomes UR5e and Hand-E motion. This page explains the
system; how to run it is in [real_robot.md](real_robot.md), and where the code lives is in
[development.md](development.md#code-map).

## 1. System

The **workstation** watches your hands and sends how the hand moved. **segbot** is the computer
on the robot: it checks each message and moves the arm and gripper. Blue boxes are this
project's code; grey boxes are existing software and hardware.

```mermaid
flowchart LR
    subgraph WS["Workstation"]
        Cam["RealSense camera"]
        subgraph Sender["Teleop sender"]
            Tracker["Hand tracker<br/>(MediaPipe)"]
            Mapper["Motion mapper"]
            Pub["Publisher"]
        end
    end
    subgraph SB["segbot (ROS master)"]
        subgraph Receiver["Teleop receiver"]
            Inbox["Target inbox"]
            Servo["Arm servo"]
            GripCmd["Gripper command"]
        end
        MoveIt["MoveIt"]
        URD["UR driver"]
        RQD["Robotiq driver"]
    end
    subgraph HW["Robot hardware"]
        Arm["UR control box<br/>+ UR5e arm"]
        HandE["Hand-E gripper"]
    end
    Cam -->|"color + depth"| Tracker
    Tracker -->|"right palm XYZ"| Mapper
    Tracker -->|"left hand shape"| Pub
    Mapper -->|"hand increment"| Pub
    Pub -->|"right_target, left_target"| Inbox
    Inbox <-.->|"clock_probe, clock_reply"| Pub
    Inbox -->|"right target"| Servo
    Inbox -->|"left target"| GripCmd
    Servo <-->|"joint angles → tool0 pose, valid?"| MoveIt
    Servo -->|"joint trajectory"| URD
    URD -->|"joint state"| Servo
    URD --> Arm
    GripCmd -->|"open / close"| RQD
    RQD --> HandE
    classDef ours fill:#dbeafe,stroke:#2563eb,color:#000
    classDef lib fill:#f3f4f6,stroke:#6b7280,color:#000
    class Tracker,Mapper,Pub,Inbox,Servo,GripCmd ours
    class Cam,MoveIt,URD,RQD,Arm,HandE lib
```

| Module | Runs on | Job |
| --- | --- | --- |
| Hand tracker | workstation | Finds both hands in each camera frame: left or right, OPEN or FIST, palm position in meters |
| Motion mapper | workstation | Right palm movement since the gesture began → hand increment (translation for OPEN, rotation for FIST) |
| Publisher | workstation | Sends `right_target` and `left_target` with the frame time; answers clock probes |
| Target inbox | segbot | Accepts only well-formed, in-order targets under 200 ms old; stops a side when its targets stop. Measures the clock difference to judge the age |
| Arm servo | segbot | Every 20 ms moves the grasp point toward anchor + hand increment, with speed and acceleration limits |
| Gripper command | segbot | Left hand OPEN/FIST → open or close the Hand-E |
| MoveIt | segbot | Answers two questions about the UR5e model: where is `tool0` for these joints, and do these joints collide |
| UR driver | segbot | Executes joint trajectories on the arm and reports joint state |
| Robotiq driver | segbot | Sends open/close to the Hand-E over USB |

Every arrow between programs is a ROS 1 topic or service; the one ROS master runs on segbot.
The sections below open each part: design (2), each program step by step (3), messages (4),
the clock (5) and safety (6).

### Terms

| Term | Meaning |
| --- | --- |
| Flange | The round mounting plate at the end of the arm's last joint. The gripper is bolted to it. (The fixed part on the table is the base.) |
| `tool0` | The coordinate frame on the flange, named in the standard UR robot model. Its origin is the flange face and its z axis points out of the flange, toward the fingers |
| Grasp point | The point 0.15 m along `tool0` z: roughly between the Hand-E fingertips. Hand motion moves this point, and a fist rotates about it |
| Anchor | The start of a gesture. The workstation stores the palm position; segbot stores the grasp-point pose. Motion is measured from it |
| FK, forward kinematics | Joint angles → where the grasp point is |
| IK, inverse kinematics | Where the grasp point should be → joint angles |
| Jacobian | Converts small joint motions into small motions of the grasp point. Inverting it turns a wanted grasp-point velocity into joint velocities |
| Velocity-level IK | IK done one small step at a time: wanted grasp-point velocity → joint velocities, through the Jacobian. This is how the arm servo moves the arm |
| Servo (servo loop) | A loop that repeats: measure → compare with the target → command a small correction. Ours runs every 20 ms |
| ROS master | Registry where ROS programs find each other. It does not move anything |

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

### External software

| Software | What it does here | In → out |
| --- | --- | --- |
| RealSense SDK | Streams the camera, aligns depth to color, turns a pixel + depth into a 3D point | camera → color image, depth image; pixel → XYZ |
| MediaPipe Hand Landmarker | Finds up to two hands in an image | color image → per hand: Left/Right, 21 image landmarks, 21 metric landmarks |
| ROS 1 | Carries topics and services between all programs | — |
| UR ROS driver + External Control URCap | Runs the joint trajectory controller; the URCap program on the pendant lets the driver command the arm | joint trajectory → arm motion; arm → joint state |
| MoveIt | General ROS motion framework (not a UR product). Holds the UR5e model: links, joints and collision shapes (URDF), the `manipulator` joint group and which link pairs never collide (SRDF). We use only two of its services; its planner and IK are not used | joint angles → `tool0` pose (FK); joint angles → valid or not (collisions, joint limits) |
| Robotiq 2F driver | Talks to the Hand-E over USB serial | position 0–255, speed, force → finger motion |

## 2. Design

- **Relative control.** The workstation sends only how the hand moved since the gesture began.
  segbot adds that to where the grasp point was when it first saw the gesture, so the robot never
  jumps and the workstation never needs the robot's pose.
- **Grasp point.** Motion is for a point between the fingers, not the flange. A fist rotates
  about this point, so a held object stays in place.
- **segbot owns safety.** The workstation can send anything. segbot checks format, order and
  age, limits speed and acceleration, and asks MoveIt about collisions before each command.
- **Velocity-level IK, not one-shot IK.** Solving IK once for the final pose and sending the
  arm there would ignore that the hand keeps moving, give no control over speed and
  acceleration, and can jump between IK solutions (an elbow flipping). Instead, every 20 ms:

  1. Read the joint angles the UR controller is executing.
  2. FK: where the grasp point is now.
  3. Error = target pose − current pose.
  4. Error → grasp-point velocity, capped in speed and acceleration.
  5. Jacobian → six joint velocities.
  6. Send them to the UR controller as a short joint trajectory.

  The UR controller we use accepts only joint trajectories, not poses. That is why the servo
  needs the current joint angles and FK. Smoothness comes from the limits in step 4, not from
  the Jacobian.
- **Fail to rest.** Every arm command already ends at rest 0.25 s later. If anything stops
  (network, workstation, segbot program), the arm stops by itself.
- **Math without ROS.** Kinematics, servo limits, hand mapping and filtering are plain functions,
  so they are tested offline.

## 3. Pipeline

### Sender (workstation)

```mermaid
flowchart LR
    Camera["Camera"] --> Tracker["Hand tracker"]
    Tracker -->|"left hand: OPEN / FIST"| Out["Publisher"]
    Tracker -->|"right hand: palm XYZ"| Filter["Palm filter"]
    Filter --> Mapper["Motion mapper"]
    Mapper -->|"translation, rotation"| Out
    Out -->|"left_target, right_target"| SB[["segbot"]]
    SB -->|"clock_probe"| Clock["Clock reply"]
    Clock -->|"clock_reply"| SB
```

| Part | In → out |
| --- | --- |
| Camera | RealSense → color image, depth in meters, frame time |
| Hand tracker | color image + depth → per hand: Left/Right, OPEN/FIST/UNKNOWN, palm XYZ |
| Palm filter | right palm XYZ → smoothed XYZ, or nothing for a depth spike |
| Motion mapper | smoothed palm XYZ → grasp-point translation and rotation since the anchor |
| Clock reply | probe number → probe number + workstation wall time |

Every camera frame (up to 60 Hz):

1. **Capture.** 640×480 color and depth; depth aligned to color and converted to meters.
2. **Detect.** MediaPipe returns each hand's label and landmarks.
3. **Shape.** Four long fingers, thumb ignored. OPEN: every finger joint ≥ 130°.
   FIST: every finger has a joint ≤ 110°. Anything else is UNKNOWN and ignored.
4. **Palm XYZ.** Pixel = mean of the wrist and four finger bases. Depth = median of a 5×5
   window (at least half valid). Deprojected to camera meters.
5. **Left hand.** Exactly one left hand, OPEN or FIST → `left_target` (no depth needed).
6. **Right hand.** Exactly one right hand, OPEN or FIST, with a palm XYZ → palm filter.
   A one-frame jump over 8 cm is dropped (up to 3 frames in a row).
7. **Map.** The motion mapper turns the palm change since the anchor into a grasp-point motion
   → `right_target`.
8. **Reset.** No right target for 200 ms → anchor and filter reset. Frames older than 200 ms
   are skipped.

The camera window shows the hands, their shapes, palm XYZ and the right-hand status.

#### Hand → motion

The first right-hand sample of a gesture is the **anchor**. Later samples send the palm change
since the anchor. A new anchor is taken when the shape changes or after a 200 ms gap. Palm change
(dx, dy, dz) is in camera coordinates (x right, y down, z away from the camera); the result is in
robot base axes.

| Shape | Motion sent | Limit |
| --- | --- | --- |
| OPEN | translation = `1 × [−dx, −dz, −dy]`; no rotation | 0.5 m |
| FIST | rotation by roll, pitch, yaw = `3.5 rad/m × [dz, −dy, dx]` about the base axes; no translation | 80° per axis |

Example: open hand 1 cm right → grasp point 1 cm along −X. Fist 1 cm right → 2.0° yaw.

### Receiver (segbot)

```mermaid
flowchart LR
    WS[["workstation"]] -->|"right_target, left_target"| Inbox["Target inbox"]
    Inbox -->|"latest right target"| Servo["Arm servo, every 20 ms"]
    Inbox -->|"latest left target"| Grip["Gripper command"]
    UR["UR driver<br/>(trajectory controller)"] -->|"desired joint angles<br/>and velocities"| Servo
    Servo -->|"joint angles"| FK["MoveIt<br/>/compute_fk"]
    FK -->|"tool0 pose"| Servo
    Servo -->|"joint angles at the<br/>end of the command"| Valid["MoveIt<br/>/check_state_validity"]
    Valid -->|"valid or not"| Servo
    Servo -->|"two-point joint trajectory,<br/>or ramp to rest"| UR
    UR -->|"motion"| Arm["UR5e arm"]
    Grip -->|"position, speed, force"| RQ["Robotiq driver"]
    RQ --> Hand["Hand-E"]
    Probe["Clock probe, every 25 ms"] -->|"clock_probe"| WS
    WS -->|"clock_reply"| Inbox
    classDef lib fill:#f3f4f6,stroke:#6b7280,color:#000
    class UR,FK,Valid,Arm,RQ,Hand lib
```

| Part | In → out |
| --- | --- |
| Target inbox | target messages, clock replies → accepted targets; expires each side after 200 ms |
| Arm servo | latest right target (inbox), desired joints (UR driver), `tool0` pose and validity (MoveIt) → joint angles to MoveIt; a joint trajectory to the UR driver |
| Gripper command | left target → Robotiq command when the request changes |
| Clock probe | every 25 ms → the next probe number (1, 2, 3, ...); the workstation sends it back with its wall time |

All parts run inside the one receiver program on segbot. MoveIt and the UR driver are separate
ROS programs on segbot, started by the bringup launch. MoveIt only answers the arm servo's
questions; it never commands the arm.

Who enforces what: speed, acceleration and joint-speed limits are this project's servo math;
collision and joint-limit checks are MoveIt services; the UR control box keeps its own safety
limits and protective stop underneath.

#### Every target

Accepted only if all hold:

1. Well formed: right has mode OPEN/FIST, a finite translation and a unit quaternion; left has
   closure 0 or 1.
2. Newer `stamp` than the last accepted target of that side.
3. Age on segbot's clock between 0 and 200 ms (section 5).

Otherwise it is discarded with a printed reason. A right target with a new mode stops the arm
first. Accepted targets go to the arm servo (right) or the gripper (left), or are printed as
`PREVIEW` when that mode is not enabled.

#### Arm servo, every 20 ms

1. Take the latest accepted right target. None or older than 200 ms → ramp to rest.
2. Read the controller's **desired** joints and predict them to now.
3. FK from MoveIt gives `tool0`; add the grasp offset → measured grasp point.
4. First cycle of a gesture: store the anchor (grasp-point pose and this target's motion) and wait.
5. Desired pose = anchor pose moved by (this motion − anchor motion). Using the difference means
   it does not matter which target segbot saw first.
6. Grasp-point velocity toward the desired pose: proportional to the error, capped at the speed
   limit, braking before the goal, changed by at most the acceleration limit per cycle. Errors
   under 0.5 mm / 0.3° are ignored.
7. Joint velocities from the Jacobian of our own UR5e model (damped least squares); all scaled
   down together if one joint exceeds the joint-speed limit.
8. MoveIt checks the joints at the end of the command. Collision or joint limit → ramp to rest.
9. Send a two-point trajectory to the UR driver. Point 1, at 0.10 s: joints where this velocity
   takes them, still moving at it. Point 2, at 0.25 s: velocity zero, slowing down evenly from
   point 1. The controller follows it from the arm's current state. 20 ms later the next
   cycle's trajectory replaces it, so point 2 is reached only if no new command comes.

**Ramp to rest** is a one-point trajectory: velocity zero at 0.15 s, slowing down evenly from the
current joint velocity. It is sent whenever the servo stops on purpose.

#### Gripper

Each accepted left target sets open or close. A command goes to the Hand-E only when the request
changes, with the configured speed and force.

## 4. Data formats

### Coordinate frames

| Frame | Where | Used for |
| --- | --- | --- |
| Camera | RealSense color optical frame: x right, y down, z forward, meters | Palm position |
| `base_footprint` | segbot base | Axes of every translation and rotation on the wire |
| `tool0` | UR5e flange | MoveIt FK |
| Grasp point | `tool0` + offset (default 0, 0, 0.15 m in `tool0` axes) | What the motion moves |

### Hand observation (inside the workstation)

```json
{"hand_label": "Right", "hand_shape": "OPEN", "pixel_position": [322, 241],
 "camera_position_meters": [0.031, -0.044, 0.512]}
```

`camera_position_meters` is null without valid depth. `hand_shape` is OPEN, FIST or UNKNOWN.

### Messages

All topics are `std_msgs/String` carrying JSON, under `/ur5e_teleop/`. `stamp` is the camera
frame time in workstation wall-clock nanoseconds.

| Topic | Direction | Rate | Example |
| --- | --- | --- | --- |
| `right_target` | workstation → segbot | camera rate | `{"stamp": 1764950000123456789, "mode": "OPEN", "translation": [-0.01, -0.03, 0.02], "rotation": [0, 0, 0, 1]}` |
| `left_target` | workstation → segbot | camera rate | `{"stamp": 1764950000123456789, "closure": 1.0}` |
| `clock_probe` | segbot → workstation | 40 Hz | `{"probe": 812}` |
| `clock_reply` | workstation → segbot | one per probe | `[812, 1764950000.131]` |

In `right_target`, `translation` (meters) and `rotation` (quaternion `[x, y, z, w]`) are the
grasp-point motion since the gesture began, in `base_footprint` axes. OPEN sends no rotation
(`[0, 0, 0, 1]`); FIST sends no translation. `closure` is 0 (open) or 1 (closed).

### Robot interfaces used by segbot

| Interface | Kind | Use |
| --- | --- | --- |
| `/scaled_pos_joint_traj_controller/state` | subscribe | Desired joint positions and velocities |
| `/scaled_pos_joint_traj_controller/command` | publish `JointTrajectory` | Two-point velocity trajectory |
| `/compute_fk` | MoveIt service | `tool0` pose for given joints |
| `/check_state_validity` | MoveIt service | Collision and joint-limit check |
| MoveIt group `manipulator` | MoveGroupCommander | Joint names and a robot-state template |
| `/Robotiq2FGripperRobotOutput` | publish | Hand-E position 0 (open) or 255 (closed), speed, force |

## 5. Clock sync

Each target carries the time its camera frame arrived. segbot discards targets older than
200 ms, so a target that is late for any reason (a network stall, a busy computer) cannot move
the arm late. The time on segbot when a target *arrives* cannot show this: a late target looks
just as new on arrival. Judging the stamp needs the difference between the two computers' wall
clocks, which are never exactly equal. segbot measures it:

1. Every 25 ms segbot sends `clock_probe` with a probe number and remembers when it sent it.
2. The workstation answers on `clock_reply` with the probe number and its wall time.
3. Round trips under 20 ms give an estimate: offset = segbot time at mid-trip − workstation
   time; uncertainty = half the round trip + 1 ms.
4. An estimate stays usable for 20 s, its uncertainty growing 0.5 ms per second. A more
   precise or disagreeing estimate replaces it. A step in segbot's own wall clock drops it.

Without a usable estimate, every target is discarded as `clock unavailable`.

## 6. Safety behavior

### The 200 ms limits

Each compares two times on the same computer's clock.

| Check | Where | Age = now − ... | At 200 ms |
| --- | --- | --- | --- |
| Frame age | workstation | when the camera frame reached the workstation | Frame not sent |
| Target age | segbot, on arrival | the target's `stamp` converted to segbot's clock (section 5) | Target discarded |
| Target expiry | segbot, every 2 ms and every servo cycle | when segbot accepted the latest target of that side | Right: arm ramps to rest. Left: request forgotten |
| Controller state | segbot, every servo cycle | when the latest UR controller state arrived | Arm ramps to rest |
| Gesture gap | workstation | the last right target sent | New anchor |

Target age catches a target that was late on the way. Target expiry catches targets that stop
coming. 200 ms is a chosen value: at the default 0.10 m/s it is 2 cm of motion.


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
