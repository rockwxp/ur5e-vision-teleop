# How it works (real robot)

## Architecture

Two computers, one ROS 1 master (on segbot). The workstation turns hands into targets. segbot
decides whether and how to move: every safety check and limit lives there.

```mermaid
flowchart LR
    subgraph WS["Workstation · Python 3.11 · vision_teleop.real_robot"]
        Camera["camera.py<br/>RealSense 640×480 @ 60 Hz"] --> Hands["hands.py<br/>shape + palm XYZ"]
        Hands --> Filter["smoothing.py<br/>palm filter"]
        Filter --> Map["pose_control.py<br/>hand → target pose"]
    end
    subgraph SB["segbot · Python 2.7 · ROS Melodic · segbot_receiver.py"]
        Inbox["target_inbox.py<br/>checks, clock, 200 ms timeouts"]
        Servo["arm_servo.py + servo_math.py<br/>50 Hz servo"]
        Grip["HandEGripper"]
    end
    Map -->|right_target| Inbox
    Hands -->|left_target| Inbox
    Inbox --> Servo -->|joint trajectory| UR["UR driver<br/>UR5e"]
    Inbox --> Grip -->|Robotiq output| HandE["Hand-E"]
    Servo <-->|FK, collision check| MoveIt["MoveIt"]
    SB -->|current_pose| Map
```

| Module | Machine | Job |
| --- | --- | --- |
| `src/vision_teleop/real_robot.py` | Workstation | Entry point. ROS node `ur5e_hand_targets`; runs the per-frame pipeline below |
| `src/vision_teleop/camera.py` | Workstation | RealSense color + aligned depth; pixel → 3D point |
| `src/vision_teleop/hands.py` | Workstation | MediaPipe hands, OPEN/FIST/UNKNOWN, palm XYZ, which hand controls what |
| `src/vision_teleop/smoothing.py` | Workstation | `PalmFilter`: One Euro filter plus depth-jump guard |
| `src/vision_teleop/pose_control.py` | Workstation | `RightHandPoseControl`: palm displacement → grasp-point target |
| `robot/segbot_receiver.py` | segbot | Entry point. ROS node `ur5e_teleop_receiver`; options, gripper, publishes `current_pose` |
| `robot/target_inbox.py` | segbot | `TargetInbox`: validates targets, clock sync, timeouts |
| `robot/arm_servo.py` | segbot | `ArmServo`: the servo loop through MoveIt and the trajectory controller |
| `robot/servo_math.py` | segbot | UR5e kinematics, `GraspServo` speed/acceleration limits, trajectory points. No ROS |

## Design choices

- **Relative control.** Only hand *movement* matters, never the hand's absolute position. Each
  new gesture starts from where the robot is, so the arm never jumps.
- **Grasp point, not tool flange.** Targets are for a point 0.15 m in front of `tool0`, between
  the fingers (`--grasp-offset`). FIST rotates about that point, so the object stays in place.
- **segbot owns safety.** The workstation can send anything; segbot checks format, age and
  order, limits speed and acceleration, and asks MoveIt for collisions before every command.
- **Fail to rest.** Every arm command already ends at rest 0.25 s later. If anything stops
  (network, workstation, receiver), the arm stops by itself.
- **ROS-free math.** `servo_math.py`, `pose_control.py` and `smoothing.py` have no ROS, so the
  offline tests cover them.

## Pipeline

### Workstation, every camera frame (`HandSender.process`)

1. **Capture.** 640×480 color and depth at 60 Hz, depth aligned to color.
2. **Detect.** MediaPipe finds up to two hands: label Left/Right and 21 landmarks each.
3. **Shape.** Four long fingers, thumb ignored. OPEN: every finger joint ≥ 130°.
   FIST: every finger has a joint ≤ 110°. Otherwise UNKNOWN (ignored).
4. **Palm XYZ.** Pixel = mean of the wrist and four finger bases. Depth = median of a 5×5
   window. Result in camera meters.
5. **Left hand → `left_target`.** Exactly one left hand: OPEN → `closure 0`, FIST → `closure 1`.
6. **Right hand → filter.** Exactly one right hand, OPEN or FIST, with valid XYZ. `PalmFilter`
   smooths it; a jump over 8 cm in one frame is dropped (up to 3 frames).
7. **Right hand → `right_target`.** Only if segbot's latest `current_pose` is under 200 ms old.
   `pose_control` maps the hand onto that pose (next section).
8. **Reset.** No right target sent for 200 ms → the anchor and filter reset.

Frames older than 200 ms are skipped. Each target carries the frame time as `stamp`.

### Hand → target (`pose_control.py`)

The first right-hand sample of a gesture is the **anchor**: palm position plus robot pose.
Later samples add the palm change since the anchor. A new anchor is taken when the shape
changes or after a 200 ms gap.

| Shape | Camera change (dx, dy, dz) | Target change |
| --- | --- | --- |
| OPEN | `1 × [−dx, −dz, −dy]` | Position, at most 0.5 m from the anchor. Orientation fixed |
| FIST | `3.5 rad/m × [dz, −dy, dx]` = roll, pitch, yaw | Orientation, each angle at most 80°. Position fixed |

Example: open hand 1 cm right → grasp point 1 cm along −X. Fist 1 cm right → 2.0° yaw.
No wrist turn is needed. To change amplitude, see "Tuning" in [real_robot.md](real_robot.md).

### segbot, every target (`TargetInbox.receive`)

A target is accepted only if:

1. The JSON is well formed: mode OPEN/FIST, finite position and unit quaternion; or closure 0/1.
2. Its `stamp` is newer than the last accepted one for that side.
3. Its age, converted to segbot's clock, is 0–200 ms.

A right target with a new mode stops the arm first. Accepted targets go to the arm servo
(right), the gripper (left), or are printed as `PREVIEW` when that mode is not enabled.

### segbot, every 20 ms (`ArmServo.step`)

1. Take the latest accepted right target. None, or older than 200 ms → ramp to rest.
2. Read the controller's **desired** joints and predict them to now.
3. Get the `tool0` pose from MoveIt `/compute_fk`; add the grasp offset.
4. First cycle of a gesture: store the anchor (grasp pose + target) and wait.
5. Desired pose = anchor pose + (target − anchor target). segbot also uses only differences.
6. `GraspServo`: velocity toward the desired pose, limited in speed, braking before the goal,
   changed by at most the acceleration limit per cycle; then joint velocities by damped least
   squares on the UR5e Jacobian, scaled down if a joint exceeds `--max-joint-speed`.
7. MoveIt `/check_state_validity` on the end of the command. Invalid → ramp to rest.
8. Publish a two-point trajectory to `/scaled_pos_joint_traj_controller/command`: keep the
   velocity for 0.10 s, at rest at 0.25 s. The next command replaces it.

## Interfaces

All topics are `std_msgs/String` carrying JSON, under `/ur5e_teleop/`. Names, fields and the
200 ms timeout are defined in both `real_robot.py` and `robot/`; change both together.

| Topic | Direction | Rate | Fields |
| --- | --- | --- | --- |
| `current_pose` | segbot → workstation | about 40 Hz | `position` (m), `orientation` (x, y, z, w) of the grasp point in `base_footprint`; `read_at` (segbot wall s); clock `probe`, `offset`, `error` |
| `clock_reply` | workstation → segbot | per `current_pose` | `[probe, workstation wall time]` |
| `right_target` | workstation → segbot | camera rate | `stamp` (ns), `mode` (OPEN/FIST), `position`, `orientation` |
| `left_target` | workstation → segbot | camera rate | `stamp` (ns), `closure` (0 open, 1 closed) |

segbot also uses:

| Interface | Type | Use |
| --- | --- | --- |
| `/scaled_pos_joint_traj_controller/state` | subscribe | Desired joints |
| `/scaled_pos_joint_traj_controller/command` | publish | Joint trajectory |
| `/compute_fk`, `/check_state_validity` | MoveIt services | Tool pose, collisions and joint limits |
| MoveIt group `manipulator` | `MoveGroupCommander` | Measured pose for `current_pose` |
| `/Robotiq2FGripperRobotOutput` | publish | Hand-E open/close, sent once per change |

### Clock sync

The two wall clocks differ, so segbot measures the offset itself: `current_pose` carries a
probe number, the workstation answers on `clock_reply` with its wall time. Only round trips
under 20 ms are used; uncertainty = half the round trip + 1 ms. One good round trip stays
usable for 20 s while its uncertainty grows 0.5 ms/s. A more precise or disagreeing round trip
replaces it. A step in segbot's own wall clock drops it at once. Without a valid offset, targets
are discarded (`clock unavailable`).

## Safety rules

| Event | Result |
| --- | --- |
| Mode not enabled with `--enable-*` | Targets only printed, nothing moves |
| No accepted right target for 200 ms | Arm ramps to rest within 0.15 s; anchor cleared |
| Right shape changes | Arm ramps to rest, then a new anchor |
| Next pose collides or breaks a joint limit | Arm ramps to rest |
| Controller state older than 200 ms, or a MoveIt service fails | Arm ramps to rest; servo retries |
| Receiver, workstation or network stops | The last command ends at rest within 0.25 s |
| No accepted left target for 200 ms | Request cleared; gripper keeps its last position |
| Option above 0.25 m/s, 90 deg/s or 2 rad/s | Receiver refuses to start |
