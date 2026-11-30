# How it works

```mermaid
flowchart LR
    Camera["RealSense<br/>color + depth"] --> Hands["hands.py<br/>shape + palm XYZ"]
    Hands --> Filter["smoothing.py<br/>palm filter"]
    Filter --> Map["pose_control.py<br/>hand → target"]
    Map -->|"right_target / left_target<br/>(ROS 1)"| Inbox["target_inbox.py<br/>checks + timeouts"]
    Inbox --> Servo["arm_servo.py<br/>50 Hz servo"]
    Servo --> Arm["UR5e trajectory controller"]
    Inbox --> Grip["Hand-E driver"]
    Arm -->|"current_pose"| Map
```

Workstation: `camera → hands → smoothing → pose_control → real_robot`.
segbot: `segbot_receiver → target_inbox → arm_servo → servo_math`.

## 1. From a camera frame to a hand

1. The camera gives 640×480 color and depth at 60 Hz. Depth is aligned to color.
2. MediaPipe finds up to two hands: label (Left/Right) and 21 landmarks each.
3. **Shape.** Only the four long fingers count, never the thumb.
   OPEN: every finger joint ≥ 130°. FIST: each finger has a joint ≤ 110°. Else UNKNOWN.
4. **Palm position.** The average of the wrist and the four finger bases gives a pixel.
   The median of the valid depths in a 5×5 window around it gives XYZ in meters.
5. **Selection.** Right input needs exactly one right hand, OPEN or FIST, with XYZ.
   Left input needs exactly one left hand, OPEN or FIST. It needs no depth.
6. **Filter.** A One Euro filter removes jitter on a still hand and adds little lag on a
   moving hand. A jump over 8 cm in one frame is dropped as a depth error.

## 2. From a hand to a target

The first right-hand sample in a mode is the **anchor**: it stores the palm position and the
robot's grasp-point pose. Later samples move the target by the change since the anchor, so the
robot never jumps. A new anchor is taken when the shape changes or after a 200 ms gap.

| Shape | Hand movement (camera dx, dy, dz) | Target change |
| --- | --- | --- |
| OPEN | `1 × [−dx, −dz, −dy]` | Position. At most 0.5 m from the anchor. Orientation fixed |
| FIST | `3.5 rad/m × [dz, −dy, dx]` = roll, pitch, yaw | Orientation. Each angle at most 80°. Position fixed |

Example: an open hand moved 1 cm right moves the grasp point 1 cm along −X. A fist moved
1 cm right asks for 2.0° of yaw. You do not need to turn your wrist.

The **grasp point** is 0.15 m along tool0 +Z, between the fingertips (`--grasp-offset`).

## 3. Messages

All topics are `std_msgs/String` with JSON, under `/ur5e_teleop/`.

| Topic | From → to | Fields |
| --- | --- | --- |
| `current_pose` | segbot → workstation | `position`, `orientation` (x, y, z, w) of the grasp point in `base_footprint`, `read_at`, clock `probe`, `offset`, `error` |
| `clock_reply` | workstation → segbot | `[probe, workstation wall time]` |
| `right_target` | workstation → segbot | `stamp` (ns), `mode`, `position`, `orientation` |
| `left_target` | workstation → segbot | `stamp` (ns), `closure` (0 open, 1 closed) |

segbot accepts a target only if it is well formed, newer than the last one for that side, and less
than 200 ms old. The two wall clocks differ, so segbot measures the offset with the
`current_pose` → `clock_reply` round trip. Only round trips under 20 ms are used; the
uncertainty is half the round trip plus 1 ms. The clocks drift apart slowly, so one good
round trip stays usable for 20 s while its uncertainty grows by 0.5 ms per second. A newer
round trip replaces it when it is more precise or disagrees (the workstation clock was
adjusted). A step of segbot's own wall clock drops it at once. Slow replies in between
therefore no longer interrupt teleoperation.

## 4. The arm servo (segbot)

Every 20 ms, `arm_servo.py`:

1. Reads the trajectory controller's **desired** joints and predicts them to now.
2. Gets the tool0 pose from MoveIt `/compute_fk`, then adds the grasp offset.
3. Computes the target: anchor pose plus the hand change since the anchor.
4. Computes a grasp-point velocity toward it. The speed is limited, it brakes before the target,
   and it changes by at most the acceleration limit per cycle.
5. Converts it to joint velocities with the UR5e Jacobian (damped least squares).
   If a joint would exceed `--max-joint-speed`, the whole motion is scaled down.
6. Checks the end of the next command with MoveIt `/check_state_validity`.
7. Sends a two-point trajectory to `/scaled_pos_joint_traj_controller/command`:
   continue at this velocity for 0.10 s, then be at rest at 0.25 s.

Each command replaces the previous one, so the arm moves smoothly while targets arrive.

## 5. Safety rules

| Event | Result |
| --- | --- |
| No accepted right target for 200 ms | Arm ramps to rest within 0.15 s. Anchor cleared |
| Right shape changes | Arm ramps to rest, then a new anchor is taken |
| Next pose collides or breaks a joint limit | Arm ramps to rest |
| Controller state older than 200 ms, or a MoveIt service fails | Arm ramps to rest; servo retries |
| segbot receiver stops or the network fails | The last command already ends at rest within 0.25 s |
| No accepted left target for 200 ms | The stored request is cleared. The gripper keeps its last command |
| Mode not enabled with `--enable-*` | Targets are only printed |

The limits on speed and acceleration are command-line options; values above 0.25 m/s,
90 deg/s or 2 rad/s are refused.
