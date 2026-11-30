# Real robot guide

The workstation reads the camera and sends targets. segbot checks them and moves the robot.

```
Workstation 10.66.171.190 ──Ethernet── segbot 10.66.171.191 ── UR5e 10.66.171.108
camera + real_robot.py                 ROS master, segbot_receiver.py, UR driver, MoveIt, gripper
```

## 1. Network

| Check | Command (on the workstation) | Good result |
| --- | --- | --- |
| Address | `ip -br addr show enp130s0` | `10.66.171.190/24`, `UP` |
| Link speed | `ethtool enp130s0 \| grep Speed` | `1000Mb/s` |
| segbot | `ping -c 3 10.66.171.191` | 0% loss |
| ROS master | `timeout 2 bash -c 'echo > /dev/tcp/10.66.171.191/11311' && echo ok` | `ok` (after `roscore` starts) |

Make the address permanent (once):

```bash
sudo nmcli con mod netplan-enp130s0 ipv4.method manual ipv4.addresses 10.66.171.190/24
sudo nmcli con up netplan-enp130s0
```

If the link drops every minute or shows `100Mb/s`, replace the cable (a damaged pair forces
100 Mb/s). If it still drops, turn off Ethernet power saving: `sudo ethtool --set-eee enp130s0 eee off`.

## 2. Copy the code to segbot

```bash
scp robot/*.py test@10.66.171.191:~/ur5e-vision-teleop/robot/
```

Copy the whole folder every time. The four files depend on each other.

## 3. Start segbot (one terminal each)

```bash
ssh test@10.66.171.191
source ~/catkin_ws/devel/setup.bash
```

1. Power on the arm and release the brakes on the teach pendant. Start the External Control program.
2. UR driver: `roslaunch ur_robot_driver ur5e_bringup.launch robot_ip:=$UR5E_IP`
3. MoveIt: `roslaunch segbot_bu_moveit_config move_group.launch`
4. Gripper driver. It must subscribe to `/Robotiq2FGripperRobotOutput`.
   TODO: write the exact command used on segbot here.
5. Receiver in preview mode. It prints targets and moves nothing:
   `python -Bu ~/ur5e-vision-teleop/robot/segbot_receiver.py`

## 4. Start the workstation

```bash
conda activate ur5e-vision-teleop
python -m vision_teleop.real_robot
```

A camera window opens. Press `q` to stop. `ROS_MASTER_URI` defaults to segbot. The
workstation's own address is detected automatically.

The segbot terminal should print `Clock: segbot minus workstation ...`, then
`PREVIEW right ...` and `PREVIEW left ...` lines while you show your hands.

## 5. Enable motion

Stop the preview receiver (Ctrl+C) and start it with motion. Enable one mode at a time at first:

```bash
python -Bu ~/ur5e-vision-teleop/robot/segbot_receiver.py --enable-open --max-speed 0.05
python -Bu ~/ur5e-vision-teleop/robot/segbot_receiver.py --enable-open --enable-fist --enable-gripper
```

| Option | Default | Meaning |
| --- | --- | --- |
| `--enable-open` | off | Right OPEN moves the grasp point |
| `--enable-fist` | off | Right FIST rotates about the grasp point |
| `--enable-gripper` | off | Left hand opens and closes the Hand-E |
| `--max-speed` | 0.10 m/s | Grasp-point speed (at most 0.25) |
| `--max-angular-speed` | 30 deg/s | Rotation speed (at most 90) |
| `--max-accel` | 0.5 m/s² | Grasp-point acceleration |
| `--max-angular-accel` | 120 deg/s² | Rotation acceleration |
| `--max-joint-speed` | 1.0 rad/s | Any joint (at most 2.0) |
| `--rate` | 50 Hz | Arm command rate (10–125) |
| `--grasp-offset X Y Z` | 0 0 0.15 m | Grasp point in tool0 coordinates. Measure it for your fingers |
| `--gripper-speed` | 128 | Hand-E speed, 0–255 |
| `--gripper-force` | 20 | Hand-E force, 0–255 |

### Tuning amplitude and speed

Amplitude (how far the robot moves per hand movement) is set in the workstation code. Restart
`real_robot.py` after a change. Speed (how fast the robot follows) is set with the segbot options
above; no code change is needed.

| Setting | Where | Value | Effect |
| --- | --- | --- | --- |
| `movement_scale` | `src/vision_teleop/pose_control.py` | 1 | OPEN: robot meters per hand meter. Also used by the simulation |
| `maximum_displacement_meters` | `src/vision_teleop/pose_control.py` | 0.5 m | OPEN: farthest target from the anchor |
| `FIST_GAIN` | `src/vision_teleop/real_robot.py` | 7.5 rad/m | FIST: rotation per hand meter (1 cm → 4.3°) |
| `maximum_angle_radians` | `calculate_orientation_target` in `pose_control.py` | 80° | FIST: largest angle per axis |
| `PalmFilter(...)` | `src/vision_teleop/smoothing.py` | `min_cutoff_hz=1.5`, `beta=10`, `max_jump_meters=0.08` | Palm smoothing. Lower `min_cutoff_hz`: less jitter at rest. Lower `beta`: smoother but more lag |
| `gain`, `angular_gain` | `GraspServo` in `robot/servo_math.py` | 4.0 1/s | Speed per unit of error before the limits apply |
| `deadband`, `angular_deadband` | `GraspServo` in `robot/servo_math.py` | 0.5 mm, 0.3° | Errors below this do not move the arm |
| `lead`, `tail` | `stream_points` in `robot/servo_math.py` | 0.10 s, 0.15 s | Each command keeps its speed for `lead`, then stops within `tail` |

Start with amplitude. If motion is still too quick, lower `--max-speed`, `--max-angular-speed`
and `--max-accel` on segbot, for example `--max-speed 0.05 --max-angular-speed 15 --max-accel 0.3`.

## 6. Troubleshooting

| Message or symptom | Cause and fix |
| --- | --- |
| `Discard ...: clock unavailable` | No clock round trip yet. Check that the workstation sender runs and both computers reach each other |
| `Clock lost: no round trip under 20 ms for 20.0 s` | Every clock reply was slow for 20 s. Run with `--debug-clock` to see round-trip times; check CPU load on both computers |
| `Discard ...: expired or future timestamp` | Network delay over 200 ms, or a wall clock jumped. Check the link |
| `Waiting for the gripper driver` | Nothing subscribes to `/Robotiq2FGripperRobotOutput`. Start the gripper driver |
| `Stopped: the next pose collides or exceeds a joint limit` | MoveIt rejected the next pose. Move the hand back |
| `Arm servo paused: ...` | A MoveIt service failed or the controller state is older than 200 ms. Check the UR driver and MoveIt |
| `The UR5e model does not match the MoveIt tool0 pose` | The UR5e model in `servo_math.py` and MoveIt disagree. Check the robot description |
| Arm does not move (no `PREVIEW right` lines is normal when the mode is enabled) | Check that the External Control program is playing on the pendant |
| Motion feels slow | Raise `--max-speed` / `--max-angular-speed` step by step |
| Motion jitters at rest | Hold the hand steadier, or check depth (the palm must not be over a depth hole) |
