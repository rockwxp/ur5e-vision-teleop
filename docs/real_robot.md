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
| Link speed | `ethtool enp130s0 \| grep Speed` | `1000Mb/s` (`100Mb/s` also works for teleop) |
| Link drops | `journalctl -k --since "-10 min" \| grep -c "enp130s0: Link is Down"` | `0` |
| Power saving | `ethtool --show-eee enp130s0 \| grep status` | `disabled` |
| segbot | `ping -c 3 10.66.171.191` | 0% loss |
| ROS master | `timeout 2 bash -c 'echo > /dev/tcp/10.66.171.191/11311' && echo ok` | `ok` (after `roscore` starts) |

Make the address permanent (once):

```bash
sudo nmcli con mod netplan-enp130s0 ipv4.method manual ipv4.addresses 10.66.171.190/24
sudo nmcli con up netplan-enp130s0
```

The workstation's onboard Realtek RTL8125 drops the link about once a minute while Energy
Efficient Ethernet (EEE) is on. The kernel log then shows `enp130s0: Link is Down` and
`Downshift occurred from negotiated speed 1Gbps to actual speed 100Mbps`. A new cable or a
forced 100 Mb/s link does not help. Each drop stops teleoperation for several seconds and can
end the ssh sessions on segbot. Turn EEE off:

```bash
sudo ethtool --set-eee enp130s0 eee off
```

This lasts until the computer restarts. To apply it every time the link comes up (once):

```bash
printf '#!/bin/sh\n[ "$1" = enp130s0 ] && [ "$2" = up ] && ethtool --set-eee enp130s0 eee off\n' \
  | sudo tee /etc/NetworkManager/dispatcher.d/90-enp130s0-eee-off
sudo chmod 755 /etc/NetworkManager/dispatcher.d/90-enp130s0-eee-off
```

## 2. Copy the code to segbot

```bash
scp robot/*.py test@10.66.171.191:~/ur5e-vision-teleop/robot/
```

Copy the whole folder every time. The four files depend on each other.

## 3. Start segbot

segbot's `~/.bashrc` sets `ROS_IP`, `ROS_MASTER_URI` and `UR5E_IP`. Run everything inside
`tmux`, so a dropped ssh session does not stop the driver or the ROS master:

```bash
ssh test@10.66.171.191
tmux new -s teleop        # later: tmux attach -t teleop. New window: Ctrl+b c. Next: Ctrl+b n
```

In segbot's `ur5e_bringup.launch` one command starts the ROS master, the UR driver, MoveIt
(`move_group`), RViz and the Hand-E driver (`Robotiq2FGripperRtuNode.py` on `/dev/ttyACM0`).
Do not start `move_group.launch` again.

1. Power on the arm and release the brakes on the teach pendant.
2. tmux window 1, the driver. Leave it running:
   ```bash
   source ~/catkin_ws/devel/setup.bash
   roslaunch ur_robot_driver ur5e_bringup.launch robot_ip:=$UR5E_IP
   ```
   `rviz ... process has died` is expected over ssh (no display) and harmless.
3. Wait until the driver listens on port 50002: `ss -ltn | grep 50002` prints a `LISTEN` line.
4. On the teach pendant, play the External Control program. The driver prints
   `Robot connected to reverse interface. Ready to receive control commands.`
   After every driver restart, stop and play the program again.
5. tmux window 2, the receiver in preview mode. It prints targets and moves nothing:
   ```bash
   source ~/catkin_ws/devel/setup.bash
   python -Bu ~/ur5e-vision-teleop/robot/segbot_receiver.py
   ```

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
| `FIST_GAIN` | `src/vision_teleop/real_robot.py` | 3.5 rad/m | FIST: rotation per hand meter (1 cm → 2.0°) |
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
| Pendant: `The connection to the remote PC at 10.66.171.191:50002 could not be established ... Connection refused` | The UR driver is not running on segbot. Start `ur5e_bringup.launch`, check port 50002, then play the program (section 3) |
| `Failed to contact master at [10.66.171.191:11311]` | The ROS master stopped with the launch that started it, often because its ssh session dropped. Start the driver again inside `tmux`. The receiver ignores Ctrl+C here: `pkill -9 -f segbot_receiver.py` |
| `Group 'manipulator' was not found` / `Robot semantic description not found` | MoveIt is not running. Start `ur5e_bringup.launch` |
| `Discard ...: clock unavailable` | No clock round trip yet. Check that the workstation sender runs and both computers reach each other |
| `Clock lost: ... Replies since: ok 0, slow 0, missing 0, jump 0` | No replies at all: the link is down or the workstation sender stopped. Check the link drops in section 1 (EEE) |
| `Clock lost: no round trip under 20 ms for 20.0 s` with many `slow` | Every clock reply was slow for 20 s. Run with `--debug-clock` to see round-trip times; check CPU load on both computers |
| `Discard ...: expired or future timestamp` | Network delay over 200 ms, or a wall clock jumped. Check the link |
| `Waiting for the gripper driver` | Nothing subscribes to `/Robotiq2FGripperRobotOutput`. Start the gripper driver |
| `Stopped: the next pose collides or exceeds a joint limit` | MoveIt rejected the next pose. Move the hand back |
| `Arm servo paused: ...` | A MoveIt service failed or the controller state is older than 200 ms. Check the UR driver and MoveIt |
| `The UR5e model does not match the MoveIt tool0 pose` | The UR5e model in `servo_math.py` and MoveIt disagree. Check the robot description |
| Arm does not move (no `PREVIEW right` lines is normal when the mode is enabled) | Check that the External Control program is playing on the pendant and the driver printed `Ready to receive control commands` |
| Motion feels slow | Raise `--max-speed` / `--max-angular-speed` step by step |
| Motion jitters at rest | Hold the hand steadier, or check depth (the palm must not be over a depth hole) |
