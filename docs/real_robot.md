# Real robot guide

```
Workstation (DHCP) ──Ethernet── segbot 10.66.171.191 ── UR5e 10.66.171.108
camera + real_robot.py                 ROS master, segbot_receiver.py, UR driver, MoveIt, gripper
```

## Run

Do the steps in order. Each step says where it runs.

**1. Workstation, once after each reboot.** Stop the network link from dropping:

```bash
sudo ethtool --set-eee enp130s0 eee off
```

**2. Workstation, only if `robot/` changed.** Copy the code to segbot:

```bash
scp robot/* test@10.66.171.191:~/ur5e-vision-teleop/robot/
```

**3. Teach pendant.** Power on the arm and release the brakes.

**4. segbot, terminal 1.** Check the clock, then start the ROS master, UR driver, MoveIt and
gripper. Leave it running:

```bash
ssh test@10.66.171.191
ntpdate -q 10.66.171.156       # offset must be under 0.005; if not: sudo ntpdate 10.66.171.156
source ~/catkin_ws/devel/setup.bash
roslaunch ur_robot_driver ur5e_bringup.launch robot_ip:=$UR5E_IP
```

**5. Teach pendant.** Play the External Control program. Terminal 1 prints
`Ready to receive control commands`.

**6. segbot, terminal 2.** Start the receiver:

```bash
ssh test@10.66.171.191
source ~/catkin_ws/devel/setup.bash
python -Bu ~/ur5e-vision-teleop/robot/segbot_receiver.py --enable-open --enable-fist --enable-gripper
```

After a code change, run it once without the `--enable-*` options first: it then only prints
`PREVIEW` lines and moves nothing.

**7. Workstation, new terminal.** Start the camera and the sender:

```bash
conda activate ur5e-vision-teleop
python -m vision_teleop.real_robot
```

No `source` is needed here: `rospy` is installed in the conda environment.

**Stop:** press `q` in the camera window, then Ctrl+C in segbot terminals 2 and 1.

## Try the MoveIt Servo arm (trial)

Same steps as [Run](#run), plus one segbot terminal before step 6.

**segbot, terminal 3.** Start MoveIt Servo. Leave it running:

```bash
ssh test@10.66.171.191
source ~/catkin_ws/devel/setup.bash
roslaunch ~/ur5e-vision-teleop/robot/moveit_servo.launch
```

**segbot, terminal 2 (step 6).** Add `--arm moveit_servo`, start slow and in preview first:

```bash
python -Bu ~/ur5e-vision-teleop/robot/segbot_receiver.py --arm moveit_servo
python -Bu ~/ur5e-vision-teleop/robot/segbot_receiver.py --arm moveit_servo --enable-open --max-speed 0.05
```

Compare with the default arm: smoothness, lag, and stopping when the hand leaves the camera.

## Time sync (once)

segbot judges each target's age by comparing its own clock with the workstation's. segbot has no
internet, so it takes its time from the workstation over NTP.

**Workstation.** Serve NTP to the robot network:

```bash
sudo apt install chrony
printf 'allow 10.66.171.0/24\nlocal stratum 10\n' | sudo tee /etc/chrony/conf.d/segbot.conf
sudo systemctl restart chrony
sudo ufw allow from 10.66.171.0/24 to any port 123 proto udp
```

**segbot.** With nothing else running (the first sync can step the clock by seconds):

```bash
ssh test@10.66.171.191
printf '[Time]\nNTP=10.66.171.156\n' | sudo tee /etc/systemd/timesyncd.conf
sudo systemctl restart systemd-timesyncd
```

**Check (segbot).** `timedatectl | grep synchronized` prints `yes`, and
`ntpdate -q 10.66.171.156` shows an offset under 0.005 s. `10.66.171.156` is the workstation's
address (`ip -br addr show enp130s0`); if it changes, update `NTP=` on segbot.

## Drive the segbot base

Moves segbot's wheels from the keyboard. Separate from hand teleoperation.

**segbot, terminal A.** Start navigation:

```bash
ssh test@10.66.171.191
source ~/catkin_ws/devel/setup.bash
roslaunch segbot_navigation navigation_bu_mapping.launch
```

**segbot, terminal B.** Drive with the keys the program prints:

```bash
ssh test@10.66.171.191
source ~/catkin_ws/devel/setup.bash
rosrun segbot_bringup teleop_twist_keyboard
```

## Receiver options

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
| `--arm` | `custom` | `moveit_servo` uses MoveIt Servo instead ([trial](#try-the-moveit-servo-arm-trial)); `--max-joint-speed` then does not apply |
| `--grasp-offset X Y Z` | 0 0 0.15 m | Grasp point in tool0 coordinates. Measure it for your fingers |
| `--gripper-speed` | 128 | Hand-E speed, 0–255 |
| `--gripper-force` | 20 | Hand-E force, 0–255 |

### Tuning amplitude and speed

Amplitude (how far the robot moves per hand movement) is set in the workstation code. Restart
`real_robot.py` after a change. Speed (how fast the robot follows) is set with the receiver
options above.

| Setting | Where | Value | Effect |
| --- | --- | --- | --- |
| `MOVEMENT_SCALE` | `src/vision_teleop/pose_control.py` | 1 | OPEN: robot meters per hand meter. Also used by the simulation |
| `MAXIMUM_DISPLACEMENT_METERS` | `src/vision_teleop/pose_control.py` | 0.5 m | OPEN: farthest target from the anchor |
| `FIST_GAIN` | `src/vision_teleop/real_robot.py` | 3.5 rad/m | FIST: rotation per hand meter (1 cm → 2.0°) |
| `MAXIMUM_ANGLE_RADIANS` | `src/vision_teleop/pose_control.py` | 80° | FIST: largest angle per axis |
| `PalmFilter(...)` | `src/vision_teleop/smoothing.py` | `min_cutoff_hz=1.5`, `beta=10`, `max_jump_meters=0.08` | Palm smoothing. Lower `min_cutoff_hz`: less jitter at rest. Lower `beta`: smoother but more lag |
| `gain`, `angular_gain` | `GraspServo` in `robot/servo_math.py` | 4.0 1/s | Speed per unit of error before the limits apply |
| `deadband`, `angular_deadband` | `GraspServo` in `robot/servo_math.py` | 0.5 mm, 0.3° | Errors below this do not move the arm |
| `lead`, `tail` | `stream_points` in `robot/servo_math.py` | 0.10 s, 0.15 s | Each command keeps its speed for `lead`, then stops within `tail` |

If motion is too quick, lower amplitude first, then add for example
`--max-speed 0.05 --max-angular-speed 15 --max-accel 0.3` to the receiver.

## Troubleshooting

| Message or symptom | Cause and fix |
| --- | --- |
| Pendant: `The connection to the remote PC at 10.66.171.191:50002 could not be established` | Step 4 is not running. Start it, then play the program again |
| `rviz ... process has died` in terminal 1 | Normal over ssh (no display) |
| `Failed to contact master at [10.66.171.191:11311]` | Terminal 1 stopped, often because its ssh session dropped. Redo steps 4–6. The receiver ignores Ctrl+C here: `pkill -9 -f segbot_receiver.py` |
| `Group 'manipulator' was not found` / `Robot semantic description not found` | MoveIt is not running. Redo step 4 |
| Arm does not move | Check that the program is playing on the pendant and terminal 1 printed `Ready to receive control commands`. After a driver restart, stop and play the program again |
| `Discard ...: timestamp -N ms old` (negative) | segbot's clock is behind the workstation's. Do the [time sync](#time-sync-once) check |
| `Discard ...: timestamp N ms old`, N at least 200 | Network delay, or segbot's clock is ahead. Do the time sync check, then the network checks below |
| `Waiting for the gripper driver` | Nothing subscribes to `/Robotiq2FGripperRobotOutput`. Check the gripper cable (`/dev/ttyACM0`) and redo step 4 |
| `Stopped: the next pose collides or exceeds a joint limit` | MoveIt rejected the next pose. Move the hand back |
| `Arm servo paused: ...` | A MoveIt service failed or the controller state is older than 200 ms. Check terminal 1 |
| `The UR5e model does not match the MoveIt tool0 pose` | The UR5e model in `servo_math.py` and MoveIt disagree. Check the robot description |
| Motion jitters at rest | Hold the hand steadier; the palm must not be over a depth hole |

### Network checks (workstation)

| Check | Command | Good result |
| --- | --- | --- |
| Address | `ip -br addr show enp130s0` | `UP` with an address in `10.66.171.0/24` |
| Power saving | `ethtool --show-eee enp130s0 \| grep status` | `disabled` |
| Link drops | `journalctl -k --since "-10 min" \| grep -c "enp130s0: Link is Down"` | `0` |
| segbot | `ping -c 3 10.66.171.191` | 0% loss |

The onboard Realtek RTL8125 drops the link about once a minute while Energy Efficient Ethernet
(EEE) is on, and each drop can end the ssh sessions on segbot. A new cable does not help; step 1
does. To make step 1 automatic, run once:

```bash
printf '#!/bin/sh\n[ "$1" = enp130s0 ] && [ "$2" = up ] && ethtool --set-eee enp130s0 eee off\n' \
  | sudo tee /etc/NetworkManager/dispatcher.d/90-enp130s0-eee-off
sudo chmod 755 /etc/NetworkManager/dispatcher.d/90-enp130s0-eee-off
```
