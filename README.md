# ur5e-vision-teleop

Control a UR5e arm and a Robotiq Hand-E gripper with your bare hands in front of a RealSense
RGB-D camera. No glove, marker, or controller.

| Hand | Shape | Effect |
| --- | --- | --- |
| Right | OPEN (flat hand) | Move the grasp point. Hand right / away / up → robot −X / −Y / +Z, ×1 |
| Right | FIST | Rotate about the grasp point. Hand away / up / right → roll / pitch / yaw |
| Left | OPEN | Open the gripper |
| Left | FIST | Close the gripper |

- Motion is relative: the robot starts from where it is when you start or change a shape.
- Any other shape, or a hand out of view, sends nothing. After 200 ms without input, that side stops.
- Keep your hands near the image center and move slowly at first.

## Quick start (real robot)

> ⚠️ This moves real hardware. Keep the e-stop in reach. Start in preview mode.

```bash
# On segbot (inside tmux): ur5e_bringup.launch, then play External Control (see docs/real_robot.md).
python -Bu ~/ur5e-vision-teleop/robot/segbot_receiver.py                     # preview, no motion

# On the workstation:
conda activate ur5e-vision-teleop
python -m vision_teleop.real_robot

# When the previewed targets look right, restart segbot with motion enabled (start slow):
python -Bu ~/ur5e-vision-teleop/robot/segbot_receiver.py --enable-open --max-speed 0.05
python -Bu ~/ur5e-vision-teleop/robot/segbot_receiver.py --enable-open --enable-fist --enable-gripper
```

## Layout

```
src/vision_teleop/            Workstation (Python 3.11)
  real_robot.py               Entry point: camera → targets → segbot over ROS 1
  camera.py                   RealSense capture and pixel → 3D
  hands.py                    MediaPipe hands, OPEN/FIST/UNKNOWN, palm position, preview
  smoothing.py                Palm filter (jitter and depth-jump removal)
  pose_control.py             Hand displacement → grasp-point target (amplitude settings)
  simulation/                 Isaac Sim only (finished, kept for reference)
    hand_stream.py            ZeroMQ link from the camera to Isaac
    isaac_simulation.py       Isaac scene and control loop
    robot_state_stream.py     Show the real arm's joints in Isaac
robot/                        segbot (Python 2.7, ROS Melodic). Copy the whole folder.
  segbot_receiver.py          Entry point: options, gripper, pose publishing
  target_inbox.py             Target checks, clock sync, 200 ms timeouts
  arm_servo.py                50 Hz arm servo through MoveIt and the trajectory controller
  servo_math.py               UR5e kinematics and speed-limited servo math
scripts/run_isaac_teleop.sh   Start the simulation
models/                       Hand model (download), UR5e files for Isaac
tests/                        Offline tests (no camera, ROS or robot needed)
```

## Documentation

| Read this | For |
| --- | --- |
| [docs/real_robot.md](docs/real_robot.md) | Network, segbot startup, running, options, troubleshooting |
| [docs/how_it_works.md](docs/how_it_works.md) | Data flow, hand mapping, messages, servo loop, safety rules |
| [docs/development.md](docs/development.md) | Environments, installation, tests, code rules |
| [docs/simulation.md](docs/simulation.md) | Isaac Sim 6.2 (finished, kept for reference) |

## License

`models/ur5e_isaac/` is adapted from NVIDIA sources. See [its LICENSE](models/ur5e_isaac/LICENSE).
