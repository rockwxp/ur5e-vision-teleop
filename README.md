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

Follow the seven steps in [docs/real_robot.md](docs/real_robot.md#run). In short:

```bash
# segbot, terminal 1:
roslaunch ur_robot_driver ur5e_bringup.launch robot_ip:=$UR5E_IP
# Teach pendant: play External Control.
# segbot, terminal 2 (leave out --enable-* to preview without motion):
python -Bu ~/ur5e-vision-teleop/robot/segbot_receiver.py --enable-open --enable-fist --enable-gripper
# Workstation:
python -m vision_teleop.real_robot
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
| [docs/real_robot.md](docs/real_robot.md) | Run steps, options, tuning, troubleshooting |
| [docs/how_it_works.md](docs/how_it_works.md) | Architecture, design choices, pipeline, interfaces, safety rules |
| [docs/development.md](docs/development.md) | Environments, install, workflow, where to change what, tests, code rules |
| [docs/simulation.md](docs/simulation.md) | Isaac Sim 6.2 (finished, kept for reference) |

## License

`models/ur5e_isaac/` is adapted from NVIDIA sources. See [its LICENSE](models/ur5e_isaac/LICENSE).
