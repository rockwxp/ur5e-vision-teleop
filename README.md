# ur5e-vision-teleop

Control a UR5e arm and a Robotiq Hand-E gripper with your bare hands in front of a RealSense
RGB-D camera. No glove, marker or controller.

```
Workstation (RealSense, hand tracking) ──ROS 1── segbot (checks, servo) ── UR5e + Hand-E
```

## Hand controls

| Hand | Shape | Effect |
| --- | --- | --- |
| Right | OPEN (flat hand) | Move the grasp point. Hand right / away / up → robot −X / −Y / +Z, 1:1 |
| Right | FIST | Rotate about the grasp point. Hand away / up / right → roll / pitch / yaw |
| Left | OPEN | Open the gripper |
| Left | FIST | Close the gripper |

- Motion is relative: the robot starts from where it is when you start or change a shape.
- Any other shape, or a hand out of view, sends nothing. After 200 ms without input, that side stops.
- Keep your hands near the image center and move slowly at first.

## Run

> ⚠️ This moves real hardware. Keep the e-stop in reach. A new version starts in preview mode.

Follow the 7 steps in [docs/real_robot.md](docs/real_robot.md#run). Simulation:
[docs/simulation.md](docs/simulation.md).

## Documentation

| Read this | To |
| --- | --- |
| [docs/real_robot.md](docs/real_robot.md) | Run the real robot: steps, options, tuning, troubleshooting |
| [docs/how_it_works.md](docs/how_it_works.md) | Understand the system: components, design, pipeline, data formats, safety |
| [docs/development.md](docs/development.md) | Change the code: code map, dependencies, install, workflow, tests |
| [docs/simulation.md](docs/simulation.md) | Run the Isaac Sim 6.2 version (finished, kept for reference) |

## License

`models/ur5e_isaac/` is adapted from NVIDIA sources. See [its LICENSE](models/ur5e_isaac/LICENSE).
