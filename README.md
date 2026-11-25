# ur5e-vision-teleop

Control a UR5e in Isaac Sim 6.2 with a RealSense camera.
The right hand controls position with OPEN and orientation with FIST.
The left hand opens the Hand-E with OPEN and closes it with FIST.
Each hand has an independent 200 ms input timeout that holds actual joint positions.
The scene includes a wrist camera and a physical pick object. Automated grasp, lift, hold,
and release checks pass. Live hand-driven pick-and-place remains an operator acceptance step.
For the physical UR5e, the workstation sends hand targets to segbot through ROS 1.
See [physical robot control](docs/system_architecture.md#11-physical-robot-control) for startup and settings.

See the [development handbook](docs/development_handbook.md) for the architecture, launch command, and tests.

See [system architecture and flow diagrams](docs/system_architecture.md) for the implemented data and control paths.
