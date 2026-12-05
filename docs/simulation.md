# Simulation (Isaac Sim 6.2)

Finished and kept for reference. The hand controls are the same as on the real robot.

```bash
bash scripts/run_isaac_teleop.sh                                  # hand control
bash scripts/run_isaac_teleop.sh --steps 3600 --measure-latency   # bounded run + timing summary
bash scripts/run_isaac_teleop.sh --mirror-joints                  # show the real arm's joints (read-only)
```

Wait for `UR5e ready`. Press `q` in the camera window, close Isaac, or press Ctrl+C to stop
both processes. The script sets both Python paths; edit them if your installs move.
The Isaac venv needs ZeroMQ once: `uv pip install --python ~/.local/share/isaac/current/.venv/bin/python "pyzmq==27.2.0"`.

## How it differs from the real robot

| | Simulation | Real robot |
| --- | --- | --- |
| Link | ZeroMQ `tcp://127.0.0.1:8765` (`simulation/hand_stream.py`) | ROS 1 topics (`real_robot.py`) |
| Arm motion | cuMotion RMPflow toward the target | `arm_servo.py` streaming servo |
| OPEN scale | 1 | 1 |
| FIST gain | 5 rad/m | 3.5 rad/m |
| Timeout | Hold actual joints after 200 ms | Ramp to rest after 200 ms |

The scene has a table (fixed RMPflow obstacle), a 0.05 kg block, the Hand-E on the wrist
(20 N per finger, simulation value) and a wrist camera. Physics runs at 120 Hz; the view at about 30 Hz.
Models: `models/ur5e_isaac/` (URDF, XRDF collision spheres, RMPflow parameters).

## Acceptance test

```bash
~/.local/share/isaac/current/.venv/bin/python -B tests/isaac_acceptance.py
```

It must print `ISAAC_ACCEPTANCE_PASSED`. It checks pose accuracy, timeout and recovery, table
avoidance, the joint mirror, and a scripted grasp: the block rose 0.155 m and drifted under
0.01 mm during a 3 s hold, then was released on the table.
