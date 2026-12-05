# Simulation (Isaac Sim 6.2)

Hand teleoperation of a simulated UR5e and Hand-E. Everything runs on the workstation.
Finished and kept for reference.

## Run

From the repository root on the workstation:

```bash
bash scripts/run_isaac_teleop.sh
```

Wait for `UR5e ready`, then show your right hand to the camera. The controls are the same as on
the real robot. To stop, press `q` in the camera window or close Isaac.

| Variant | Command |
| --- | --- |
| Stop after 30 s and print timing | `bash scripts/run_isaac_teleop.sh --steps 3600 --measure-latency` |
| Show the real arm's joints (needs real-robot step 4 running on segbot) | `bash scripts/run_isaac_teleop.sh --mirror-joints` |
| Acceptance test, must print `ISAAC_ACCEPTANCE_PASSED` | `~/.local/share/isaac/current/.venv/bin/python -B tests/isaac_acceptance.py` |

## Differences from the real robot

| | Simulation | Real robot |
| --- | --- | --- |
| Link | ZeroMQ `tcp://127.0.0.1:8765` | ROS 1 topics to segbot |
| Arm motion | cuMotion RMPflow | `robot/arm_servo.py` |
| FIST gain | 5 rad/m (`DEFAULT_ROTATION_GAIN`) | 3.5 rad/m (`FIST_GAIN`) |
| No hand data for 200 ms | Hold the current joints | Slow to rest |

## Troubleshooting

| Message or symptom | Fix |
| --- | --- |
| `No module named zmq` | `uv pip install --python ~/.local/share/isaac/current/.venv/bin/python "pyzmq==27.2.0"` |
| `No such file` for a Python | The script's two Python paths (`camera_python`, `isaac_python`) point to moved installs. Edit them in `scripts/run_isaac_teleop.sh` |
| `--mirror-joints` shows nothing | segbot step 4 is not running, or the network checks in [real_robot.md](real_robot.md#network-checks-workstation) fail |
