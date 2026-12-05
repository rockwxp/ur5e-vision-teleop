#!/usr/bin/env bash
# Run perception and simulation in their own Python environments.
set -euo pipefail
project_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
camera_python=/home/xiaopeng/miniforge3/envs/ur5e-vision-teleop/bin/python
isaac_python=/home/xiaopeng/.local/share/isaac/current/.venv/bin/python
cd "$project_root"
# Match the accepted license setting in the system Isaac launcher.
export OMNI_KIT_ACCEPT_EULA=YES
export PYTHONPATH="$project_root/src${PYTHONPATH:+:$PYTHONPATH}"
camera_pid=""
isaac_pid=""
cleanup() {
    if [[ -n "$camera_pid" ]]; then kill -TERM "$camera_pid" 2>/dev/null || true; fi
    if [[ -n "$isaac_pid" ]]; then kill -TERM "$isaac_pid" 2>/dev/null || true; fi
    wait 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
camera_arguments=()
for argument in "$@"; do
    if [[ "$argument" == "--mirror-joints" ]]; then
        exec "$isaac_python" -B "$project_root/src/vision_teleop/simulation/isaac_simulation.py" "$@"
    fi
    if [[ "$argument" == "--measure-latency" ]]; then
        camera_arguments+=("--measure-latency")
    fi
done
"$camera_python" -B -m vision_teleop.simulation.hand_stream "${camera_arguments[@]}" &
camera_pid=$!
"$isaac_python" -B "$project_root/src/vision_teleop/simulation/isaac_simulation.py" "$@" &
isaac_pid=$!
# Stop the pair when either the preview or the simulator exits.
wait -n "$camera_pid" "$isaac_pid"
