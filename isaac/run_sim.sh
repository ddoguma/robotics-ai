#!/usr/bin/env bash
# Launch the Part B-1 Isaac Sim scene (Isaac Sim 4.5.0, conda env env_isaaclab).
# Do NOT source /opt/ros/humble in this shell: Isaac Sim uses its bundled ROS 2 Humble libraries.
# Usage: bash isaac/run_sim.sh [--headless] [--save-usd scene.usd] [--duration SEC]
set -eo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY="${ISAAC_PY:-$HOME/miniconda3/envs/env_isaaclab/bin/python}"
export ROS_DISTRO=humble
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
ISAAC_ROOT="$("$PY" -c 'import isaacsim,os;print(os.path.dirname(isaacsim.__file__))')"
ROS_LIB="$ISAAC_ROOT/exts/isaacsim.ros2.bridge/humble/lib"
[ -d "$ROS_LIB" ] || { echo "bundled ROS 2 humble lib not found: $ROS_LIB" >&2; exit 1; }
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+$LD_LIBRARY_PATH:}$ROS_LIB"
export OMNI_KIT_ACCEPT_EULA=YES
exec "$PY" "$HERE/so101_b1_sim.py" "$@"
