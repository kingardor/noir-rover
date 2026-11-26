#!/usr/bin/env bash
# Start the ROS bridge (ros-noetic/bridge.py) in the RoboStack env, on this computer only.
# The app starts this itself when a robot is configured (src/robot/scout.py); run it by hand
# only for debugging. ROS_MASTER_URI and ROS_IP come from the environment.
#
# The ROS node gets a new XML-RPC address on every start on purpose: that is what makes the
# robot's motor node re-subscribe to /cmd_vel after a restart. Never pin it.
set -euo pipefail
cd "$(dirname "$0")/.."

PORT="${BRIDGE_PORT:-8011}"
MAMBA="${MAMBA:-/opt/homebrew/opt/micromamba/bin/micromamba}"

if [[ ! -f catkin_ws/devel/setup.bash ]]; then
  echo "catkin_ws is not built: run make build-bridge" >&2
  exit 1
fi

python3 scripts/bridge_port.py "$PORT"
exec "$MAMBA" run -n ros_env bash -c '
  set -e
  source "$1/catkin_ws/devel/setup.bash"
  cd "$1/ros-noetic"
  export ROS_MASTER_URI="$2" ROS_IP="$3"
  exec python -m uvicorn bridge:app --host 127.0.0.1 --port "$4" --log-level warning
' bash "$PWD" "${ROS_MASTER_URI:-http://10.42.0.1:11311}" "${ROS_IP:-10.42.0.181}" "$PORT"
