#!/usr/bin/env bash
# tracker_state_regression.py 的薄封装：source ROS/工作空间，使用系统 Python。
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(dirname "$SCRIPT_DIR")"
ROS_SETUP="/opt/ros/jazzy/setup.bash"
WS_SETUP="$WS_DIR/install/setup.bash"

if [ ! -f "$ROS_SETUP" ]; then
  echo "找不到 $ROS_SETUP" >&2
  exit 1
fi
if [ ! -f "$WS_SETUP" ]; then
  echo "找不到 $WS_SETUP，请先 colcon build" >&2
  exit 1
fi

# shellcheck disable=SC1090
source "$ROS_SETUP"
# shellcheck disable=SC1091
source "$WS_SETUP"

export PATH=/usr/bin:$PATH
exec /usr/bin/python3 "$SCRIPT_DIR/tracker_state_regression.py" "$@"
