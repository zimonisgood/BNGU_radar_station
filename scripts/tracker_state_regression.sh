#!/usr/bin/env bash
set -e
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source "$here/ros_env.bash"
exec /usr/bin/python3 "$here/tracker_state_regression.py" "$@"
