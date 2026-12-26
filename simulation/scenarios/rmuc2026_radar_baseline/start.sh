#!/usr/bin/env bash
set -euo pipefail
scenario=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
project=$(cd -- "$scenario/../../.." && pwd)
gazebo_project="${GAZEBO_WORKSPACE:-$HOME/Documents/gazebo_ws}"
set +u
source /opt/ros/jazzy/setup.bash
set -u
side=${1:-west}
case "$side" in east|west) ;; *) printf 'Usage: %s [west|east] [--bridge|--fusion|gz sim options]\n' "$0" >&2; exit 2;; esac
if [[ $# -gt 0 ]]; then shift; fi
export ASSEMBLY_GZ_PARTITION="bngu_rmuc2026_${side}"
export ASSEMBLY_ROS_DOMAIN_ID=$([[ "$side" == west ]] && echo 85 || echo 86)
export ASSEMBLY_RUNTIME="$project/build/sim-p0/rule-placement/$side"
mkdir -p "$ASSEMBLY_RUNTIME"
launcher="$gazebo_project/start-radar-assembly.sh"
case "${1:-}" in
  --bridge) exec "$launcher" --bridge ;;
  --fusion) exec /usr/bin/python3 "$gazebo_project/station_assembly/fusion.py" "$ASSEMBLY_RUNTIME/$side.json" ;;
esac
"$launcher" --generate
/usr/bin/python3 "$scenario/generate.py" "$ASSEMBLY_RUNTIME/station.json" "$ASSEMBLY_RUNTIME"
exec "$launcher" --gz sim "$@" "$ASSEMBLY_RUNTIME/$side.sdf"
