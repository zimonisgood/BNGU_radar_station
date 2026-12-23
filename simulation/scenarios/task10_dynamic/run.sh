#!/usr/bin/env bash
set -eo pipefail
d=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
scene=${1:?crossing, occlusion or reentry}
trial=${2:?trial number}
repo=${TASK10_REPO:-$HOME/Documents/BNGU_radar_station}
out=${TASK10_DATA_DIR:-$HOME/Documents/Codex/task10}
launcher=${TASK10_LAUNCHER:-$HOME/Documents/Codex/task08-validate/start-integrated.sh}
overlay=${TASK10_OVERLAY:-$HOME/Documents/Codex/task08/install-jazzy}
mkdir -p "$out"
if [[ -e "$out/$scene-$trial.json" || -e "$out/$scene-$trial-system.log" ]]; then
    printf 'Output already exists for %s-%s. Choose a new trial name.\n' "$scene" "$trial" >&2
    exit 1
fi
export PATH="/usr/bin:$PATH"
source /opt/ros/jazzy/setup.bash
source "$repo/build/task04/install/setup.bash"
export TASK06_ROS_DOMAIN_ID="${TASK10_ROS_DOMAIN_ID:-124}" TASK06_GZ_PARTITION="${TASK10_GZ_PARTITION:-bngu_task10}"
export ROS_DOMAIN_ID="$TASK06_ROS_DOMAIN_ID" GZ_PARTITION="$TASK06_GZ_PARTITION"
cleanup() {
    if [[ -n ${sim:-} ]]; then kill -TERM -- "-$sim" 2>/dev/null || true; fi
    wait 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
setsid bash "$launcher" >"$out/$scene-$trial-system.log" 2>&1 &
sim=$!
sleep 6
source "$overlay/local_setup.bash"
# Keep a snapshot of the calibration beside a fresh collection directory.
if [[ ! -e "$out/station.json" ]]; then
    cp "$repo/build/sim-p0/assembly/station.json" "$out/station.json"
fi
if [[ ! -e "$out/layout.json" ]]; then
    cp "$repo/simulation/scenarios/rmuc2026_field/layout.json" "$out/layout.json"
fi
timeout 85 /usr/bin/python3 "$d/capture.py" "$scene" "$out/$scene-$trial.json"
