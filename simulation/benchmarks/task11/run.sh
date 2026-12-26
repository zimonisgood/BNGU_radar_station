#!/usr/bin/env bash
set -eo pipefail
base=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo=$(cd -- "$base/../../.." && pwd)
export TASK11_REPO="${TASK11_REPO:-$repo}"
export TASK11_ASSETS="${TASK11_ASSETS:-$HOME/Documents/Codex}"
export TASK11_OUTPUT_ROOT="${TASK11_OUTPUT_ROOT:-$TASK11_ASSETS/task11}"
[[ $TASK11_OUTPUT_ROOT = /* ]] || { echo "TASK11_OUTPUT_ROOT must be absolute" >&2; exit 2; }
mkdir -p "$TASK11_OUTPUT_ROOT"
out="$TASK11_OUTPUT_ROOT/${1:?run name}"
mkdir "$out"
export PATH="/usr/bin:$PATH"
source /opt/ros/jazzy/setup.bash
source "$TASK11_REPO/build/task04/install/setup.bash"
export TASK06_ROS_DOMAIN_ID="${TASK06_ROS_DOMAIN_ID:-125}" TASK06_GZ_PARTITION=bngu_task11_$RANDOM
export ROS_DOMAIN_ID="$TASK06_ROS_DOMAIN_ID" GZ_PARTITION="$TASK06_GZ_PARTITION"
export TASK10_ALT_OCCLUSION=1
run_scene() (
    local scene=$1
    mkdir "$out/$scene"
    local dir="$out/$scene"
    cleanup() {
        touch "$dir/stop"
        if [[ -n ${sim:-} ]]; then kill -TERM -- "-$sim" 2>/dev/null || true; fi
        wait 2>/dev/null || true
    }
    trap cleanup EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM
    if [[ ${TASK11_PROFILE:-0} == 1 ]]; then
        export TASK11_CALLBACK_OUTPUT="$dir"
        export PYTHONPATH="$base/profile${PYTHONPATH:+:$PYTHONPATH}"
    fi
    setsid bash "$base/start-integrated.sh" >"$dir/system.log" 2>&1 &
    sim=$!
    sleep 6
    source "$TASK11_ASSETS/task08/install-jazzy/local_setup.bash"
    if [[ ${TASK11_FULL_PROBE:-1} == 1 ]]; then
        timeout 30 stdbuf -oL gz topic -f -t /station/camera/pinhole >"$dir/gz-camera-hz.log" 2>&1 &
        gzrate=$!
    fi
    /usr/bin/python3 "$base/monitor.py" "$dir/ros.json" "$dir/stop" >"$dir/monitor.log" 2>&1 &
    ros=$!
    /usr/bin/python3 "$base/resources.py" "$sim" "$dir/stop" "$dir/resources.jsonl" >"$dir/resources.log" 2>&1 &
    resource=$!
    timeout 85 /usr/bin/python3 "$repo/simulation/scenarios/task10_dynamic/capture.py" "$scene" "$dir/truth.json" >"$dir/capture.log" 2>&1
    touch "$dir/stop"
    if [[ -n ${gzrate:-} ]]; then kill "$gzrate" 2>/dev/null || true; fi
    wait "$ros" "$resource"
)
shift
for scene in "$@"; do run_scene "$scene"; done
