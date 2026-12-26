#!/usr/bin/env bash
# 独立验证目录，不覆盖实机安装，不构建 Livox 驱动。
set -e
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
export PATH=/usr/bin:$PATH
source /opt/ros/jazzy/setup.bash
export MAKEFLAGS="-j${JOBS:-2}"
base=build/verify
export ROS_LOG_DIR="${ROS_LOG_DIR:-$PWD/$base/ros-log}"
args=(--base-paths src --packages-ignore livox_ros2_driver livox_interfaces livox_sdk_vendor
      --build-base "$base/build" --install-base "$base/install")
colcon --log-base "$base/log" build "${args[@]}" --parallel-workers 2 --cmake-args \
    -DPython3_EXECUTABLE=/usr/bin/python3 -DRADAR_WITH_MVS=OFF -DCMAKE_BUILD_TYPE=Release \
    "-DCMAKE_CXX_FLAGS_RELEASE=-O2 -DNDEBUG"
source "$base/install/local_setup.bash"
colcon --log-base "$base/log" test "${args[@]}" --return-code-on-test-failure
colcon test-result --test-result-base "$base/build" --verbose
/usr/bin/python3 -m pytest -q tests
/usr/bin/python3 scripts/tracker_state_regression.py --sweep-2s
