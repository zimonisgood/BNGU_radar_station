#!/usr/bin/env bash
# Compile and run the PCL PCD load check for a reference map.
set -euo pipefail
pcd=${1:?usage: check_pcd_pcl.sh <file.pcd>}
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
exe=${TMPDIR:-/tmp}/pcl_load_check
usb_flags=$(pkg-config --libs libusb-1.0 2>/dev/null || echo "-lusb-1.0")
g++ -O2 -std=c++17 "$root/simulation/tools/pcl_load_check.cpp" -o "$exe" \
  $(pkg-config --cflags --libs pcl_io) $usb_flags
"$exe" "$pcd"
