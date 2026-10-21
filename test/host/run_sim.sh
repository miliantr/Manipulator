#!/usr/bin/env bash
# Builds the unmodified firmware sources against host stubs + plant model and
# runs the scenario. Usage: test/host/run_sim.sh [-v]   (-v echoes firmware Serial)
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
FW="$HERE/../../RobotArm5Axis"
OUT="${TMPDIR:-/tmp}/robot5_sim"
mkdir -p "$OUT"
${CXX:-g++} -std=gnu++14 -O2 -Wall -Wextra -Wno-unused-parameter \
  -I"$HERE/stubs" -I"$FW" \
  "$FW"/*.cpp "$HERE/sim_core.cpp" "$HERE/sim_plant.cpp" "$HERE/sim_main.cpp" \
  -o "$OUT/sim.exe"
"$OUT/sim.exe" "$@"
