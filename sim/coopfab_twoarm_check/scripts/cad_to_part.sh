#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# One unattended command: slice a mesh and run the simulated geometric
# check on the headless Gazebo cell. The right arm stays parked.
# The report is not a camera inspection.
#
# Usage: cad_to_part.sh PART.stl [report_dir]

set -eu

if [[ $# -lt 1 ]]; then
    echo "usage: cad_to_part.sh PART.stl [report_dir]" >&2
    exit 2
fi

stl=$(readlink -f "$1")
report_dir=${2:-${COOPFAB_ROOT:-/ws/src/coopfab}/artifacts/cad_loop}
mkdir -p "$report_dir"
export COOPFAB_LOOP_ONLY=1
export COOPFAB_LOOP_MODE=i
export COOPFAB_LOOP_STL="$stl"
export COOPFAB_LOOP_REPORT_DIR="$report_dir"

# The launch exits when the print head exits. The report is the result.
ros2 launch coopfab_twoarm_check headless_gz.launch.py || true

report="$report_dir/report.json"
if [[ ! -f "$report" ]]; then
    echo "missing report $report" >&2
    exit 1
fi
python3 - "$report" <<'PY'
import json
import sys

document = json.load(open(sys.argv[1], encoding="utf-8"))
if document.get("check_kind") != "simulated_geometric_check":
    sys.exit(1)
if document.get("camera_inspection") is not False:
    sys.exit(1)
sys.exit(0 if document.get("pass") is True else 1)
PY
