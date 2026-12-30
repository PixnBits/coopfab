#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Force service-reply writes to fail and record what controller_manager does.
# Not used by docker/run_tests.sh. The hook stays off unless this script sets
# COOPFAB_FORCE_REPLY_WRITE_FAIL=1.
#
# Usage (inside the sim image, repo mounted at /ws/src/coopfab):
#   proof_issue4_reply_fail.sh abort /tmp/proof-abort
#   proof_issue4_reply_fail.sh survive /tmp/proof-survive
set -u
set -o pipefail

mode=${1:?abort or survive}
out=${2:?output directory}
case "$mode" in
  abort|survive) ;;
  *) echo "mode must be abort or survive" >&2; exit 2 ;;
esac

src=/ws/src/coopfab
shim_src="$src/docker/issue4_force_reply_write_fail.cpp"
mkdir -p "$out"
log="$out/launch.log"
: >"$log"

if [[ ! -f "$shim_src" ]]; then
  echo "missing $shim_src" | tee "$out/result.txt"
  exit 1
fi

write_sym=_ZN8eprosima7fastdds3dds10DataWriter5writeEPvRNS_8fastrtps4rtps11WriteParamsE
topic_sym=_ZNK8eprosima7fastdds3dds10DataWriter9get_topicEv
shopt -s nullglob
fastrtps_libs=(/opt/ros/jazzy/lib/libfastrtps.so.2*)
if [[ ${#fastrtps_libs[@]} -eq 0 ]]; then
  echo "no libfastrtps.so.2 under /opt/ros/jazzy/lib" | tee "$out/result.txt"
  exit 1
fi
nm -D "${fastrtps_libs[0]}" >"$out/fastrtps-nm.txt" || {
  echo "nm failed" | tee "$out/result.txt"
  exit 1
}
if ! grep -q "$write_sym" "$out/fastrtps-nm.txt"; then
  echo "missing write symbol" | tee "$out/result.txt"
  exit 1
fi
if ! grep -q "$topic_sym" "$out/fastrtps-nm.txt"; then
  echo "missing get_topic symbol" | tee "$out/result.txt"
  grep get_topic "$out/fastrtps-nm.txt" | tee -a "$out/result.txt" || true
  exit 1
fi

if ! g++ -shared -fPIC -O2 -std=c++17 \
  -I/opt/ros/jazzy/include/fastrtps \
  -I/opt/ros/jazzy/include/fastcdr \
  "$shim_src" \
  -o /tmp/libissue4_force_reply.so \
  -L/opt/ros/jazzy/lib -Wl,-rpath,/opt/ros/jazzy/lib -lfastrtps -ldl; then
  echo "shim_compile_rc=1" | tee "$out/result.txt"
  exit 1
fi
echo "shim_compile_rc=0" | tee "$out/shim.txt"

set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source /opt/so_arm_ws/install/setup.bash
set -u

cd /ws
colcon build --packages-select coopfab_twoarm_check --event-handlers console_direct+ \
  >"$out/colcon_build.log" 2>&1
build_rc=$?
echo "colcon_rc=$build_rc" | tee -a "$out/shim.txt"
if [[ "$build_rc" -ne 0 ]]; then
  exit "$build_rc"
fi
set +u
# shellcheck disable=SC1091
source /ws/install/setup.bash
set -u
export AMENT_PREFIX_PATH="/ws/install/coopfab_twoarm_check${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1
export GZ_PARTITION=coopfab
# Preload only the launch tree. The shell's grep and sleep must not load the shim.

cleanup() {
  if [[ -n "${launch_pid:-}" ]]; then
    kill -TERM -- "-${launch_pid}" 2>/dev/null || true
    sleep 1
    kill -KILL -- "-${launch_pid}" 2>/dev/null || true
    wait "${launch_pid}" 2>/dev/null || true
  fi
}
trap cleanup EXIT

run_case() {
  local launch=$1
  local pattern=$2
  local case_log=$3
  : >"$case_log"
  LD_PRELOAD=/tmp/libissue4_force_reply.so \
    COOPFAB_FORCE_REPLY_WRITE_FAIL=1 \
    setsid ros2 launch coopfab_twoarm_check "$launch" >"$case_log" 2>&1 &
  launch_pid=$!
  local deadline=$((SECONDS + 240))
  local saw_abort=0
  local saw_patch=0
  local saw_force=0
  local alive=0
  while (( SECONDS < deadline )); do
    if grep -q "failed to send response" "$case_log" && grep -q "cannot publish data" "$case_log"; then
      saw_abort=1
    fi
    if grep -q "COOPFAB_RMW_ISSUE4_PATCH" "$case_log"; then
      saw_patch=1
    fi
    if grep -q "COOPFAB_FORCE_REPLY_WRITE_FAIL" "$case_log"; then
      saw_force=1
    fi
    # Brackets keep pgrep from matching its own command line.
    if pgrep -f "$pattern" >/dev/null 2>&1; then
      alive=1
    else
      alive=0
    fi
    if [[ "$mode" == abort && "$saw_abort" -eq 1 && "$alive" -eq 0 && "$saw_force" -eq 1 ]]; then
      echo "CASE $launch PASS abort" | tee -a "$out/result.txt"
      cleanup
      launch_pid=
      return 0
    fi
    if [[ "$mode" == survive && "$saw_patch" -eq 1 && "$saw_force" -eq 1 && "$alive" -eq 1 ]]; then
      sleep 2
      if pgrep -f "$pattern" >/dev/null 2>&1; then
        echo "CASE $launch PASS survive" | tee -a "$out/result.txt"
        cleanup
        launch_pid=
        return 0
      fi
      echo "CASE $launch FAIL died after warning" | tee -a "$out/result.txt"
      cleanup
      launch_pid=
      return 1
    fi
    if [[ "$mode" == survive && "$saw_abort" -eq 1 && "$alive" -eq 0 ]]; then
      echo "CASE $launch FAIL aborted" | tee -a "$out/result.txt"
      cleanup
      launch_pid=
      return 1
    fi
    sleep 1
  done
  echo "CASE $launch FAIL timeout saw_abort=$saw_abort saw_patch=$saw_patch saw_force=$saw_force alive=$alive" | tee -a "$out/result.txt"
  pgrep -af '[g]z|[r]os2_control' >"$out/ps-${launch}.txt" || true
  cleanup
  launch_pid=
  return 1
}

rc=0
run_case headless.launch.py '[r]os2_control_node' "$out/mock.log" || rc=1
run_case headless_gz.launch.py '[g]z sim' "$out/gz.log" || rc=1
echo "mode=$mode rc=$rc" | tee -a "$out/result.txt"
exit "$rc"
