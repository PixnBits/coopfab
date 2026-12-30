#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Build and test /ws inside the Jazzy image. The repo is mounted at
# /ws/src/coopfab. Logs and the rosbag land under artifacts/ (gitignored).

set -u
set -o pipefail

# Gazebo transport on loopback. Do not clear these for `--network none`.
export GZ_IP="${GZ_IP:-127.0.0.1}"
export GZ_PARTITION="${GZ_PARTITION:-coopfab}"
echo "GZ_IP=${GZ_IP} GZ_PARTITION=${GZ_PARTITION}"

# setup.bash references variables that are unset under `set -u`.
set +u
source /opt/ros/jazzy/setup.bash
# SO-101 description install. Source before the /ws overlay so this
# underlay is on AMENT_PREFIX_PATH when the workspace is built and tested.
source /opt/so_arm_ws/install/setup.bash
set -u
if ! ros2 pkg prefix so_arm101_description >/dev/null 2>&1; then
    echo "so_arm101_description is not on AMENT_PREFIX_PATH" >&2
    exit 1
fi
cd /ws
mkdir -p /ws/src/coopfab/artifacts/logs

# The container user may not own a HOME entry. Git still needs a config dir.
export HOME="${HOME:-/tmp}"
git config --global --add safe.directory /ws/src/coopfab 2>/dev/null || true
git config --global --add safe.directory '*' 2>/dev/null || true

copy_logs() {
    local dest="$1"
    mkdir -p "${dest}"
    if [[ -d /ws/log ]]; then
        cp -a /ws/log/. "${dest}/" || true
    fi
}

colcon build --event-handlers console_direct+ \
    2>&1 | tee /ws/src/coopfab/artifacts/logs/colcon_build.log
build_rc=${PIPESTATUS[0]}
copy_logs /ws/src/coopfab/artifacts/logs/colcon
if [[ "${build_rc}" -ne 0 ]]; then
    exit "${build_rc}"
fi

# Overlay the just-built workspace so tests can find coopfab_twoarm_check.
if [[ ! -f /ws/install/setup.bash ]]; then
    echo "missing /ws/install/setup.bash after colcon build" >&2
    exit 1
fi
set +u
source /ws/install/setup.bash
set -u
if ! ros2 pkg prefix so_arm101_description >/dev/null 2>&1; then
    echo "so_arm101_description missing after the /ws overlay" >&2
    exit 1
fi
# Isolated install: the ament index lives under the package prefix, not /ws/install.
export AMENT_PREFIX_PATH="/ws/install/coopfab_twoarm_check${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
echo "AMENT_PREFIX_PATH=${AMENT_PREFIX_PATH}"

# Resolve the commit before any bare-repo workaround. A worktree .git
# file points at a gitdir that is not mounted here. COOPFAB_COMMIT or
# artifacts/COMMIT (written by the host before docker run) is the SHA
# the manifest records.
resolve_commit() {
    local sha="${COOPFAB_COMMIT:-}"
    if [[ ! "${sha}" =~ ^[0-9a-f]{40}$ ]]; then
        sha=$(git -C /ws/src/coopfab rev-parse HEAD 2>/dev/null || true)
    fi
    if [[ ! "${sha}" =~ ^[0-9a-f]{40}$ ]] && [[ -f /ws/src/coopfab/artifacts/COMMIT ]]; then
        sha=$(tr -d '[:space:]' < /ws/src/coopfab/artifacts/COMMIT)
    fi
    if [[ ! "${sha}" =~ ^[0-9a-f]{40}$ ]]; then
        echo "COOPFAB_COMMIT is not a 40-digit sha" >&2
        exit 1
    fi
    export COOPFAB_COMMIT="${sha}"
}
resolve_commit
echo "COOPFAB_COMMIT=${COOPFAB_COMMIT}"

# A git worktree's .git file points at a gitdir that is not mounted.
# `git init <dir>` would put the git dir in <dir>/.git, so GIT_DIR must be
# a bare repo. Check E then sees this tree's .gitignore. Do not rewrite
# /ws/src/coopfab/.git.
if ! git -C /ws/src/coopfab rev-parse --is-inside-work-tree >/dev/null 2>&1; then
    rm -rf /tmp/coopfab-git
    git init --bare /tmp/coopfab-git || exit 1
    export GIT_DIR=/tmp/coopfab-git
    export GIT_WORK_TREE=/ws/src/coopfab
fi

colcon test --event-handlers console_direct+ \
    2>&1 | tee /ws/src/coopfab/artifacts/logs/colcon_test.log
test_rc=${PIPESTATUS[0]}

colcon test-result --verbose \
    2>&1 | tee /ws/src/coopfab/artifacts/logs/colcon_test_result.log
result_rc=${PIPESTATUS[0]}

copy_logs /ws/src/coopfab/artifacts/logs/colcon

if [[ "${test_rc}" -ne 0 ]]; then
    exit "${test_rc}"
fi
exit "${result_rc}"
