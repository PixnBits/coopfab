#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Build and test /ws inside the Jazzy image. The repo is mounted at
# /ws/src/coopfab. Logs and the rosbag land under artifacts/ (gitignored).

set -u
set -o pipefail

# setup.bash references variables that are unset under `set -u`.
set +u
source /opt/ros/jazzy/setup.bash
set -u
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
