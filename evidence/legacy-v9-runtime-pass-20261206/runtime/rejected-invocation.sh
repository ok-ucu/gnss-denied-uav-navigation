#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/checkout"
exec 2>&1
set -x
date -Ins
export PHASE1_SOURCE_SHA=4d12cbbdee58192d2fb886992c558ee764ca3cc1
test "$(git branch --show-current)" = review/legacy-v9-no-derotation-20261206
test "$(git rev-parse HEAD)" = "$PHASE1_SOURCE_SHA"
test "$(git rev-parse HEAD^{tree})" = d879d5918d720abf2c5baf084b24f2770257c72e
test -z "$(git status --porcelain=v1)"
git cat-file -e 'd33f66008fd7b6de332c96dd324b8ddbd320c194^{commit}'
test -r /usr/share/glvnd/egl_vendor.d/10_nvidia.json
test ! -e integration/linux_gpu_runs/20261206-v9-disarmed1
rc=0
python3 -B integration/linux_gpu/run_source_runtime.py --run-id 20261206-v9-disarmed1 --ros-domain 123 --egl-vendor-file /usr/share/glvnd/egl_vendor.d/10_nvidia.json --execute --probe || rc=$?
date -Ins
printf 'launcher_exit=%s\n' "$rc"
exit "$rc"
