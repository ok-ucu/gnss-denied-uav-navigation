#!/bin/bash
set -euo pipefail
cd <OPERATOR_HOME>/visual/gnss-phase1-guarded-13867c4
exec 2>&1
set -x
date -Ins
export PHASE1_SOURCE_SHA=13867c4a2284def8a87dd1d71e250f99a7e1bff9
test "$(git branch --show-current)" = gazebo-sitl-integration
test "${#PHASE1_SOURCE_SHA}" -eq 40
test "$(git rev-parse HEAD)" = "$PHASE1_SOURCE_SHA"
test -z "$(git status --porcelain=v1)"
git cat-file -e 'd33f66008fd7b6de332c96dd324b8ddbd320c194^{commit}'
test -f integration/linux_gpu/verified_disarmed.py
printf '%s\n' '70f16bfac72b34665254441dbd57e05e901b58ec49d552ffcbd6c9f233921963  integration/linux_gpu/run_source_runtime.py' | sha256sum -c -
docker compose version
test "$(docker image inspect --format '{{.Id}} {{.Os}}/{{.Architecture}}' gnss-phase1-camera:linux-gpu)" = 'sha256:1653eb3241db282628fab9a528328aede57d556c0f16bdaa3e0d7ef3c49faed9 linux/amd64'
test "$(docker image inspect --format '{{.Id}} {{.Os}}/{{.Architecture}}' gnss-phase1-sitl:linux-gpu)" = 'sha256:9fd0c162fa51496d6456fb52001307e56030bf5ed325755a2797e5661435784a linux/amd64'
test -r /usr/share/glvnd/egl_vendor.d/10_nvidia.json
test ! -e integration/linux_gpu_runs/20261205-vioprobe4
rc=0
python3 -B integration/linux_gpu/run_source_runtime.py --run-id 20261205-vioprobe4 --ros-domain 123 --egl-vendor-file /usr/share/glvnd/egl_vendor.d/10_nvidia.json --execute --probe || rc=$?
date -Ins
printf 'launcher_exit=%s\n' "$rc"
exit "$rc"
