#!/bin/bash
set -euo pipefail
cd <OPERATOR_HOME>/visual/gnss-phase1-guarded-13906d3
exec 2>&1
set -x
date -Ins
export PHASE1_SOURCE_SHA=13906d34b42b6581a860918b19fb94d7f30ae4fc
test "$(git branch --show-current)" = gazebo-sitl-integration
test "${#PHASE1_SOURCE_SHA}" -eq 40
test "$(git rev-parse HEAD)" = "$PHASE1_SOURCE_SHA"
test -z "$(git status --porcelain=v1)"
git cat-file -e 'd33f66008fd7b6de332c96dd324b8ddbd320c194^{commit}'
test -f integration/linux_gpu/verified_disarmed.py
printf '%s\n' 'b2e68a53acc2a2d5045c2bfca28e7a29eca9f44a334ac32a2d4995baba3cc416  integration/linux_gpu/run_source_runtime.py' | sha256sum -c -
docker compose version
test "$(docker image inspect --format '{{.Id}} {{.Os}}/{{.Architecture}}' gnss-phase1-camera:linux-gpu)" = 'sha256:1653eb3241db282628fab9a528328aede57d556c0f16bdaa3e0d7ef3c49faed9 linux/amd64'
test "$(docker image inspect --format '{{.Id}} {{.Os}}/{{.Architecture}}' gnss-phase1-sitl:linux-gpu)" = 'sha256:9fd0c162fa51496d6456fb52001307e56030bf5ed325755a2797e5661435784a linux/amd64'
test -r /usr/share/glvnd/egl_vendor.d/10_nvidia.json
test ! -e integration/linux_gpu_runs/20261205-vioprobe3
rc=0
python3 -B integration/linux_gpu/run_source_runtime.py --run-id 20261205-vioprobe3 --ros-domain 123 --egl-vendor-file /usr/share/glvnd/egl_vendor.d/10_nvidia.json --execute --probe || rc=$?
date -Ins
printf 'launcher_exit=%s\n' "$rc"
exit "$rc"
