#!/bin/bash
set -euo pipefail
out=$(cd "$(dirname "$0")" && pwd)
root=/home/solomiia/visual/mavros-jazzy-bootstrap-review-20261206.JFWtYdwL/checkout
image=sha256:eeba41819880d63018915092d383c5fc6d0a327ec7d230ebe349669975685aaf
name=gnss-p1-timesync-20261206v9diag3
exec 2>&1
set -x
date -Ins
test "$(git -C "$root" branch --show-current)" = fix/legacy-mavros-jazzy-bootstrap
test "$(git -C "$root" rev-parse HEAD)" = 53af62d2ab18964b43306c181766287ddccef1ec
test -z "$(git -C "$root" status --porcelain)"
test ! -e "$out/container.id"
test ! -e "/home/solomiia/visual/mavros-evidence-permissions-20261206.wnyFcgEI/protocol/replay-final"
rc=0
timeout --kill-after=10s 300s docker run --pull=never --platform linux/amd64 --name "$name" --cidfile "$out/container.id" --network none --cap-drop ALL --security-opt no-new-privileges --env ROS_DOMAIN_ID=82 --mount "type=bind,src=$root/integration,dst=/opt/integration,readonly" --mount "type=bind,src=/home/solomiia/visual/mavros-evidence-permissions-20261206.wnyFcgEI/protocol,dst=/evidence" --entrypoint bash "$image" /opt/integration/linux_gpu/check_timesync.sh /evidence/replay-final > "$out/stdout.log" 2> "$out/stderr.log" || rc=$?
printf '%s\n' "$rc" > "$out/diagnostic.exit"
if [[ -s "$out/container.id" ]]; then
 cid=$(cat "$out/container.id")
 [[ "$cid" =~ ^[a-f0-9]{64}$ ]]
 if [[ $(docker container inspect --format '{{.State.Running}}' "$cid") == true ]]; then
  timeout 20s docker stop --timeout 8 "$cid"
 fi
 docker container inspect --format '{{json .State}} {{.Image}} {{.HostConfig.NetworkMode}}' "$cid" > "$out/container-final.txt"
 docker rm "$cid"
 code=0
 docker container inspect "$cid" > /dev/null 2> "$out/container-after-removal.stderr.log" || code=$?
 printf '%s\n' "$code" > "$out/cleanup-inspect.exit"
 test "$code" -eq 1
fi
date -Ins
exit "$rc"
