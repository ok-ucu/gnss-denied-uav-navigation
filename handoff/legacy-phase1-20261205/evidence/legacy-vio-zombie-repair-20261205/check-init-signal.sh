#!/bin/bash
set -euo pipefail
cid=$(docker run -d --init --pull=never --network none --cap-drop ALL --entrypoint /usr/bin/ruby sha256:1653eb3241db282628fab9a528328aede57d556c0f16bdaa3e0d7ef3c49faed9 -e 'trap("TERM") { puts "Ruby received TERM"; exit 23 }; puts "ready"; STDOUT.flush; sleep 20')
trap 'docker rm -f "$cid" >/dev/null 2>&1 || true' EXIT
for ((i=0;i<30;i++)); do
  if docker logs "$cid" 2>&1 | grep -qx ready; then break; fi
  sleep .1
done
docker logs "$cid" 2>&1 | grep -qx ready
timeout 8 docker stop -t 3 "$cid"
docker logs "$cid"
status=$(docker inspect --format '{{.State.ExitCode}}' "$cid")
printf 'container_exit=%s\n' "$status"
test "$status" = 23
