#!/bin/bash
set -eu
out=$(cd "$(dirname "$0")" && pwd)
image=sha256:1653eb3241db282628fab9a528328aede57d556c0f16bdaa3e0d7ef3c49faed9
mode=$1
flags=()
[[ "$mode" != after ]] || flags+=(--init)
cid=$(docker run -d --rm --pull=never --network none --cap-drop ALL "${flags[@]}" \
  --mount "type=bind,src=$out,dst=/fixture,readonly" --entrypoint /usr/bin/ruby "$image" \
  -e 'trap("TERM") { exit 23 }; sleep 45')
# Only this newly created fixture container is stopped.
trap 'docker stop --time 2 "$cid" >/dev/null 2>&1 || true' EXIT
docker inspect --format 'image={{.Image}} init={{.HostConfig.Init}} network={{.HostConfig.NetworkMode}}' "$cid"
docker exec "$cid" timeout 24 python3 -B /fixture/lifecycle.py "$mode"
