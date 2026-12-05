#!/bin/bash
set -eu
run=<OPERATOR_HOME>/visual/gnss-phase1-guarded-13867c4/integration/linux_gpu_runs/20261205-vioprobe4
before=$run/evidence/source-owned-before.json
for ((i=0;i<100;i++)); do
    [[ -s $before && -e $run/evidence/source-probe.txt ]] && break
    [[ ! -e $run/evidence/SOURCE_RUNTIME_RESULT.json ]] || exit 0
    sleep 1
done
cid=$(python3 - "$before" <<'PY'
import json, re, sys
r = next(r for r in json.load(open(sys.argv[1])) if r['Name'] == '/gnss-gpu-physics-20261205-vioprobe4')
assert re.fullmatch('[0-9a-f]{64}', r['Id'])
assert r['Config']['Labels']['com.docker.compose.project'] == 'gnss-gpu-20261205-vioprobe4'
print(r['Id'])
PY
)
docker inspect --format "physics_init={{.HostConfig.Init}} image={{.Image}}" "$cid"
docker exec "$cid" timeout 210 bash -c '
 run=/tmp/gnss-vio-source-20261205-vioprobe4
 printf "PID 1 cmdline: "
 tr "\000" " " < /proc/1/cmdline
 printf "\n"
 ps -p 1 -o pid,ppid,pgid,sid,stat,comm
 printf "snapshot watcher pid=%s\n" "$$"
 while ! grep -Eq "\"phase\": \"end\"" "$run/phases.jsonl" 2>/dev/null && [ ! -e "$run/cleanup.log" ]; do sleep 1; done
 for ((i=0;i<100;i++)); do
     date -Ins
     ps -eo pid,ppid,pgid,sid,stat,comm
     if [ -f "$run/collection.exit" ]; then cat "$run/collection.exit"; break; fi
     sleep .4
 done
'
