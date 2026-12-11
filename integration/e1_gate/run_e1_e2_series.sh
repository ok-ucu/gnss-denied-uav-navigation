#!/usr/bin/env bash
# AMD64-R1: offline tests, preflight, E1 (1 run), E2 series (3x60 s + 1x300 s)
# with the SITL stop protocol (sitl_stop.py), then a summary.
#
# Usage (Linux amd64 NVIDIA host, repository root, clean committed tree):
#   bash integration/e1_gate/run_e1_e2_series.sh --date 20261210 \
#     --runtime-candidate integration/linux_gpu_runs/<candidate>.json [--suffix b] \
#     [--approval-e1 FILE] [--approval-e2 FILE] [--only e1|e2] [--dry-run]
#
# Exit: 0 all PASS, 1 any FAIL, 2 BLOCKED / NOT TESTED / preflight problem.
# Never removes containers, images, networks or volumes (only its own temporary
# capacity-probe networks, see gate_networks.py); never pushes or commits.
set -uo pipefail

DATE='' CANDIDATE='' SUFFIX=a APPROVAL_E1='' APPROVAL_E2='' ONLY=all DRY=0

while [ $# -gt 0 ]; do
  case "$1" in
    --date) DATE=$2; shift 2 ;;
    --runtime-candidate) CANDIDATE=$2; shift 2 ;;
    --suffix) SUFFIX=$2; shift 2 ;;
    --approval-e1) APPROVAL_E1=$2; shift 2 ;;
    --approval-e2) APPROVAL_E2=$2; shift 2 ;;
    --only) ONLY=$2; shift 2 ;;
    --dry-run) DRY=1; shift ;;
    -h|--help) sed -n '2,12p' "$0"; exit 0 ;;
    *) echo "Unknown argument: $1" >&2; exit 2 ;;
  esac
done

fail() { echo "PREFLIGHT: $*" >&2; exit 2; }
[[ $DATE =~ ^[0-9]{8}$ ]] || fail '--date YYYYMMDD required'
[[ $SUFFIX =~ ^[a-z0-9]+$ ]] || fail '--suffix must be [a-z0-9]+'
case "$ONLY" in all|e1|e2) ;; *) fail '--only must be all, e1 or e2' ;; esac
[ "$ONLY" = e2 ] || [ -f "$CANDIDATE" ] || fail '--runtime-candidate file required for E1'

ROOT=$(git rev-parse --show-toplevel 2>/dev/null) || fail 'run inside the repository'
cd "$ROOT" || exit 2
RUNS=integration/linux_gpu_runs
SUMMARY=$RUNS/SERIES-$DATE-$SUFFIX.txt
# Image IDs come from the manifest only (no second copy to drift).
CAMERA_IMAGE=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["images"]["physics"])' \
  integration/e1_gate/AMD64_R1_MANIFEST.json) || fail 'manifest unreadable'
FCU_IMAGE=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["images"]["fcu"])' \
  integration/e1_gate/AMD64_R1_MANIFEST.json) || fail 'manifest unreadable'

# ---------------------------------------------------------------- preflight
[ "$(uname -s)" = Linux ] || fail 'Linux host required'
[ "$(uname -m)" = x86_64 ] || fail 'amd64 (x86_64) host required'
[ -z "$(git status --porcelain --untracked-files=normal)" ] || fail 'working tree not clean; commit first'
command -v docker >/dev/null || fail 'docker CLI not found'
docker info >/dev/null 2>&1 || fail 'docker daemon not reachable'
for image in "$CAMERA_IMAGE" "$FCU_IMAGE"; do
  docker image inspect "$image" >/dev/null 2>&1 || fail "image missing: $image (no pull/build here)"
done
for id in "e1$SUFFIX" "e2$SUFFIX" "e2${SUFFIX}2" "e2${SUFFIX}3" "e2${SUFFIX}long"; do
  [ ! -e "$RUNS/$DATE-$id" ] || fail "run directory already exists: $RUNS/$DATE-$id (choose a new --suffix)"
done
MANIFEST_SHA=$(sha256sum integration/e1_gate/AMD64_R1_MANIFEST.json | cut -d' ' -f1)

echo "== offline gate tests"
python3 -B -m unittest discover -s integration/e1_gate -p 'test_*.py' >/dev/null 2>&1 \
  || fail 'offline gate tests failed; run them verbosely'

mkdir -p "$RUNS"
echo "commit $(git rev-parse HEAD)  manifest $MANIFEST_SHA" | tee "$SUMMARY"
# Every run creates its own Docker network and the gates never remove it; after a few
# dozen runs the daemon's address pools are exhausted and a run cannot start
# (20261211-e2dlong). Check BEFORE the series that one network per run can be created.
case "$ONLY" in all) NETWORKS=5 ;; e1) NETWORKS=1 ;; e2) NETWORKS=4 ;; esac
if [ "$DRY" = 1 ]; then
  echo "gate networks on this host: $(docker network ls --filter name=gnss- --format '{{.Name}}' | grep -cE '^gnss-(gpu|p1-integrated)-')"
  echo 'DRY RUN: preflight OK, nothing started'; exit 0
fi
python3 -B integration/e1_gate/gate_networks.py --check-capacity "$NETWORKS" \
  || fail "Docker cannot create $NETWORKS networks for this series. Remove unused gate networks: python3 -B integration/e1_gate/gate_networks.py --prune"

worst=0
record() {  # record <exit code>
  if [ "$1" = 1 ]; then worst=1; elif [ "$1" != 0 ] && [ "$worst" = 0 ]; then worst=2; fi
}
report() {  # report <run id> <result file>
  python3 -B - "$RUNS/$1" "$2" <<'PY' | tee -a "$SUMMARY"
import json, sys
from pathlib import Path
run, name = Path(sys.argv[1]), sys.argv[2]
def load(path):
    try: return json.loads(path.read_text())
    except (OSError, ValueError): return {}
result, stop = load(run / name), load(run / 'evidence/SITL_STOP.json')
verdict = result.get('e1') or result.get('e2_run') or 'NO RESULT'
df = load(run / 'evidence' / ('dataflash-e1.json' if name.startswith('E1') else 'dataflash-e2.json'))
checks = df.get('checks') or {}
print('%s  %s  stop=%s coverage=%s exit=%s parsed=%s covers=%s drops=%s' % (
    run.name, verdict, stop.get('stop'), stop.get('coverage'), stop.get('exit_code'),
    checks.get('log_parsed'), checks.get('log_covers_checks'), df.get('dropped_blocks')))
for key, value in (result.get('criteria') or {}).items():
    if value != 'PASS':
        print('    %s = %s' % (key, value))
PY
}

approval() { [ -n "$1" ] && printf -- '--approval\n%s\n' "$1"; }

# ---------------------------------------------------------------- E1
if [ "$ONLY" != e2 ]; then
  id=$DATE-e1$SUFFIX
  echo "== E1 $id"
  mapfile -t extra < <(approval "$APPROVAL_E1")
  python3 -B integration/e1_gate/run_e1_gate.py --run-id "$id" --manifest-sha256 "$MANIFEST_SHA" \
    --runtime-candidate "$CANDIDATE" "${extra[@]}" --execute
  code=$?; record $code; report "$id" E1_RESULT.json
  if [ $code != 0 ]; then
    echo "E1 not PASS (exit $code); E2 not started. See $RUNS/$id" | tee -a "$SUMMARY"
    exit $code
  fi
fi

# ---------------------------------------------------------------- E2
if [ "$ONLY" != e1 ]; then
  mapfile -t extra < <(approval "$APPROVAL_E2")
  for spec in "e2$SUFFIX:60" "e2${SUFFIX}2:60" "e2${SUFFIX}3:60" "e2${SUFFIX}long:300"; do
    id=$DATE-${spec%%:*}; duration=${spec##*:}
    echo "== E2 $id (${duration} s)"
    python3 -B integration/e1_gate/run_e2_r1.py --run-id "$id" --manifest-sha256 "$MANIFEST_SHA" \
      --camera-image "$CAMERA_IMAGE" --fcu-image "$FCU_IMAGE" --probe-duration-s "$duration" \
      "${extra[@]}" --execute
    code=$?; record $code; report "$id" E2_RESULT.json
    if [ $code != 0 ]; then
      echo "E2 series stopped at $id (exit $code)" | tee -a "$SUMMARY"
      break
    fi
  done
fi

echo "== summary: $SUMMARY (overall exit $worst)"
exit $worst
