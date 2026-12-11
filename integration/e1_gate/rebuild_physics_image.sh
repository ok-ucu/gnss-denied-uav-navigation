#!/usr/bin/env bash
# Rebuild the AMD64-R1 physics (Gazebo camera) image from linux_gpu/Camera.Dockerfile
# (pinned ardupilot_gazebo, no sun shadows, ArduPilotPlugin world-reset fix), create a
# runtime candidate and point AMD64_R1_MANIFEST.json at the new physics image.
#
# Usage (Linux amd64 NVIDIA host, repository root, clean committed tree):
#   bash integration/e1_gate/rebuild_physics_image.sh --id 20261212a [--dry-run]
#
# FCU, firmware, transport and the MAVROS overlay stay as in the manifest; only the
# physics image changes. The manifest FCU and transport images must exist locally;
# their build records (/opt/phase1, /tmp/patch_install) are exported for the candidate
# (runtime_candidate.py re-verifies them). The image is checked for the reset fix and
# the pinned plugin commit before the manifest changes.
# Afterwards: review `git diff integration/e1_gate/AMD64_R1_MANIFEST.json`, commit it,
# then run run_e1_e2_series.sh and E3 with the printed --runtime-candidate.
# Exit: 0 done, 2 preflight or build problem. Never pushes or commits; removes only
# the temporary export containers it created.
set -euo pipefail

ID='' DRY=0
while [ $# -gt 0 ]; do
  case "$1" in
    --id) ID=$2; shift 2 ;;
    --dry-run) DRY=1; shift ;;
    -h|--help) sed -n '2,17p' "$0"; exit 0 ;;
    *) echo "Unknown argument: $1" >&2; exit 2 ;;
  esac
done

fail() { echo "REBUILD: $*" >&2; exit 2; }
[[ $ID =~ ^[0-9]{8}[a-z0-9]*$ ]] || fail '--id YYYYMMDD[suffix] required'

ROOT=$(git rev-parse --show-toplevel 2>/dev/null) || fail 'run inside the repository'
cd "$ROOT"
MANIFEST=integration/e1_gate/AMD64_R1_MANIFEST.json
OUT=integration/linux_gpu_runs/physics-rebuild-$ID
TAG=gnss-phase1-camera:$ID
PLUGIN_COMMIT=$(sed -nE 's/^ARG PLUGIN_COMMIT=([0-9a-f]{40})$/\1/p' integration/linux_gpu/Camera.Dockerfile)
manifest() { python3 -c 'import json,sys; m=json.load(open(sys.argv[1])); print(m["images"][sys.argv[2]])' "$MANIFEST" "$1"; }

# ---------------------------------------------------------------- preflight
[ "$(uname -s)" = Linux ] || fail 'Linux host required'
[ "$(uname -m)" = x86_64 ] || fail 'amd64 (x86_64) host required'
[ -z "$(git status --porcelain --untracked-files=normal)" ] || fail 'working tree not clean; commit first'
[[ $PLUGIN_COMMIT =~ ^[0-9a-f]{40}$ ]] || fail 'Camera.Dockerfile PLUGIN_COMMIT not found'
command -v docker >/dev/null || fail 'docker CLI not found'
docker info >/dev/null 2>&1 || fail 'docker daemon not reachable'
OLD_PHYSICS=$(manifest physics) || fail 'manifest unreadable'
FCU_IMAGE=$(manifest fcu) || fail 'manifest unreadable'
TRANSPORT_IMAGE=$(manifest transport) || fail 'manifest unreadable'
docker image inspect "$FCU_IMAGE" >/dev/null 2>&1 || fail "manifest FCU image missing: $FCU_IMAGE"
docker image inspect "$TRANSPORT_IMAGE" >/dev/null 2>&1 || fail "manifest transport image missing: $TRANSPORT_IMAGE"
[ ! -e "$OUT" ] || fail "$OUT exists; choose a new --id"
! docker image inspect "$TAG" >/dev/null 2>&1 || fail "image tag exists: $TAG; choose a new --id"
for box in fcu transport; do
  ! docker container inspect "gnss-p1-export-$box-$ID" >/dev/null 2>&1 || fail "container exists: gnss-p1-export-$box-$ID"
done
python3 -B -m unittest discover -s integration/e1_gate -p 'test_*.py' >/dev/null 2>&1 \
  || fail 'offline gate tests failed; run them verbosely'
echo "preflight OK: old physics $OLD_PHYSICS fcu $FCU_IMAGE transport $TRANSPORT_IMAGE plugin $PLUGIN_COMMIT"
[ "$DRY" = 1 ] && { echo 'DRY RUN: nothing built'; exit 0; }

# ---------------------------------------------------------------- build
mkdir -p "$OUT"
python3 -B integration/linux_gpu/prepare_context.py --kind camera --output "$OUT/ctx-camera" >/dev/null \
  || fail 'build context preparation failed'
DOCKER_BUILDKIT=1 docker build --platform linux/amd64 --progress=plain -t "$TAG" "$OUT/ctx-camera" 2>&1 \
  | tee "$OUT/camera-build.log" || fail "image build failed; see $OUT/camera-build.log"
PHYSICS_IMAGE=$(docker image inspect --format '{{.Id}}' "$TAG") || fail "built image not found: $TAG"
# The pinned plugin carries the reset fix exactly once (PostUpdate has the same line upstream).
CHECK=$(docker run --rm --network none --entrypoint sh "$PHYSICS_IMAGE" -c \
  'cat /opt/phase1/plugin-commit.txt; grep -c "lastControllerUpdateTime = _info.simTime;" /opt/ardupilot_gazebo/src/ArduPilotPlugin.cc') \
  || fail 'image check failed'
[ "$CHECK" = "$PLUGIN_COMMIT"$'\n'2 ] || fail "image does not carry the pinned plugin with the reset fix: $CHECK"

# ---------------------------------------------------------------- export (no container is started)
boxes=()
remove_boxes() { if [ ${#boxes[@]} -gt 0 ]; then docker rm "${boxes[@]}" >/dev/null 2>&1 || true; boxes=(); fi; }
trap remove_boxes EXIT  # also on failure or Ctrl+C: only the containers created here
fcu_box=$(docker create --network none --name "gnss-p1-export-fcu-$ID" "$FCU_IMAGE") || fail 'docker create failed'
boxes+=("$fcu_box")
transport_box=$(docker create --network none --name "gnss-p1-export-transport-$ID" "$TRANSPORT_IMAGE") \
  || fail 'docker create failed'
boxes+=("$transport_box")
exported=0
docker cp "$fcu_box:/opt/phase1" "$OUT/firmware" && docker cp "$transport_box:/opt/phase1" "$OUT/mavros" \
  && docker cp "$transport_box:/tmp/patch_install" "$OUT/patch_install" && exported=1
remove_boxes
[ "$exported" = 1 ] || fail 'export of FCU or MAVROS build records failed'

python3 -B integration/runtime_candidate.py --firmware-dir "$OUT/firmware" --mavros-record-dir "$OUT/mavros" \
  --overlay-dir "$OUT/patch_install" --architecture amd64 --physics-image "$PHYSICS_IMAGE" \
  --fcu-image "$FCU_IMAGE" --transport-image "$TRANSPORT_IMAGE" --output "$OUT/candidate.json" >/dev/null \
  || fail 'runtime candidate rejected the exported records'
python3 -B integration/e1_gate/update_fcu_manifest.py --kind physics --candidate "$OUT/candidate.json" >/dev/null \
  || fail 'manifest update refused'

echo "physics image $PHYSICS_IMAGE"
echo "candidate     $OUT/candidate.json"
