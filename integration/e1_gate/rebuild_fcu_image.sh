#!/usr/bin/env bash
# Rebuild the AMD64-R1 FCU (SITL) image with the DataFlash log patches
# (linux_gpu/SITL_LOG_DRAIN_ON_EXIT.patch, linux_gpu/SITL_STARTUP_FMT_NO_DROP.patch),
# export its build records, create a runtime candidate and point
# AMD64_R1_MANIFEST.json at the new FCU image and firmware.
#
# Usage (Linux amd64 NVIDIA host, repository root, clean committed tree):
#   bash integration/e1_gate/rebuild_fcu_image.sh --id 20261210a [--jobs 8] [--dry-run]
#     [--base-candidate integration/linux_gpu_runs/<current candidate>.json]
#
# Physics, transport and the MAVROS overlay stay as in the manifest; only the FCU
# changes. The physics and transport images must exist locally. The MAVROS build
# records (/opt/phase1) and the overlay (/tmp/patch_install) are exported from the
# manifest transport image; with --base-candidate they are reused from that
# reviewed candidate instead (runtime_candidate.py re-verifies them either way).
# Afterwards: review `git diff integration/e1_gate/AMD64_R1_MANIFEST.json`, commit it,
# then run run_e1_e2_series.sh with the printed --runtime-candidate.
# Exit: 0 done, 2 preflight or build problem. Never pushes or commits; removes only
# the temporary export container it created.
set -euo pipefail

ID='' BASE='' JOBS=$(( $(nproc 2>/dev/null || echo 2) > 32 ? 32 : $(nproc 2>/dev/null || echo 2) )) DRY=0
while [ $# -gt 0 ]; do
  case "$1" in
    --id) ID=$2; shift 2 ;;
    --base-candidate) BASE=$2; shift 2 ;;
    --jobs) JOBS=$2; shift 2 ;;
    --dry-run) DRY=1; shift ;;
    -h|--help) sed -n '2,19p' "$0"; exit 0 ;;
    *) echo "Unknown argument: $1" >&2; exit 2 ;;
  esac
done

fail() { echo "REBUILD: $*" >&2; exit 2; }
[[ $ID =~ ^[0-9]{8}[a-z0-9]*$ ]] || fail '--id YYYYMMDD[suffix] required'
[[ $JOBS =~ ^[0-9]+$ ]] && [ "$JOBS" -ge 1 ] && [ "$JOBS" -le 32 ] || fail '--jobs must be 1..32'
if [ -n "$BASE" ]; then
  [ -f "$BASE" ] || fail "--base-candidate not found: $BASE"
  BASE=$(cd "$(dirname "$BASE")" && pwd)/$(basename "$BASE")
fi

ROOT=$(git rev-parse --show-toplevel 2>/dev/null) || fail 'run inside the repository'
cd "$ROOT"
MANIFEST=integration/e1_gate/AMD64_R1_MANIFEST.json
OUT=integration/linux_gpu_runs/fcu-rebuild-$ID
TAG=gnss-p1-fcu-amd64:$ID
manifest() { python3 -c 'import json,sys; m=json.load(open(sys.argv[1])); print(m["images"][sys.argv[2]])' "$MANIFEST" "$1"; }

# ---------------------------------------------------------------- preflight
[ "$(uname -s)" = Linux ] || fail 'Linux host required'
[ "$(uname -m)" = x86_64 ] || fail 'amd64 (x86_64) host required'
[ -z "$(git status --porcelain --untracked-files=normal)" ] || fail 'working tree not clean; commit first'
command -v docker >/dev/null || fail 'docker CLI not found'
docker info >/dev/null 2>&1 || fail 'docker daemon not reachable'
PHYSICS_IMAGE=$(manifest physics) || fail 'manifest unreadable'
TRANSPORT_IMAGE=$(manifest transport) || fail 'manifest unreadable'
docker image inspect "$PHYSICS_IMAGE" >/dev/null 2>&1 || fail "manifest physics image missing: $PHYSICS_IMAGE"
docker image inspect "$TRANSPORT_IMAGE" >/dev/null 2>&1 || fail "manifest transport image missing: $TRANSPORT_IMAGE"
MAVROS_DIR="$OUT/mavros" OVERLAY_DIR="$OUT/patch_install"
if [ -n "$BASE" ]; then
# The base candidate must describe the reviewed physics/transport/overlay; its MAVROS
# record and overlay directories are reused unchanged (runtime_candidate.py re-verifies them).
BASE_DIRS=$(python3 -B - "$BASE" "$MANIFEST" <<'BASEPY'
import json, sys
from pathlib import Path
base, manifest = Path(sys.argv[1]), json.load(open(sys.argv[2]))
data = json.loads(base.read_text())
for kind in ('physics', 'transport'):
    if data['images'][kind] != manifest['images'][kind]:
        sys.exit('base candidate %s image differs from the manifest' % kind)
if data['overlay_sha256'] != manifest['overlay']['binary_sha256']:
    sys.exit('base candidate overlay differs from the manifest')
for key in ('mavros_record_dir', 'overlay_dir'):
    print((base.parent / data[key]).resolve())
BASEPY
) || fail 'base candidate does not match the manifest'
{ read -r MAVROS_DIR; read -r OVERLAY_DIR; } <<< "$BASE_DIRS"
[ -d "$MAVROS_DIR" ] && [ -d "$OVERLAY_DIR" ] || fail 'base candidate record directories missing'
fi
[ ! -e "$OUT" ] || fail "$OUT exists; choose a new --id"
! docker image inspect "$TAG" >/dev/null 2>&1 || fail "image tag exists: $TAG; choose a new --id"
for box in fcu transport; do
  ! docker container inspect "gnss-p1-export-$box-$ID" >/dev/null 2>&1 || fail "container exists: gnss-p1-export-$box-$ID"
done
python3 -B -m unittest discover -s integration/e1_gate -p 'test_*.py' >/dev/null 2>&1 \
  || fail 'offline gate tests failed; run them verbosely'
echo "preflight OK: physics $PHYSICS_IMAGE transport $TRANSPORT_IMAGE MAVROS/overlay ${BASE:-from the transport image} jobs $JOBS"
[ "$DRY" = 1 ] && { echo 'DRY RUN: nothing built'; exit 0; }

# ---------------------------------------------------------------- build
mkdir -p "$OUT"
docker pull ubuntu:22.04 >/dev/null || fail 'cannot pull ubuntu:22.04'
DIGESTS=$(docker image inspect --format '{{range .RepoDigests}}{{println .}}{{end}}' ubuntu:22.04)
UBUNTU_BASE=$(sed -nE 's#^(docker\.io/(library/)?)?(ubuntu@sha256:[0-9a-f]{64})$#\3#p' <<< "$DIGESTS" | head -n1)
[[ $UBUNTU_BASE =~ ^ubuntu@sha256:[0-9a-f]{64}$ ]] || fail 'cannot resolve the ubuntu:22.04 digest'
python3 -B integration/linux_gpu/prepare_context.py --kind sitl --output "$OUT/ctx-sitl" >/dev/null \
  || fail 'build context preparation failed'
docker build --platform linux/amd64 --build-arg UBUNTU_BASE="$UBUNTU_BASE" --build-arg BUILD_JOBS="$JOBS" \
  -t "$TAG" "$OUT/ctx-sitl" 2>&1 | tee "$OUT/sitl-build.log" || fail "image build failed; see $OUT/sitl-build.log"
FCU_IMAGE=$(docker image inspect --format '{{.Id}}' "$TAG") || fail "built image not found: $TAG"

# ---------------------------------------------------------------- export (no container is started)
boxes=()
remove_boxes() { if [ ${#boxes[@]} -gt 0 ]; then docker rm "${boxes[@]}" >/dev/null 2>&1 || true; boxes=(); fi; }
trap remove_boxes EXIT  # also on failure or Ctrl+C: only the containers created here
fcu_box=$(docker create --network none --name "gnss-p1-export-fcu-$ID" "$FCU_IMAGE") || fail 'docker create failed'
boxes+=("$fcu_box")
exported=0
docker cp "$fcu_box:/opt/phase1" "$OUT/firmware" && exported=1
if [ -z "$BASE" ] && [ "$exported" = 1 ]; then
  exported=0
  transport_box=$(docker create --network none --name "gnss-p1-export-transport-$ID" "$TRANSPORT_IMAGE") \
    || fail 'docker create failed'
  boxes+=("$transport_box")
  docker cp "$transport_box:/opt/phase1" "$MAVROS_DIR" && docker cp "$transport_box:/tmp/patch_install" "$OVERLAY_DIR" \
    && exported=1
fi
remove_boxes
[ "$exported" = 1 ] || fail 'export of FCU or MAVROS build records failed'

python3 -B integration/runtime_candidate.py --firmware-dir "$OUT/firmware" --mavros-record-dir "$MAVROS_DIR" \
  --overlay-dir "$OVERLAY_DIR" --architecture amd64 --physics-image "$PHYSICS_IMAGE" \
  --fcu-image "$FCU_IMAGE" --transport-image "$TRANSPORT_IMAGE" --output "$OUT/candidate.json" >/dev/null \
  || fail 'runtime candidate rejected the exported records'
python3 -B integration/e1_gate/update_fcu_manifest.py --candidate "$OUT/candidate.json" >/dev/null \
  || fail 'manifest update refused'

echo "FCU image   $FCU_IMAGE"
echo "firmware    $(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["firmware_sha256"])' "$OUT/candidate.json")"
echo "candidate   $OUT/candidate.json"
echo "manifest    $(sha256sum "$MANIFEST" | cut -d' ' -f1)  $MANIFEST (modified, review and commit)"
echo "next        bash integration/e1_gate/run_e1_e2_series.sh --date $(date +%Y%m%d) --runtime-candidate $OUT/candidate.json --dry-run"
