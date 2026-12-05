#!/bin/bash
set -eu
out=$(cd "$(dirname "$0")" && pwd)
image=sha256:1653eb3241db282628fab9a528328aede57d556c0f16bdaa3e0d7ef3c49faed9
name=legacy-passive-20261204-continuity
vendor=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
{
  date -Ins
  docker image inspect --format '{{.Id}} {{.Architecture}} {{json .RepoTags}}' gnss-phase1-camera:linux-gpu gnss-phase1-sitl:linux-gpu gnss-mavros-isolated:jazzy-2.16.0 || true
  nvidia-smi --query-gpu=name,driver_version,memory.used,memory.total --format=csv
} > "$out/host-runtime.log" 2>&1
set -x
id=$(docker create --name "$name" --network none --init --gpus all --memory 2g --cpus 3 \
  --env NVIDIA_DRIVER_CAPABILITIES=graphics,utility,compute \
  --env "__EGL_VENDOR_LIBRARY_FILENAMES=$vendor" --env LIBGL_ALWAYS_SOFTWARE=0 \
  --env QT_QPA_PLATFORM=offscreen --env GZ_PARTITION=legacy-passive-20261204 \
  --env ROS_DOMAIN_ID=143 --mount "type=bind,src=$out,dst=/evidence" \
  --mount "type=bind,src=$vendor,dst=$vendor,readonly" \
  --entrypoint /usr/bin/timeout "$image" -k 12 65 /bin/bash /evidence/passive.sh)
printf '%s\n' "$id" > "$out/container-id.txt"
rc=0
docker start -a "$id" || rc=$?
docker inspect --format 'id={{.Id}} image={{.Image}} state={{json .State}} network={{.HostConfig.NetworkMode}} ports={{json .HostConfig.PortBindings}}' "$id" > "$out/container-status.log"
exit "$rc"
