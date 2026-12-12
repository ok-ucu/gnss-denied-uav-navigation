#!/usr/bin/env bash
# DEMO VIEWER ONLY. Opens a Gazebo GUI window onto a RUNNING simulated flight so the
# operator can watch and screen-record it. Read-only by intent: it starts no simulator,
# sends no MAVLink and is not part of any gate or admission. A viewer run is NOT evidence.
#
#   bash integration/watch_flight.sh <run-id>        # e.g. 20261212-f1route1
#
# Start it in a second terminal right after run_simulated_flight.py --execute-simulation-flight.
# It waits for that run's physics container, then joins ITS network namespace (no new network,
# no published ports) and starts `gz sim -g` with the run's GZ_PARTITION, using the same image.
# Do NOT press pause/step/reset in the window: the GUI can control the world.
set -euo pipefail
RUN=${1:?usage: watch_flight.sh <run-id>}
[[ $RUN =~ ^[0-9]{8}-[a-z0-9]+$ ]] || { echo "bad run id: $RUN" >&2; exit 2; }
ROOT=$(cd "$(dirname "$0")" && pwd)
PHYSICS=gnss-p1-physics-$RUN
VIEWER=gnss-p1-viewer-$RUN
RUNDIR=$ROOT/phase1_runs/$RUN
: "${DISPLAY:?no DISPLAY: run from the desktop session}"

echo "waiting for $PHYSICS ..."
for _ in $(seq 1 180); do
  docker container inspect -f '{{.State.Running}}' "$PHYSICS" 2>/dev/null | grep -qx true && break
  sleep 1
done
docker container inspect -f '{{.State.Running}}' "$PHYSICS" 2>/dev/null | grep -qx true \
  || { echo "$PHYSICS is not running" >&2; exit 1; }
IMAGE=$(docker container inspect -f '{{.Image}}' "$PHYSICS")
# The GUI is an X11 client of THIS desktop only; revoked again on exit.
xhost +local: >/dev/null
trap 'xhost -local: >/dev/null 2>&1 || true' EXIT
echo "viewer $VIEWER on image $IMAGE (close the window or Ctrl+C to stop)"
docker run --rm --name "$VIEWER" \
  --network "container:$PHYSICS" \
  --gpus all \
  -e DISPLAY="$DISPLAY" -e QT_X11_NO_MITSHM=1 \
  -e GZ_PARTITION="gnss-p1-integrated-$RUN" \
  -e GZ_SIM_RESOURCE_PATH=/run/integration/models:/opt/ardupilot_gazebo/models:/opt/ardupilot_gazebo/worlds \
  -e LIBGL_ALWAYS_SOFTWARE=0 -e NVIDIA_DRIVER_CAPABILITIES=graphics,utility,compute \
  -e __GLX_VENDOR_LIBRARY_NAME=nvidia \
  -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
  -v "$RUNDIR":/run/integration:ro \
  --entrypoint bash "$IMAGE" -lc 'source /opt/ros/jazzy/setup.bash 2>/dev/null; exec gz sim -g -v 2'
