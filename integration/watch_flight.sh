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
#
#   bash integration/watch_flight.sh --check <image>   # window test only, no simulation needed
#
# GPU: the window must render on the GPU that drives the desktop. On hybrid laptops (Intel + NVIDIA,
# Wayland/XWayland) that is the Intel GPU: VIEWER_GL=intel (default, Mesa via /dev/dri).
# VIEWER_GL=software (Mesa llvmpipe, uses CPU) or VIEWER_GL=nvidia (desktop on NVIDIA) if needed.
# 20261212-f1route1: forcing NVIDIA GLX on the Intel/Wayland desktop failed (wrong server or screen).
#
# Load: VIEWER_MODE=lite (default) is a gz-gui window fed by the scene service and the existing
# dynamic_pose topic (linux_gpu/flight_viewer.config). VIEWER_MODE=full is `gz sim -g`: it pulls the
# full world state every step from the CPU-capped physics container and in 20261212-f1route3 slowed
# the simulation until the VIO watchdog landed the drone. Do not use full during a flight.
# The viewer container itself is limited to 2 CPUs at low priority so it cannot starve the stack.
set -euo pipefail
: "${DISPLAY:?no DISPLAY: run from the desktop session}"
GL=${VIEWER_GL:-intel}
case $GL in
  intel)    GPU_ARGS=(--device /dev/dri -e LIBGL_ALWAYS_SOFTWARE=0) ;;
  software) GPU_ARGS=(-e LIBGL_ALWAYS_SOFTWARE=1) ;;
  nvidia)   GPU_ARGS=(--gpus all -e LIBGL_ALWAYS_SOFTWARE=0 -e NVIDIA_DRIVER_CAPABILITIES=graphics,utility,compute
                      -e __GLX_VENDOR_LIBRARY_NAME=nvidia) ;;
  *) echo "VIEWER_GL must be intel, software or nvidia" >&2; exit 2 ;;
esac
X_ARGS=(-e DISPLAY="$DISPLAY" -e QT_X11_NO_MITSHM=1 -e QT_QPA_PLATFORM=xcb -v /tmp/.X11-unix:/tmp/.X11-unix:ro)
ROOT=$(cd "$(dirname "$0")" && pwd)
MODE=${VIEWER_MODE:-lite}
case $MODE in
  lite) GZ_CMD='exec nice -n 10 gz gui -v 2 -c /opt/integration/linux_gpu/flight_viewer.config' ;;
  full) GZ_CMD='exec nice -n 10 gz sim -g -v 2' ;;
  *) echo "VIEWER_MODE must be lite or full" >&2; exit 2 ;;
esac
LIMIT_ARGS=(--cpus 2 -v "$ROOT":/opt/integration:ro)
if [[ ${1:-} == --check ]]; then
  IMAGE=${2:?usage: watch_flight.sh --check <image>}
  xhost +local: >/dev/null; trap 'xhost -local: >/dev/null 2>&1 || true' EXIT
  echo "window test ($GL, $MODE): an empty Gazebo window should open for 25 s"
  timeout 25 docker run --rm --network none "${GPU_ARGS[@]}" "${X_ARGS[@]}" "${LIMIT_ARGS[@]}" -e GZ_PARTITION=viewer-check-$$ \
    --entrypoint bash "$IMAGE" -lc "source /opt/ros/jazzy/setup.bash 2>/dev/null; $GZ_CMD" || true
  exit 0
fi
RUN=${1:?usage: watch_flight.sh <run-id>}
[[ $RUN =~ ^[0-9]{8}-[a-z0-9]+$ ]] || { echo "bad run id: $RUN" >&2; exit 2; }
PHYSICS=gnss-p1-physics-$RUN
VIEWER=gnss-p1-viewer-$RUN
RUNDIR=$ROOT/phase1_runs/$RUN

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
echo "viewer $VIEWER ($GL, $MODE) on image $IMAGE (close the window or Ctrl+C to stop)"
docker run --rm --name "$VIEWER" \
  --network "container:$PHYSICS" \
  "${GPU_ARGS[@]}" "${X_ARGS[@]}" "${LIMIT_ARGS[@]}" \
  -e GZ_PARTITION="gnss-p1-integrated-$RUN" \
  -e GZ_SIM_RESOURCE_PATH=/run/integration/models:/opt/ardupilot_gazebo/models:/opt/ardupilot_gazebo/worlds \
  -v "$RUNDIR":/run/integration:ro \
  --entrypoint bash "$IMAGE" -lc "source /opt/ros/jazzy/setup.bash 2>/dev/null; $GZ_CMD"
