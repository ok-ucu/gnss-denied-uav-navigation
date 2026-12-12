#!/usr/bin/env bash
# REPLAY (demonstration only) of a CLOSED simulated flight, for screen recording.
#
#   bash integration/replay_flight.sh <run-id> [loops]      # e.g. 20261212-f1route4 2
#
# Two containers from the flight's own physics image, with no network of their own:
#   gnss-replay-<run>      paused Gazebo server on the run's own world.sdf, rendering exactly as
#                          the flights do (NVIDIA EGL, phase1.gpu.nvidia.yaml), + the same ground
#                          texture; replay_flight.py moves the drone along the recorded GT poses.
#   gnss-replay-gui-<run>  the Gazebo window, sharing the server's network namespace only, on the
#                          desktop GPU (VIEWER_GL=intel default | software | nvidia).
# The server must not use Mesa EGL: headless Mesa segfaulted in driCreateNewScreen (first three
# replay attempts of 20261212-f1route4), with or without the NVIDIA node visible.
# The run directory is mounted read-only; nothing of the flight, its FCU, VIO or evidence is
# touched. The replay is NOT evidence: label any recording "replay of recorded flight <run-id>".
set -euo pipefail
RUN=${1:?usage: replay_flight.sh <run-id> [loops]}
LOOPS=${2:-1}
[[ $RUN =~ ^[0-9]{8}-[a-z0-9]+$ ]] || { echo "bad run id: $RUN" >&2; exit 2; }
[[ $LOOPS =~ ^[1-9]$ ]] || { echo "loops must be 1..9" >&2; exit 2; }
: "${DISPLAY:?no DISPLAY: run from the desktop session}"
ROOT=$(cd "$(dirname "$0")" && pwd)
RUNDIR=$ROOT/phase1_runs/$RUN
for f in compose.env models/world.sdf artifacts/flight_plan.json evidence/flight-source/poses.jsonl; do
  [[ -f $RUNDIR/$f ]] || { echo "missing $RUNDIR/$f (closed flight run required)" >&2; exit 1; }
done
EGL_VENDOR=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
[[ -f $EGL_VENDOR ]] || { echo "missing $EGL_VENDOR (NVIDIA EGL, as for the flights)" >&2; exit 1; }
IMAGE=$(grep '^P1_PHYSICS_IMAGE=' "$RUNDIR/compose.env" | cut -d= -f2)
PROFILE=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["profile"])' "$RUNDIR/artifacts/flight_plan.json")
FIXTURE=$(cd "$ROOT" && python3 -B -c 'import sys; from run_simulated_flight import FIXTURES; print(FIXTURES[sys.argv[1]])' "$PROFILE")
GL=${VIEWER_GL:-intel}
case $GL in
  intel)    GUI_GPU=(--device /dev/dri -e LIBGL_ALWAYS_SOFTWARE=0) ;;
  software) GUI_GPU=(-e LIBGL_ALWAYS_SOFTWARE=1) ;;
  nvidia)   GUI_GPU=(--gpus all -e LIBGL_ALWAYS_SOFTWARE=0 -e NVIDIA_DRIVER_CAPABILITIES=graphics,utility,compute
                     -e __GLX_VENDOR_LIBRARY_NAME=nvidia) ;;
  *) echo "VIEWER_GL must be intel, software or nvidia" >&2; exit 2 ;;
esac
SERVER=gnss-replay-$RUN
GUI=gnss-replay-gui-$RUN
GZ_ENV=(-e GZ_PARTITION="replay-$RUN" -e GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ardupilot_gazebo/build
        -e GZ_SIM_RESOURCE_PATH=/run/integration/models:/opt/ardupilot_gazebo/models:/opt/ardupilot_gazebo/worlds)
MOUNTS=(-v "$ROOT":/opt/integration:ro -v "$RUNDIR":/run/integration:ro)
# The ground texture file must be readable by the window too (its material names the file path).
FIXDIR=$(mktemp -d /tmp/gnss-replay-fixture.XXXXXX)
ROS='source /opt/ros/jazzy/setup.bash 2>/dev/null;'
cleanup() {
  docker exec "$SERVER" sh -c 'rm -rf /tmp/replay-fixture/*' >/dev/null 2>&1 || true
  docker rm -f "$GUI" "$SERVER" >/dev/null 2>&1 || true
  rmdir "$FIXDIR" 2>/dev/null || true
  xhost -local: >/dev/null 2>&1 || true
}
trap cleanup EXIT
docker rm -f "$GUI" "$SERVER" >/dev/null 2>&1 || true   # leftovers of an interrupted replay
echo "REPLAY of $RUN ($PROFILE, fixture: $FIXTURE) on $IMAGE"
docker run -d --name "$SERVER" --network none --gpus all \
  -e LIBGL_ALWAYS_SOFTWARE=0 -e NVIDIA_DRIVER_CAPABILITIES=graphics,utility,compute \
  -e __EGL_VENDOR_LIBRARY_FILENAMES="$EGL_VENDOR" -v "$EGL_VENDOR":"$EGL_VENDOR":ro \
  "${GZ_ENV[@]}" "${MOUNTS[@]}" -v "$FIXDIR":/tmp/replay-fixture --entrypoint bash "$IMAGE" \
  -lc "$ROS gz sim -s --headless-rendering -v 1 /run/integration/models/world.sdf > /tmp/replay-server.log 2>&1" >/dev/null
started=
for _ in $(seq 1 40); do
  docker exec "$SERVER" bash -lc "$ROS gz service -l 2>/dev/null" 2>/dev/null | grep -q /world/iris_runway/create && { started=1; break; }
  docker container inspect -f '{{.State.Running}}' "$SERVER" 2>/dev/null | grep -qx true || break
  sleep 1
done
if [[ -z $started ]]; then
  echo "replay world did not start:" >&2
  docker logs "$SERVER" 2>&1 | tail -5 >&2
  docker exec "$SERVER" tail -20 /tmp/replay-server.log >&2 2>/dev/null || true
  exit 1
fi
docker exec "$SERVER" bash -lc "$ROS python3 -B /opt/integration/vio_ground_fixture.py create --directory /tmp/replay-fixture $FIXTURE --pattern noise > /tmp/replay-fixture.log 2>&1" \
  || echo "ground texture not added (docker exec $SERVER cat /tmp/replay-fixture.log)"
xhost +local: >/dev/null
docker run -d --name "$GUI" --network "container:$SERVER" "${GUI_GPU[@]}" \
  -e DISPLAY="$DISPLAY" -e QT_X11_NO_MITSHM=1 -e QT_QPA_PLATFORM=xcb -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
  "${MOUNTS[@]}" -v "$FIXDIR":/tmp/replay-fixture:ro "${GZ_ENV[@]}" --entrypoint bash "$IMAGE" -lc "$ROS gz sim -g -v 1" >/dev/null
echo "The Gazebo window is opening: start the screen recording (Print -> Screen recording). Drone moves in ~15 s."
sleep 15
# The replay drives the window camera itself (chase at REPLAY_CAMERA x,y,z metres from the drone;
# "off" leaves the camera free). Do not press Follow in the window: it fights the chase camera.
CAMERA=${REPLAY_CAMERA:--2.5,-2.5,1.2}
[[ $CAMERA == off || $CAMERA =~ ^-?[0-9.]+,-?[0-9.]+,-?[0-9.]+$ ]] || { echo "REPLAY_CAMERA must be x,y,z or off" >&2; exit 2; }
docker exec "$SERVER" bash -lc "$ROS python3 -B /opt/integration/replay_flight.py --run /run/integration --loops $LOOPS --camera=$CAMERA"
echo "replay finished; press Enter to close the window"
read -r _
