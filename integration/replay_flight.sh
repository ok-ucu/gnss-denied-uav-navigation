#!/usr/bin/env bash
# REPLAY (demonstration only) of a CLOSED simulated flight, for screen recording.
#
#   bash integration/replay_flight.sh <run-id> [loops]      # e.g. 20261212-f1route4 2
#
# Starts ONE separate container from the flight's own physics image, with no network: a paused
# Gazebo world from the run's own world.sdf, the same ground texture, and the Gazebo window.
# replay_flight.py then moves the drone along the ground-truth poses recorded during the flight
# (evidence/flight-source/poses.jsonl) in real time. The run directory is mounted read-only;
# nothing of the flight, its FCU, VIO or evidence is touched. The replay is NOT evidence: label
# any recording "replay of recorded flight <run-id>".
# GPU as watch_flight.sh: VIEWER_GL=intel (default) | software | nvidia.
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
IMAGE=$(grep '^P1_PHYSICS_IMAGE=' "$RUNDIR/compose.env" | cut -d= -f2)
PROFILE=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["profile"])' "$RUNDIR/artifacts/flight_plan.json")
FIXTURE=$(cd "$ROOT" && python3 -B -c 'import sys; from run_simulated_flight import FIXTURES; print(FIXTURES[sys.argv[1]])' "$PROFILE")
GL=${VIEWER_GL:-intel}
case $GL in
  intel)    # Only the Intel nodes: Mesa EGL in the replay server segfaulted in driCreateNewScreen when it
            # also saw the NVIDIA node (no Mesa driver for it), even with software rendering requested.
            GPU_ARGS=(-e LIBGL_ALWAYS_SOFTWARE=0)
            for n in /sys/class/drm/card[0-9]* /sys/class/drm/renderD*; do
              [[ $(basename "$n") == *-* ]] && continue
              [[ $(cat "$n/device/vendor" 2>/dev/null) == 0x8086 ]] && GPU_ARGS+=(--device "/dev/dri/$(basename "$n")")
            done
            (( ${#GPU_ARGS[@]} > 2 )) || { echo "no Intel GPU node found: use VIEWER_GL=software" >&2; exit 2; } ;;
  software) GPU_ARGS=(-e LIBGL_ALWAYS_SOFTWARE=1) ;;
  nvidia)   GPU_ARGS=(--gpus all -e LIBGL_ALWAYS_SOFTWARE=0 -e NVIDIA_DRIVER_CAPABILITIES=graphics,utility,compute
                      -e __GLX_VENDOR_LIBRARY_NAME=nvidia) ;;
  *) echo "VIEWER_GL must be intel, software or nvidia" >&2; exit 2 ;;
esac
xhost +local: >/dev/null
trap 'xhost -local: >/dev/null 2>&1 || true' EXIT
echo "REPLAY of $RUN ($PROFILE, fixture: $FIXTURE) on $IMAGE"
echo "The Gazebo window opens in ~20 s; the drone starts moving ~15 s later. Start the screen recording then."
docker run --rm --name "gnss-replay-$RUN" --network none \
  "${GPU_ARGS[@]}" \
  -e DISPLAY="$DISPLAY" -e QT_X11_NO_MITSHM=1 -e QT_QPA_PLATFORM=xcb -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
  -e GZ_PARTITION="replay-$RUN" \
  -e GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ardupilot_gazebo/build \
  -e GZ_SIM_RESOURCE_PATH=/run/integration/models:/opt/ardupilot_gazebo/models:/opt/ardupilot_gazebo/worlds \
  -e FIXTURE="$FIXTURE" -e LOOPS="$LOOPS" \
  -v "$ROOT":/opt/integration:ro -v "$RUNDIR":/run/integration:ro \
  --entrypoint bash "$IMAGE" -lc '
    source /opt/ros/jazzy/setup.bash 2>/dev/null
    # The paused replay server never renders a camera frame, but loading the camera sensor still
    # starts Ogre. Headless EGL picked the NVIDIA device node without a Mesa driver and segfaulted
    # (first replay of 20261212-f1route4), so the server uses Mesa software rendering; the window
    # keeps VIEWER_GL.
    LIBGL_ALWAYS_SOFTWARE=1 gz sim -s --headless-rendering -v 1 /run/integration/models/world.sdf > /tmp/replay-server.log 2>&1 &
    for i in $(seq 1 30); do gz service -l 2>/dev/null | grep -q /world/iris_runway/create && break; sleep 1; done
    gz service -l 2>/dev/null | grep -q /world/iris_runway/create || { echo "replay world did not start:"; tail -20 /tmp/replay-server.log; exit 1; }
    python3 -B /opt/integration/vio_ground_fixture.py create --directory /tmp/replay-fixture $FIXTURE --pattern noise > /tmp/replay-fixture.log 2>&1 \
      || echo "ground texture not added (see /tmp/replay-fixture.log)"
    gz sim -g -v 1 > /tmp/replay-gui.log 2>&1 &
    sleep 12
    gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 2000 --req "data: \"iris_with_gimbal\"" >/dev/null 2>&1 || true
    gz service -s /gui/follow/offset --reqtype gz.msgs.Vector3d --reptype gz.msgs.Boolean --timeout 2000 --req "x: -7, y: -7, z: 5" >/dev/null 2>&1 || true
    python3 -B /opt/integration/replay_flight.py --run /run/integration --loops "$LOOPS"
    echo "replay finished: close the Gazebo window (or Ctrl+C)"
    wait'
