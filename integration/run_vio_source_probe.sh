#!/usr/bin/env bash
# Run INSIDE the existing Linux GPU Gazebo container. Source-only; no FCU writes.
# Usage: bash /opt/integration/run_vio_source_probe.sh RUN_ID /opt/integration/linux_gpu_runs/VIO_EXPORT
set -euo pipefail
if [[ "${1:-}" == --witness-only ]]; then
  # Branch before ALL legacy Linux/ROS/VIO checks, traps, fixture and ON-phase.
  # This admission entrypoint cannot connect while native recovery is BLOCKED.
  shift
  witness_here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
  exec python3 -B "$witness_here/heartbeat_witness.py" "$@"
fi
[[ "$(uname -s)" == Linux ]] || { echo 'Linux GPU runtime required; no Mac simulation'; exit 2; }
[[ $# == 2 && "$1" =~ ^[a-zA-Z0-9][a-zA-Z0-9_-]{0,63}$ ]] || { echo 'Require RUN_ID and pinned VIO directory'; exit 2; }
[[ "${ROS_DOMAIN_ID:-}" =~ ^[0-9]+$ && "${ROS_DOMAIN_ID}" -gt 0 && "${ROS_DOMAIN_ID}" -le 232 ]] || { echo 'Require dedicated nonzero ROS_DOMAIN_ID'; exit 2; }
[[ -n "${GZ_PARTITION:-}" ]] || { echo 'Require existing Gazebo GZ_PARTITION'; exit 2; }
[[ "${GNSS_EXPECTED_SYSTEM:-}" =~ ^[0-9]+$ && "${GNSS_EXPECTED_COMPONENT:-}" =~ ^[0-9]+$ ]] || { echo 'Require explicit FCU system/component IDs'; exit 2; }
# Source capture seconds; 60 is the reviewed default. 300 keeps the witness and
# 1 kHz windows inside the 2 GB physics container.
duration="${PROBE_DURATION_S:-60}"
[[ "$duration" =~ ^[0-9]+$ && "$duration" -ge 60 && "$duration" -le 300 ]] || { echo 'PROBE_DURATION_S must be 60..300 s'; exit 2; }
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
vio="$2"
run="/tmp/gnss-vio-source-$1"
mkdir "$run"
# Jazzy setup hooks can read optional variables before defining them.
set +u
source /opt/ros/jazzy/setup.bash
set -u
command -v setsid > /dev/null
[[ -x /opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge ]]
export PYTHONDONTWRITEBYTECODE=1
helper="$here/vio_source_probe.py"
CAMERA=/world/iris_runway/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/image
source_pid= observer_pid= witness_pid= camera_pid=
fixture_owned=0
disarmed() {
  python3 -B "$here/linux_gpu/verified_disarmed.py" --expected-system "$GNSS_EXPECTED_SYSTEM" --expected-component "$GNSS_EXPECTED_COMPONENT" --directory "$run/$1"
}
cleanup() {
  local status=$?
  trap - EXIT INT TERM
  # Only process groups created by this script; never kill by a shared node name.
  for pid in "$source_pid" "$observer_pid" "$camera_pid" "$witness_pid"; do
    [[ -z "$pid" ]] || kill -TERM -- "-$pid" 2>/dev/null || true
  done
  for pid in "$source_pid" "$observer_pid" "$camera_pid" "$witness_pid"; do
    [[ -z "$pid" ]] && continue
    for unused in {1..150}; do
      kill -0 -- "-$pid" 2>/dev/null || break
      sleep .1
    done
    if kill -0 -- "-$pid" 2>/dev/null; then
      echo "Owned process group $pid required forced shutdown" >> "$run/cleanup.log"
      kill -KILL -- "-$pid" 2>/dev/null || true
      status=1
      for unused in {1..50}; do
        kill -0 -- "-$pid" 2>/dev/null || break
        sleep .1
      done
    fi
    # kill -0 also succeeds on a leader that has exited but is not yet reaped by
    # this shell (zombie, ps state Z): that leader is stopped, and wait reaps it.
    # Any other state (or ps unavailable) still counts as alive.
    local leader=gone
    if kill -0 "$pid" 2>/dev/null; then
      leader=$(ps -o stat= -p "$pid" 2>/dev/null) || leader=unknown
      [[ "$leader" != unknown ]] || kill -0 "$pid" 2>/dev/null || leader=gone   # reaped meanwhile
    fi
    if kill -0 -- "-$pid" 2>/dev/null || [[ "$leader" != gone && "${leader// /}" != Z* ]]; then
      echo "Owned group $pid not confirmed stopped; skipping unbounded wait" >> "$run/cleanup.log"
      status=1
      continue
    fi
    local child_status=0
    wait "$pid" 2>/dev/null || child_status=$?
    printf 'pid=%s exit=%s\n' "$pid" "$child_status" >> "$run/cleanup.log"
    [[ "$child_status" == 0 || "$child_status" == 143 ]] || status=1
  done
  if [[ -n "$witness_pid" ]]; then
    python3 -B "$helper" evidence --directory "$run" > "$run/witness.evidence.json" 2> "$run/witness.evidence.stderr.log" || status=1
  fi
  if [[ "$fixture_owned" == 1 ]]; then
    python3 -B "$here/vio_ground_fixture.py" remove --directory "$run/fixture" >> "$run/fixture.log" 2>&1 || status=1
  fi
  disarmed disarmed-after > "$run/disarmed-after.log" 2>&1 || status=1
  printf '%s\n' "$status" > "$run/collection.exit"
  # Missing evidence/failure/partial runs produce FAIL, never a fallback PASS.
  python3 -B "$helper" analyze --directory "$run" > "$run/analysis.log" 2>&1 || status=1
  printf '%s\n' "$status" > "$run/launcher.exit"
  echo "Evidence: $run; exit=$status; decision=HOLD; forwarding_enabled=false; execution_allowed=false"
  exit "$status"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
disarmed disarmed-before > "$run/disarmed-before.log" 2>&1
python3 -B "$helper" preflight --directory "$run" --vio-dir "$vio" > "$run/preflight.log" 2>&1
# Existing fixture/model is never removed on create failure. No rename fallback.
python3 -B "$here/vio_ground_fixture.py" create --directory "$run/fixture" --size-m 1 --tile-size-m .02 > "$run/fixture.log" 2>&1
fixture_owned=1
setsid python3 -B "$helper" witness --directory "$run" --duration-s "$duration" > "$run/witness.log" 2>&1 &
witness_pid=$!
for unused in {1..150}; do
  [[ ! -f "$run/witness.failed.json" ]] || exit 1
  kill -0 "$witness_pid" || exit 1
  [[ ! -f "$run/witness.ready.json" ]] || break
  sleep .1
done
[[ -f "$run/witness.ready.json" ]] || exit 1
setsid /opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge "$CAMERA@sensor_msgs/msg/Image[gz.msgs.Image" > "$run/camera_bridge.log" 2>&1 &
camera_pid=$!
mark() { python3 -B "$helper" mark --directory "$run" --phase "$1"; }
healthy() {
  [[ ! -f "$run/witness.failed.json" ]] || return 1
  kill -0 "$witness_pid" || return 1
  kill -0 "$camera_pid" || return 1
  [[ -z "$observer_pid" ]] || kill -0 "$observer_pid"
}
observe_for() {
  for unused in $(seq 1 "$1"); do healthy; sleep 1; done
}
mark before
observe_for 10
setsid python3 -B "$here/observe_frame_bridge.py" --directory "$run/observer" --duration "$((duration+90))" > "$run/observer.log" 2>&1 &
observer_pid=$!
mark on
setsid python3 -B "$here/run_vio_stream.py" --vio-dir "$vio" --output-dir "$run/source" --duration "$duration" --ground-z .001 --mount-calibration "$run/mount.json" --profile --async-diagnostics --reliable-camera --isolated-imu --probe-owned-bridge --min-odom-subscribers 1 > "$run/source.log" 2>&1 &
source_pid=$!
for unused in $(seq 1 $(( (duration+60)*10 ))); do
  healthy
  kill -0 "$source_pid" 2>/dev/null || break
  sleep .1
done
kill -0 "$source_pid" 2>/dev/null && { echo "Source exceeded $((duration+60))s wall bound"; exit 1; }
wait "$source_pid"
# Retain its owned PGID until cleanup, even if the leader has already exited.
mark after
observe_for 10
mark end
# EXIT cleanup stops owned processes, removes only our fixture, checks DISARMED,
# and analyzes the full capture including final silence. No container lifecycle action.
