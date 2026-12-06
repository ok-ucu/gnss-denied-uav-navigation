#!/bin/bash
set -euo pipefail
root=/review/checkout/integration
script=$root/linux_gpu/check_timesync.sh
lib=/tmp/patch_install/gnss_mavros_time_patch/lib/libgnss_mavros_time_patch.so
work=$(mktemp -d)
out=$(mktemp -d /evidence/fs-final.XXXXXXXX)
[[ -d "$out" && -w "$out" ]]
trap 'rmdir "$out"' EXIT
printf 'loopback_and_output_mount='
[[ $(ls /sys/class/net) == lo ]]
grep ' /evidence ' /proc/self/mountinfo
bash -n "$script"
for f in /opt/ros/jazzy/setup.bash /tmp/patch_install/setup.bash "$lib" "$root/probe_patched_timesync.py" "$root/tests/fixtures/mavros_timesync_replay.jsonl" "$root/tests/fixtures/mavros_timesync_replay.metadata.json" "$root/mavros_live_runs/20261108/mavlink_v20.py" "$root/mavros_isolated.yaml" "$root/vio_adapter.py" "$root/reset_safety.py"; do
  test -r "$f"
  printf 'readable %s\n' "$f"
done
test ! -e /tmp/patch_install/lib/libgnss_mavros_time_patch.so
sha256sum "$lib"
mkdir "$work/integration"
ln -s "$root/tests" "$work/integration/tests"
mkdir "$work/integration/linux_gpu"
sed '/^common=(/,$d' "$script" > "$work/integration/linux_gpu/good"
cat >> "$work/integration/linux_gpu/good" <<'SH'
[[ $- == *e* && $- == *u* && -o pipefail ]]
printf 'verified_overlay_sha256=%s strict_options=PASS\n' "$overlay_sha256"
SH
printf 'not the reviewed library\n' > "$work/wrong.so"
for name in missing wrong; do
  sed "s@$lib@$work/$name.so@" "$work/integration/linux_gpu/good" > "$work/integration/linux_gpu/$name"
done
for name in good missing wrong; do
  rc=0
  env -u AMENT_TRACE_SETUP_FILES bash "$work/integration/linux_gpu/$name" "$work/$name-out" > "$work/$name.log" 2>&1 || rc=$?
  cat "$work/$name.log"
  printf '%s exit=%s\n' "$name" "$rc"
  case "$name" in
    good) [[ "$rc" == 0 ]] ;;
    missing) [[ "$rc" != 0 ]] && grep -q 'FileNotFoundError' "$work/$name.log" ;;
    wrong) [[ "$rc" != 0 ]] && grep -q 'TIMESYNC overlay SHA-256 mismatch' "$work/$name.log" ;;
  esac
done
set +u
source /opt/ros/jazzy/setup.bash
source /tmp/patch_install/setup.bash
set -u
command -v bash mkdir python3 ros2
prefix=$(ros2 pkg prefix mavros)
test -x "$prefix/lib/mavros/mavros_node"
printf 'mavros_node executable %s\n' "$prefix/lib/mavros/mavros_node"
ros2 pkg prefix gnss_mavros_time_patch
for f in "$lib" "$prefix/lib/mavros/mavros_node"; do
  ldd "$f" > "$work/ldd.log"
  if grep 'not found' "$work/ldd.log"; then exit 1; fi
  printf 'ldd PASS %s\n' "$f"
done
PYTHONPATH="$root${PYTHONPATH:+:$PYTHONPATH}" python3 -B - "$root" <<'PY'
import importlib.util,sys,yaml
from pathlib import Path
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped,TwistWithCovarianceStamped
from rosgraph_msgs.msg import Clock
from mavros_msgs.msg import TimesyncStatus
from rosidl_runtime_py.convert import message_to_ordereddict
from vio_adapter import expand_upper_triangle,validate_covariance
from reset_safety import ResetSafety
root=Path(sys.argv[1])
config=yaml.safe_load((root/'mavros_isolated.yaml').read_text())['/**']['ros__parameters']
assert config['fcu_url']=='udp://127.0.0.1:14591@127.0.0.1:14590' and not config['gcs_url']
assert 'sys_time' in config['plugin_allowlist']
spec=importlib.util.spec_from_file_location('wire',root/'mavros_live_runs/20261108/mavlink_v20.py')
wire=importlib.util.module_from_spec(spec)
spec.loader.exec_module(wire)
assert hasattr(wire,'MAVLink_timesync_message')
print('Python imports, dialect and loopback config PASS; no nodes started')
PY
printf 'filesystem and shell regressions PASS\n'
