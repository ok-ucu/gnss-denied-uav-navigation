#!/bin/bash
set -euo pipefail
work=$(mktemp -d)
unset AMENT_TRACE_SETUP_FILES
run_case() {
  local name=$1 expected=$2 script=$3 pattern=${4-} rc=0
  env -u AMENT_TRACE_SETUP_FILES bash "$script" "$work/$name-out" > "$work/$name.stdout" 2> "$work/$name.stderr" || rc=$?
  printf '%s exit=%s expected=%s\n' "$name" "$rc" "$expected"
  cat "$work/$name.stdout" "$work/$name.stderr"
  [[ "$rc" == "$expected" ]]
  if [[ -n "$pattern" ]]; then
    grep -Fq "$pattern" "$work/$name.stdout" "$work/$name.stderr"
  fi
}
bash -n /review/checkout/integration/linux_gpu/check_timesync.sh
run_case baseline 1 /review/baseline-prefix.sh 'AMENT_TRACE_SETUP_FILES: unbound variable'
cp /review/candidate-prefix.sh "$work/positive.sh"
cat >> "$work/positive.sh" <<'SH'
printf "options=%s ROS_DISTRO=%s AMENT_PREFIX_PATH=%s COLCON_PREFIX_PATH=%s\n" "$-" "${ROS_DISTRO-}" "${AMENT_PREFIX_PATH-}" "${COLCON_PREFIX_PATH-}"
[[ $- == *e* && $- == *u* ]]
[[ -o pipefail ]]
[[ $ROS_DISTRO == jazzy ]]
[[ :$AMENT_PREFIX_PATH: == *:/tmp/patch_install/gnss_mavros_time_patch:* ]]
[[ -r /tmp/patch_install/gnss_mavros_time_patch/lib/libgnss_mavros_time_patch.so ]]
if [[ -r /tmp/patch_install/lib/libgnss_mavros_time_patch.so ]]; then
  echo suite_hash_path=PRESENT
else
  echo suite_hash_path=MISSING
fi
printf 'ROS_DISTRO=%s overlay_in_AMENT_PREFIX_PATH=PASS strict_options=PASS\n' "$ROS_DISTRO"
SH
run_case candidate 0 "$work/positive.sh" strict_options=PASS
printf '%s\n' 'return 17' > "$work/fail-ros"
printf '%s\n' 'return 23' > "$work/fail-overlay"
sed "s@^source /opt/ros/jazzy/setup.bash\$@source $work/fail-ros@" /review/candidate-prefix.sh > "$work/ros-fail.sh"
sed "s@^source /tmp/patch_install/setup.bash\$@source $work/fail-overlay@" /review/candidate-prefix.sh > "$work/overlay-fail.sh"
sed "s@^source /tmp/patch_install/setup.bash\$@source $work/missing-setup@" /review/candidate-prefix.sh > "$work/missing.sh"
for f in "$work"/{ros-fail,overlay-fail,missing}.sh; do
 printf '%s\n' 'echo UNEXPECTED_CONTINUATION' >> "$f"
done
run_case ros_failure 17 "$work/ros-fail.sh"
run_case overlay_failure 23 "$work/overlay-fail.sh"
run_case missing_setup 1 "$work/missing.sh" 'No such file or directory'
if grep -q UNEXPECTED_CONTINUATION "$work"/{ros_failure,overlay_failure,missing_setup}.stdout; then exit 1; fi
cp "$work/positive.sh" "$work/nounset.sh"
printf '%s\n' 'echo "$UNSET_POST_BOOTSTRAP_TEST_VAR"' >> "$work/nounset.sh"
run_case nounset_after 1 "$work/nounset.sh" 'UNSET_POST_BOOTSTRAP_TEST_VAR: unbound variable'
echo 'Shell-only regression PASS'
