#!/bin/bash
set -u
d=$(cd "$(dirname "$0")" && pwd)
root=$(dirname "$d")
image=sha256:1653eb3241db282628fab9a528328aede57d556c0f16bdaa3e0d7ef3c49faed9
for lane in candidate derotation; do
 tree=$d/$lane
 docker run --rm --pull=never --network none --read-only --cap-drop ALL --tmpfs /tmp:rw,exec,mode=1777 --mount "type=bind,src=$root,dst=$root,readonly" --workdir "$tree" -e HOME=/tmp -e "PYTHONPATH=$tree/integration:$tree/integration/tests:$tree/vio" -e GIT_CONFIG_COUNT=1 -e GIT_CONFIG_KEY_0=safe.directory -e GIT_CONFIG_VALUE_0='*' --entrypoint /bin/bash "$image" -c '
set -x
source /opt/ros/jazzy/setup.bash || exit
python3 -VV
python3 -B -c "import numpy,cv2,rclpy; print(numpy.__version__,cv2.__version__)"
git rev-parse HEAD
bash -n integration/run_vio_source_probe.sh
timeout 150 python3 -B -m unittest -v test_isolated_imu test_vio_backlog test_vio_sensor_capture test_vio_source_probe test_source_runtime test_runtime_gc test_vio_quality_gate test_stage_latency test_heartbeat_witness test_ros_source_bootstrap test_source_cleanup test_vio_flow_consistency test_vio_latency_contract test_vio_frame_bridge test_adapter test_covariance_experiment test_odom_continuity test_runtime_candidate test_reset_safety
echo unittest_exit=$?
x=../extracted/changed-files-20261206
for f in repro_defects.py repro_queue_aging.py; do
 timeout 30 python3 -u -B "$x/tools/$f" "$PWD/integration"
 echo "$f exit=$?"
done
' > "$d/$lane-tests.log" 2>&1
 echo "docker_exit=$?" >> "$d/$lane-tests.log"
done
