#!/bin/bash
out=$(cd "$(dirname "$0")" && pwd)
tmp=$(cat "$out/scratch-path.txt")
for lane in baseline candidate; do
 tree=$tmp/$lane
 docker run --rm --pull=never --network none --read-only --cap-drop ALL --tmpfs /run/test-tmp:rw,exec,mode=1777 --mount "type=bind,src=$tmp,dst=$tmp,readonly" --workdir "$tree" -e TMPDIR=/run/test-tmp -e HOME=/run/test-tmp -e "PYTHONPATH=$tree/integration:$tree/integration/tests:$tree/vio" -e GIT_CONFIG_COUNT=1 -e GIT_CONFIG_KEY_0=safe.directory -e "GIT_CONFIG_VALUE_0=$tree" --entrypoint /bin/bash sha256:1653eb3241db282628fab9a528328aede57d556c0f16bdaa3e0d7ef3c49faed9 -c '
 python3 -VV
 python3 -B -c "import numpy,cv2,rclpy; print(numpy.__version__,cv2.__version__)" || python3 -B -c "import numpy,cv2; print(numpy.__version__,cv2.__version__)"
 git rev-parse HEAD || exit 77
 modules=()
 for module in test_isolated_imu test_vio_backlog test_vio_sensor_capture test_vio_source_probe test_source_runtime test_runtime_gc test_vio_quality_gate test_stage_latency test_heartbeat_witness test_ros_source_bootstrap test_source_cleanup; do
  if [[ -f integration/tests/$module.py ]]; then modules+=("$module"); else echo "ABSENT $module"; fi
 done
 timeout 150 python3 -B -m unittest -v "${modules[@]}"' > "$out/$lane.log" 2>&1
 printf 'exit=%s\n' "$?" >> "$out/$lane.log"
done
