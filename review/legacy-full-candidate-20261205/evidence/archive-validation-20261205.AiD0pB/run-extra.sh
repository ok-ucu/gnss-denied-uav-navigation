#!/bin/bash
out=$(cd "$(dirname "$0")" && pwd)
tmp=$(cat "$out/scratch-path.txt")
image=sha256:1653eb3241db282628fab9a528328aede57d556c0f16bdaa3e0d7ef3c49faed9
for lane in baseline candidate; do
 tree=$tmp/$lane
 docker run --rm --pull=never --network none --read-only --cap-drop ALL --tmpfs /run/test-tmp:rw,exec,mode=1777 --mount "type=bind,src=$tmp,dst=$tmp,readonly" --workdir "$tree" -e "PYTHONPATH=$tree/integration:$tree/integration/tests:$tree/vio" -e TMPDIR=/run/test-tmp -e HOME=/run/test-tmp --entrypoint /bin/bash "$image" -c '
 set -e
 source /opt/ros/jazzy/setup.bash
 python3 -B -c "import rclpy,numpy,cv2; print(numpy.__version__,cv2.__version__)"
 bash -n integration/run_vio_source_probe.sh
 export PYTHONPYCACHEPREFIX=/run/test-tmp/pycache
 :
 for f in isolated_imu linux_gpu/run_source_runtime run_pi5_vio run_vio_stream runtime_gc stage_timing vio_imu_preintegration vio_quality_gate vio_sensor_capture vio_source_probe; do
   [[ -f integration/$f.py ]] || continue
   python3 -m py_compile "integration/$f.py"
   python3 -B -c "import importlib; importlib.import_module(\"$(echo "$f" | tr / .)\")"
   echo "syntax/import PASS $f"
 done
 if [[ "$PWD" == */candidate ]]; then python3 -B ../edge-cases.py; fi
 timeout 55 python3 -B -m unittest -v test_vio_flow_consistency test_vio_latency_contract test_vio_frame_bridge test_adapter test_covariance_experiment test_odom_continuity test_runtime_candidate test_reset_safety' > "$out/$lane-extra.log" 2>&1
 printf 'exit=%s\n' "$?" >> "$out/$lane-extra.log"
done
