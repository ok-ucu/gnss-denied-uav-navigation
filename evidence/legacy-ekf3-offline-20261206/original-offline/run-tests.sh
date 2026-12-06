#!/bin/bash
set -uo pipefail
r="$(cat /tmp/mavros-bootstrap-review-path)/checkout"
cd "$r/integration"
set -x
git -C "$r" show -s --format='%H %T'
python3 -VV
python3 -B -c 'import importlib.metadata as m; print({n:m.version(n) for n in ("pymavlink","numpy")})'
export PYTHONPATH="$PWD:$PWD/tests:$PWD/../vio:$PWD/person1_phase2"
timeout 120 python3 -B -m unittest -v test_ardupilot_log_parser test_ekf3_bench_analysis test_ekf3_readiness test_live_ekf_analysis test_covariance_experiment test_dataflash_time_adapter test_dataflash_export test_adapter test_vio_frame_bridge test_external_nav test_mavros_contract test_mavros_wire test_permission_deadlines test_fcu_receipt_guard test_reset_safety test_navigation_preflight test_physical_analysis
