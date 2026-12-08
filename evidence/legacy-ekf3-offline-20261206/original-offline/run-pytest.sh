#!/bin/bash
set -euo pipefail
r="$(cat /tmp/mavros-bootstrap-review-path)/checkout"
cd "$r/integration"
set -x
export PYTHONPATH="/home/solomiia/.cache/uv/archive-v0/OvxymRulBQq_16oW/lib/python3.14/site-packages:$PWD:$PWD/tests:$PWD/../vio:$PWD/person1_phase2"
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
timeout 120 python3 -B -m pytest -p no:cacheprovider -vv tests/test_{ardupilot_log_parser,ekf3_bench_analysis,ekf3_readiness,live_ekf_analysis,covariance_experiment,dataflash_time_adapter,adapter,vio_frame_bridge,external_nav,mavros_contract,mavros_wire,permission_deadlines,fcu_receipt_guard,reset_safety,navigation_preflight,physical_analysis}.py person1_phase2/test_dataflash_export.py
