#!/bin/bash
set -euxo pipefail
r="$(cat /tmp/mavros-bootstrap-review-path)/checkout"
cd "$r/integration"
export PYTHONPATH="$PWD:$PWD/tests:$PWD/../vio"
python3 -VV
timeout 90 python3 -B -m unittest -v test_runtime_candidate test_matched_physics test_stage_latency test_vio_latency_contract
