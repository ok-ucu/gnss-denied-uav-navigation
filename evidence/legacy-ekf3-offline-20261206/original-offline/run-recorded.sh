#!/bin/bash
set -euo pipefail
r="$(cat /tmp/mavros-bootstrap-review-path)/checkout"
d="$(cat /tmp/ekf3-review-path)"
v="$(cat /home/solomiia/visual/archive-validation-20261206/v9-current-runtime.txt)/checkout/integration/linux_gpu_runs/20261206-v9disarmed1"
set -x
python3 -B "$d/read-dataflash.py" "$v/state/fcu/logs/00000001.BIN" "$r"/integration/sitl_runs/*/logs/*.BIN "$r"/integration/phase1_runs/*/evidence/current-fusion-*.BIN > "$d/decoded.jsonl"
python3 -B "$r/integration/person1_phase2/dataflash_export.py" "$v/state/fcu/logs/00000001.BIN" "$d/v9-dataflash-export"
