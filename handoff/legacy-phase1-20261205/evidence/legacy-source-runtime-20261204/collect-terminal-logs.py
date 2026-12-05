"""Read complete log streams after the launcher confirmed container ownership."""
import json
from pathlib import Path
import re
import subprocess

out = Path(__file__).resolve().parent
run = Path("<OPERATOR_HOME>/visual/gnss-phase1-guarded-1fb0afd/integration/linux_gpu_runs/20261204-sourceonly1")
records = json.loads((run / "evidence/source-owned-final.json").read_text())
initial = json.loads((run / "evidence/source-owned-before.json").read_text())
assert len(records) == 2 and {r["Id"] for r in initial} == {r["Id"] for r in records}
for record in records:
    cid = record["Id"]
    name = record["Name"].removeprefix("/")
    assert re.fullmatch(r"[0-9a-f]{64}", cid)
    assert name in {"gnss-gpu-physics-20261204-sourceonly1", "gnss-gpu-fcu-20261204-sourceonly1"}
    assert record["Config"]["Labels"]["com.docker.compose.project"] == "gnss-gpu-20261204-sourceonly1"
    cmd = ["docker", "logs", "--timestamps", cid]
    with (out / f"{name}.stdout.log").open("xb") as stdout, (out / f"{name}.stderr.log").open("xb") as stderr:
        result = subprocess.run(cmd, stdout=stdout, stderr=stderr, timeout=30)
    print(json.dumps({"command": cmd, "name": name, "logs_exit": result.returncode, "state": record["State"]}))
    result.check_returncode()
