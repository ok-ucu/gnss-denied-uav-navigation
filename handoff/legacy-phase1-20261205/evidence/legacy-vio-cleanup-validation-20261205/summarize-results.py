import collections
import json
from pathlib import Path

root = Path(__file__).resolve().parent
evidence = root / "evidence"
probe = evidence / "source-probe"
result = probe / "SOURCE_RESULT.json"
if not result.is_file():
    raise SystemExit("SOURCE_RESULT.json NOT AVAILABLE")
r = json.loads(result.read_text())
print("source_continuity:", r["source_continuity"])
print("checks:", dict(collections.Counter(c["status"] for c in r["checks"])))
for check in r["checks"]:
    if check["status"] != "PASS" or check["name"] in {
        "independent_delivery", "stamp_order_unique", "collection_exits_and_cleanup"
    }:
        print(json.dumps(check))
for key in ("counts", "capture_duration_wall_s", "startup_wall_s",
            "publication_gaps_wall_s", "subscriber_gaps_wall_s",
            "source_rate_wall_hz", "publication_to_subscriber_wall_s"):
    print(key, json.dumps(r["measurements"].get(key)))
for path in (probe/"source/configuration.json", probe/"cleanup.log",
             probe/"collection.exit", probe/"disarmed-before/result.json",
             probe/"disarmed-after/result.json", evidence/"source-disarmed-before/result.json",
             evidence/"source-disarmed-after/result.json", evidence/"SOURCE_RUNTIME_RESULT.json"):
    if path.is_file():
        print(path.relative_to(root), path.read_text().strip())
