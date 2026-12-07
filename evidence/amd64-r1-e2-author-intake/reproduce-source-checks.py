"""Offline diagnostics for malformed and contradictory SOURCE_RESULT evidence."""
import json
from pathlib import Path
import tempfile

from run_e2_r1 import source_checks

with tempfile.TemporaryDirectory() as root:
    path = Path(root) / 'SOURCE_RESULT.json'
    cases = {
        'repeated criterion': {'checks': [{'name': 'capture_bounds', 'status': 'PASS'}] * 62},
        'null checks': {'checks': None},
    }
    for label, data in cases.items():
        path.write_text(json.dumps(data))
        try:
            result = source_checks(path)
        except TypeError as exc:
            result = (type(exc).__name__, str(exc))
        print(label, result)
        assert result[0] == ('PASS' if label == 'repeated criterion' else 'TypeError')
