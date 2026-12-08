"""Offline edge cases. Reads temporary JSON and synthetic BIN; no Docker calls."""
import json
from pathlib import Path
import tempfile

import run_e2_r1 as e2
from test_e2_r1 import ParameterTests, build_log, expected


def observe(label, call):
    try:
        result = call()
    except (AttributeError, OSError) as exc:
        result = (type(exc).__name__, str(exc))
    print(label, result)
    return result


with tempfile.TemporaryDirectory() as tmp:
    path = Path(tmp) / 'SOURCE_RUNTIME_RESULT.json'
    path.write_text('null')
    assert observe('E2.2 JSON null', lambda: e2.runtime_status(path))[0] == 'AttributeError'
    path.write_text(json.dumps(dict(startup='PASS', vio_source='PASS', cleanup='PASS',
                                   error='synthetic post-probe witness failed')))
    assert observe('E2.2 contradictory runtime', lambda: e2.runtime_status(path))[0] == 'PASS'

with tempfile.TemporaryDirectory() as tmp:
    run, manifest, fake_copy = ParameterTests().setup_run(tmp, build_log(expected()[0]))
    record_path = run / 'evidence/source-owned-final.json'
    records = json.loads(record_path.read_text())
    records[1]['Name'] = '/gnss-gpu-fcu-other-run'
    record_path.write_text(json.dumps(records))
    result, _ = observe('E2.6 unbound FCU record',
                        lambda: e2.analyse_parameters(run, manifest, 60, copy=fake_copy))
    assert result['E2.6_fcu_command_and_firmware'] == 'PASS'
    (run / 'artifacts/externalnav.parm').unlink()
    assert observe('E2.4 missing parameter artifact',
                   lambda: e2.analyse_parameters(run, manifest, 60, copy=fake_copy))[0] == 'FileNotFoundError'
