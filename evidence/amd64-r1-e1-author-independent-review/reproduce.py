"""Offline evidence probes using only synthetic DataFlash and mocked subprocesses."""
import copy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from unittest.mock import patch

sys.path.insert(0, str(Path.cwd() / 'integration/e1_gate'))
import test_e1_gate as fixture
import run_e1_gate as gate
from linux_gpu import run_source_runtime

params, origin = fixture.expected()
clean = fixture.build_log(params)
dsf = fixture.row('DSF', 4000, 0)
assert clean.endswith(dsf)
report = gate.dataflash.analyze(clean[:-len(dsf)], params, origin, {2}, min_span_s=48)
assert report['counts'].get('DSF', 0) == 0
print('Missing DSF:', report['checks']['log_no_drops'], 'overall:', report['status'])
assert report['status'] == 'PASS'

holder = fixture.FcuStateTests()
with tempfile.TemporaryDirectory() as tmp:
    malformed = fixture.fmt_row(64, 'PARM', 'Q', 'TimeUS') + fixture.row('TICK', 0)
    # A syntactically valid FMT introduces PARM with no Name/Value fields.
    malformed = malformed[:89] + b'\xa3\x95\x40' + bytes(8)
    run, manifest = holder.run_dir(tmp, malformed)
    try:
        gate.analyse_fcu_state(run, manifest, {'errors': []}, holder.criteria())
    except KeyError as exc:
        print('Malformed PARM escapes analysis:', repr(exc))
    else:
        raise AssertionError('expected missing PARM field exception')

for scenario in ('missing TCP', 'failed heartbeat with PASS text', 'final parameter drift'):
    with tempfile.TemporaryDirectory() as tmp:
        run, manifest = holder.run_dir(tmp, clean)
        # DataFlash appears after mocked startup, as in the real interface.
        bin_path = run / 'state/fcu/logs/00000001.BIN'
        bin_path.unlink()
        bin_path.parent.rmdir()
        for captured in (run / "evidence").glob("param-*.txt"):
            captured.unlink()
        names = fixture.PLAN['names']
        rows, network = fixture.records(manifest)
        for record in rows:
            for mount in record['Mounts']:
                mount['Source'] = mount['Source'].replace(str(fixture.RUN), str(run))
        renderer = fixture.RuntimeParsingTests()
        renderer.manifest = manifest
        live = renderer.live_text()
        probe_count = 0

        def fake_run(cmd, *, stdout=None, stderr=None, **kwargs):
            global probe_count
            code, out = 0, ''
            if cmd[1:3] in (['container','inspect'], ['network','inspect']) and stdout is None:
                code = 1
            elif cmd[1:3] == ['image','inspect']:
                out = json.dumps([dict(Os='linux', Architecture='amd64')] * 2)
            elif 'up' in cmd:
                bin_path.parent.mkdir()
                bin_path.write_bytes(clean)
            elif cmd[1] == 'inspect':
                out = json.dumps(rows)
            elif cmd[1:3] == ['network','inspect']:
                out = json.dumps([network])
            elif cmd[1] == 'exec':
                if '/proc/net/tcp' in cmd:
                    code = 1 if scenario == 'missing TCP' else 0
                    out = '' if code else 'sl local_address rem_address st\n'
                elif 'verified_disarmed.py' in cmd[-1]:
                    code = 1 if scenario == 'failed heartbeat with PASS text' else 0
                    out = '{"status": "PASS"}'
                elif '/proc/1/exe' in cmd[-1]:
                    probe_count += 1
                    out = live
                    if probe_count == 2 and scenario == 'final parameter drift':
                        out = out.replace(manifest['parameters']['load_order'][0]['sha256'], '0' * 64)
                else:
                    label = Path(cmd[-1]).stem
                    out = next(text for item, text in zip(manifest['parameters']['load_order'],
                                                          fixture.EXPECTED_TEXTS)
                               if Path(item['path']).stem == label)
            if stdout is not None:
                stdout.write(out)
            return subprocess.CompletedProcess(cmd, code, out, '')

        monotonic = iter([0, 0, 1000])
        with patch.object(gate.subprocess, 'run', side_effect=fake_run), \
             patch.object(gate.time, 'monotonic', side_effect=lambda: next(monotonic)), \
             patch.object(run_source_runtime, 'stop_owned', return_value=[]):
            result = gate.execute(run, copy.deepcopy(fixture.PLAN), manifest,
                                  {'sha256': 'synthetic', 'reference': 'synthetic'}, {})
        evidence = json.loads((run / 'E1_RESULT.json').read_text())
        print(scenario + ':', result, evidence['criteria'], evidence['errors'])
        assert result == ('PASS', 0)
