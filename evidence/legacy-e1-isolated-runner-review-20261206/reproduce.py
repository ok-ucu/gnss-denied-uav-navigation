"""Synthetic review reproductions. Docker replies and inspector outputs are stubbed."""
import json
from pathlib import Path
import subprocess
import tempfile
from types import SimpleNamespace
from unittest.mock import Mock, patch

import run_isolated as tool

CID = 'a' * 64
IMAGE = 'sha256:' + 'b' * 64
ARGS = SimpleNamespace(source_commit='c', source_tree='d', image_id=IMAGE,
                       ready_timeout=1, exe_sha256='e' * 64)


def create_options():
    with tempfile.TemporaryDirectory() as tmp:
        evidence = Mock(directory=Path(tmp))
        evidence.run.side_effect = ['c d', '', f'{IMAGE} linux amd64',
                                    CID, subprocess.TimeoutExpired('start', 8)]
        with patch.object(tool, 'cleanup'):
            try:
                tool.run(evidence, ARGS, {})
            except subprocess.TimeoutExpired:
                pass
            else:
                raise AssertionError('Missing synthetic timeout')
        create = evidence.run.call_args_list[3].args
        assert create[:2] == ('docker', 'create') and '--no-healthcheck' not in create
        assert evidence.run.call_args_list[4].args == ('docker', 'start', CID)
        assert evidence.run.call_args_list[2].args[-2:] == ('{{.Id}} {{.Os}} {{.Architecture}}', IMAGE)
        print('REPRO: image preflight ignores Config.Healthcheck/Volumes and runner starts before inspector')


def incomplete_snapshot():
    with tempfile.TemporaryDirectory() as tmp:
        directory = Path(tmp)
        evidence = Mock(directory=directory, calls=[{'exit': 0}])
        def reply(*args, **kwargs):
            if args[:1] == ('git',):
                return 'c d' if 'show' in args else ''
            if args[:2] == ('docker', 'image'):
                return f'{IMAGE} linux amd64'
            if args[:2] == ('docker', 'logs'):
                return 'synthetic_ready\n'
            if '--output' in args:
                (directory / 'snapshot.json').write_text('{"snapshot": "PASS"}')
                return ''
            return CID
        evidence.run.side_effect = reply
        report = {}
        with patch.object(tool, 'cleanup'):
            tool.run(evidence, ARGS, report)
        assert report['diagnostic'] == 'PASS' and report['diagnostic_exit'] == 0
        print('REPRO: runner accepts snapshot PASS with all identity evidence missing')


def incomplete_cleanup():
    evidence = Mock()
    evidence.run.side_effect = [
        CID, f'{CID} /e1-synthetic-token token false',
        json.dumps({'Running': False, 'ExitCode': 0, 'Pid': 129, 'OOMKilled': True}),
        '', CID, '',
    ]
    report = {'diagnostic_exit': 0, 'cleanup_errors': []}
    tool.cleanup(evidence, 'e1-synthetic-token', 'org.e1.runner=token', CID, report)
    assert report['cleanup'] == 'PASS' and report['owned_container_absent']
    print('REPRO: contradictory final state (live PID and OOM) still produces cleanup PASS')


def interrupted_cleanup():
    evidence = Mock()
    evidence.run.side_effect = [CID, f'{CID} /e1-synthetic-token token true', KeyboardInterrupt]
    report = {'cleanup': 'UNCONFIRMED', 'cleanup_errors': []}
    try:
        tool.cleanup(evidence, 'e1-synthetic-token', 'org.e1.runner=token', CID, report)
    except KeyboardInterrupt:
        assert evidence.run.call_count == 3 and report['cleanup'] == 'UNCONFIRMED'
    else:
        raise AssertionError('Missing interrupt')
    print('REPRO: interrupt during cleanup skips remaining removal and leaves UNCONFIRMED (no false PASS)')


create_options()
incomplete_snapshot()
incomplete_cleanup()
interrupted_cleanup()
