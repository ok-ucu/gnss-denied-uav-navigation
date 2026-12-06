"""Mocked lifecycle failures; no Docker daemon or simulator needed."""
import json
import os
import signal
from pathlib import Path
import subprocess
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import run_isolated as runner

CID = 'a' * 64
IMAGE = 'sha256:' + 'b' * 64
LABEL = 'org.e1.runner=token'
STOPPED = dict(Status='exited', Running=False, Pid=0, OOMKilled=False, Dead=False,
               Error='', ExitCode=0)


def created_reply(**overrides):
    fields = dict(container_id=CID, image=IMAGE, name='/e1-synthetic-token',
                  labels={'org.e1.runner': 'token'}, status='created',
                  health={'Test': ['NONE']}, volumes=None, mounts=[],
                  executable='/usr/bin/python3', args=['-c', runner.WORKER],
                  network='none', readonly=True, privileged=False, cap_drop=['ALL'],
                  cap_add=None, devices=[], device_requests=None, binds=None,
                  ports={}, publish=False, security=['no-new-privileges'],
                  user=f'{os.getuid()}:{os.getgid()}')
    fields.update(overrides)
    return '\n'.join(json.dumps(value) for value in fields.values())


class RunnerTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.output = Path(self.temp.name)
        self.report = {'cleanup_errors': []}
        self.evidence = Mock(directory=self.output)
        self.args = SimpleNamespace(source_commit='c', source_tree='d', image_id=IMAGE,
                                    ready_timeout=1, exe_sha256='e' * 64)

    def test_lost_create_reply_removes_verified_resource(self):
        self.evidence.run.side_effect = [
            'c d', '', f'{IMAGE} linux amd64',
            subprocess.TimeoutExpired('create', 8),
            CID, f'{CID} /e1-synthetic-token token false',
            json.dumps(dict(STOPPED, Status='created')), '', CID, '',
        ]
        with patch.object(runner.uuid, 'uuid4', return_value=SimpleNamespace(hex='token')):
            with self.assertRaises(subprocess.TimeoutExpired):
                runner.run(self.evidence, self.args, self.report)
        self.evidence.run.assert_any_call('docker', 'rm', '-f', CID)
        self.assertTrue(self.report['owned_container_absent'])
        self.assertEqual(self.report['termination'], 'NOT STARTED')

    def test_unknown_ownership_never_removes_resource(self):
        self.evidence.run.side_effect = [CID, f'{CID} /another token true']
        with self.assertRaisesRegex(ValueError, 'ownership not confirmed'):
            runner.cleanup(self.evidence, 'e1-synthetic-token', LABEL, None, self.report)
        self.assertEqual(self.evidence.run.call_count, 2)

    def test_unconfirmed_create_is_not_pass(self):
        self.evidence.run.return_value = ''
        with self.assertRaisesRegex(ValueError, 'unconfirmed'):
            runner.cleanup(self.evidence, 'e1-synthetic-token', LABEL, None, self.report)

    def test_stop_timeout_can_remove_owned_resource_but_cleanup_fails(self):
        self.report['diagnostic_exit'] = 0
        self.evidence.run.side_effect = [
            CID, f'{CID} /e1-synthetic-token token true',
            subprocess.TimeoutExpired('stop', 8),
            json.dumps({'Running': True, 'ExitCode': 0}), '', CID, '',
        ]
        runner.cleanup(self.evidence, 'e1-synthetic-token', LABEL, CID, self.report)
        self.assertEqual(self.report['cleanup'], 'FAIL')
        self.assertTrue(self.report['owned_container_absent'])

    def test_source_mismatch_precedes_docker(self):
        self.evidence.run.return_value = 'other tree'
        with self.assertRaisesRegex(ValueError, 'Source identity mismatch'):
            runner.run(self.evidence, self.args, self.report)
        self.evidence.run.assert_called_once()

    def test_timeout_and_streams_preserved(self):
        evidence = runner.Evidence(self.output)
        with self.assertRaises(subprocess.TimeoutExpired):
            evidence.run('/bin/bash', '-c', 'echo out; echo err >&2; exec sleep 5', timeout=.5)
        entry, = json.loads((self.output / 'commands.json').read_text())
        self.assertTrue(entry['timeout'])
        self.assertEqual((self.output / '01.stdout').read_text(), 'out\n')
        self.assertEqual((self.output / '01.stderr').read_text(), 'err\n')

    def test_readiness_timeout_still_cleans_up(self):
        self.evidence.run.side_effect = [
            'c d', '', f'{IMAGE} linux amd64', CID, created_reply(), CID,
        ]
        with patch.object(runner.uuid, 'uuid4', return_value=SimpleNamespace(hex='token')), \
             patch.object(runner.time, 'monotonic', side_effect=[0, 2]), \
             patch.object(runner, 'cleanup') as cleanup:
            with self.assertRaisesRegex(ValueError, 'readiness timeout'):
                runner.run(self.evidence, self.args, self.report)
        self.assertEqual(cleanup.call_args.args[3], CID)

    def test_confirmation_before_start_rejects_mounts_healthcheck_and_wrong_id(self):
        variants = [dict(volumes={'/data': {}}), dict(mounts=[{'Type': 'volume'}]),
                    dict(health={'Test': ['CMD', 'true']}), dict(image='sha256:' + 'c' * 64),
                    dict(name='/foreign'), dict(labels={}), dict(container_id='b' * 64)]
        for override in variants:
            with self.subTest(override=override):
                self.evidence.reset_mock()
                self.evidence.run.side_effect = ['c d', '', f'{IMAGE} linux amd64',
                                                 CID, created_reply(**override)]
                with patch.object(runner.uuid, 'uuid4', return_value=SimpleNamespace(hex='token')), \
                     patch.object(runner, 'cleanup'):
                    with self.assertRaises(ValueError):
                        runner.run(self.evidence, self.args, self.report)
                create = self.evidence.run.call_args_list[3].args
                self.assertIn('--no-healthcheck', create)
                self.assertFalse(any(call.args[:2] == ('docker', 'start')
                                     for call in self.evidence.run.call_args_list))

    def test_snapshot_must_bind_complete_process_evidence(self):
        expected = dict(source_commit='c', source_tree='d', container_id=CID,
                        image_id=IMAGE, exe_sha256='e' * 64)
        valid = dict(expected, snapshot='PASS', e1='NOT TESTED', manifest_sha256='f' * 64,
                     pid=42, started_at='fixture', process_start_ticks='100',
                     argv=['/usr/bin/python3', '-c', runner.WORKER], network_interfaces=['lo'],
                     mounts=[], effective_mounts={}, libraries={}, parameter_files=[])
        runner.validate_snapshot(valid, expected, 'f' * 64)
        for invalid in ({'snapshot':'PASS'}, dict(valid, image_id='wrong'),
                        dict(valid, manifest_sha256='wrong'), dict(valid, pid=None)):
            with self.subTest(invalid=invalid):
                with self.assertRaisesRegex(ValueError, '(?i)snapshot'):
                    runner.validate_snapshot(invalid, expected, 'f' * 64)

    def test_cleanup_rejects_missing_and_contradictory_terminal_state(self):
        for state in ({'Running': False, 'ExitCode': 0},
                      dict(STOPPED, Pid=129, OOMKilled=True)):
            with self.subTest(state=state):
                report = dict(cleanup_errors=[], start_attempted=True)
                self.evidence.run.side_effect = [
                    CID, f'{CID} /e1-synthetic-token token false',
                    json.dumps(state), '', CID, '',
                ]
                runner.cleanup(self.evidence, 'e1-synthetic-token', LABEL, CID, report)
                self.assertEqual(report['cleanup'], 'FAIL')
                self.assertEqual(report['termination'], 'UNCONFIRMED')
                self.assertTrue(report['owned_container_absent'])

    def test_sigint_and_sigterm_during_stop_preserve_reconciliation(self):
        for sig in (signal.SIGINT, signal.SIGTERM):
            with self.subTest(signal=sig):
                responses = iter([CID, f'{CID} /e1-synthetic-token token true',
                                  None, json.dumps(STOPPED), '', CID, ''])

                def docker(*args):
                    result = next(responses)
                    if args[:2] == ('docker', 'stop'):
                        signal.raise_signal(sig)
                    return result

                report = dict(cleanup_errors=[], start_attempted=True)
                self.evidence.reset_mock()
                self.evidence.run.side_effect = docker
                previous = signal.signal(sig, runner.interrupted)
                try:
                    runner.cleanup(self.evidence, 'e1-synthetic-token', LABEL, CID, report)
                finally:
                    signal.signal(sig, previous)
                self.evidence.run.assert_any_call('docker', 'rm', '-f', CID)
                self.assertTrue(report['owned_container_absent'])
                self.assertEqual(report['cleanup'], 'FAIL')
                self.assertIn('KeyboardInterrupt', report['cleanup_errors'])


if __name__ == '__main__':
    unittest.main()
