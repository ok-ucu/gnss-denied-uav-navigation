"""Mocked lifecycle failures; no Docker daemon or simulator needed."""
import json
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
            json.dumps({'Running': False, 'ExitCode': 0}), '', CID, '',
        ]
        with patch.object(runner.uuid, 'uuid4', return_value=SimpleNamespace(hex='token')):
            with self.assertRaises(subprocess.TimeoutExpired):
                runner.run(self.evidence, self.args, self.report)
        self.evidence.run.assert_any_call('docker', 'rm', '-f', CID)
        self.assertTrue(self.report['owned_container_absent'])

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
            'c d', '', f'{IMAGE} linux amd64', CID, CID,
        ]
        with patch.object(runner.time, 'monotonic', side_effect=[0, 2]), \
             patch.object(runner, 'cleanup') as cleanup:
            with self.assertRaisesRegex(ValueError, 'readiness timeout'):
                runner.run(self.evidence, self.args, self.report)
        self.assertEqual(cleanup.call_args.args[3], CID)


if __name__ == '__main__':
    unittest.main()
