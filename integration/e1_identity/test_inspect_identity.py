"""Synthetic-only tests; no Docker daemon or navigation stack."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
from unittest.mock import patch

import inspect_identity as tool


class SnapshotTests(unittest.TestCase):
    def test_executable_library_and_replacement(self):
        child = subprocess.Popen([shutil.which('sleep'), '30'])
        try:
            proc = Path('/proc') / str(child.pid)
            child_exe = shutil.which('sleep')
            self.assertEqual(tool.sha(proc / 'exe'), tool.sha(child_exe))
            lib = next(line.split(maxsplit=5)[-1] for line in (proc/'maps').read_text().splitlines()
                       if '/libc.so.' in line and 'r-xp' in line)
            self.assertEqual(tool.collect_libraries(proc, {lib: tool.sha(lib)})[lib]['sha256'],
                             tool.sha(lib))
            with self.assertRaisesRegex(ValueError, 'SHA-256 mismatch'):
                tool.collect_libraries(proc, {lib: '0'*64})
            with self.assertRaisesRegex(ValueError, 'Missing or ambiguous'):
                tool.collect_libraries(proc, {'/missing.so': '0'*64})
            self.assertTrue(tool.start_time(proc))
        finally:
            child.terminate()
            try:
                child.wait(timeout=2)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait(timeout=2)
        self.assertFalse(proc.exists())

    def test_wrong_inode_and_fifo(self):
        with tempfile.TemporaryDirectory() as tmp:
            f = Path(tmp)/'file'
            f.write_text('fixture')
            with self.assertRaisesRegex(ValueError, 'Mapped inode'):
                tool.sha(f, (0, 0))
            pipe = Path(tmp)/'fifo'
            os.mkfifo(pipe)
            with self.assertRaisesRegex(ValueError, 'Not a regular file'):
                tool.sha(pipe)

    def test_docker_guards(self):
        cid = 'a'*64
        image = 'sha256:'+'b'*64
        record = {'Id': cid, 'Image': image, 'State': {'Pid': 123, 'Running': True,
                  'Paused': False, 'Restarting': False, 'OOMKilled': False, 'StartedAt': 'fixture'},
                  'HostConfig': {'NetworkMode':'none', 'Privileged':False, 'PortBindings':{}, 'PidMode':'', 'IpcMode':'private', 'CapDrop':['ALL']},
                  'NetworkSettings': {'Networks':{'none':{}}}, 'Mounts': []}
        expectation = {'image_id': image, 'mounts': []}
        with patch.object(tool, 'command', side_effect=lambda *a: json.dumps([record])
                   if a[2]=='inspect' else 'PID\n123\n'):
            self.assertEqual(tool.docker_state(cid, expectation)[2], 123)
            with self.assertRaisesRegex(ValueError, 'not a container member'):
                tool.docker_state(cid, dict(expectation, host_pid=124))
            with self.assertRaisesRegex(ValueError, 'Mount identity'):
                tool.docker_state(cid, dict(expectation, mounts=[{'source':'/a','destination':'/b'}]))
            with self.assertRaisesRegex(ValueError, 'image ID'):
                tool.docker_state(cid, dict(expectation, image_id='sha256:'+'c'*64))
            record['HostConfig']['NetworkMode'] = 'host'
            with self.assertRaisesRegex(ValueError, 'network none'):
                tool.docker_state(cid, expectation)

    def test_reports_manifest_failure_and_refuses_overwrite(self):
        with tempfile.TemporaryDirectory() as tmp:
            manifest, out = (Path(tmp)/name for name in ('manifest.json','result.json'))
            manifest.write_text('{"schema":1}')
            args = ['--manifest', str(manifest), '--output', str(out), '--manifest-sha256']
            self.assertEqual(tool.main(args+['0'*64]), 1)
            report = json.loads(out.read_text())
            self.assertEqual(report['snapshot'], 'FAIL')
            self.assertEqual(report['e1'], 'NOT TESTED')
            self.assertIn('Manifest SHA-256 mismatch', report['error'])
            with self.assertRaises(FileExistsError):
                tool.main(args+[hashlib.sha256(manifest.read_bytes()).hexdigest()])

    def test_docker_timeout_report(self):
        with tempfile.TemporaryDirectory() as tmp:
            manifest = Path(tmp)/'manifest.json'
            out = Path(tmp)/'result.json'
            manifest.write_text('{"schema":1}')
            with patch.object(tool, 'inspect', side_effect=subprocess.TimeoutExpired('docker', 8)):
                self.assertEqual(tool.main(['--manifest',str(manifest),'--output',str(out),
                    '--manifest-sha256',tool.sha(manifest)]),1)
            self.assertIn('timed out', json.loads(out.read_text())['error'])


if __name__ == '__main__':
    unittest.main()
