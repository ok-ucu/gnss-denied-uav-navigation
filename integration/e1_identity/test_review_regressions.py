"""Targeted regressions for independent review a40819ae7."""
import json
import os
from pathlib import Path
import socket
import stat
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

import inspect_identity as tool
import test_container


class ReviewRegressions(unittest.TestCase):
    def test_socket_in_read_only_bind_rejected(self):
        with tempfile.TemporaryDirectory() as tmp, socket.socket(socket.AF_UNIX) as sock:
            sock.bind(str(Path(tmp) / 'socket'))
            with self.assertRaisesRegex(ValueError, 'Unsupported bind entry'):
                tool.check_bind_source(tmp)

    def test_final_network_and_parameter_changes_rejected_independently(self):
        for changed in ('network', 'parameter'):
            with self.subTest(changed=changed), tempfile.TemporaryDirectory() as tmp:
                root = Path(tmp)
                proc = root / '123'
                (proc / 'net').mkdir(parents=True)
                (proc / 'net/dev').write_text('header\nheader\n lo: 0\n')
                (proc / 'cmdline').write_bytes(b'program\0--defaults\0/a.parm\0')
                (proc / 'mountinfo').touch()
                cid = 'a' * 64
                (proc / 'cgroup').write_text(f'0::/system.slice/docker-{cid}.scope\n')
                parameter = proc / 'root/a.parm'
                parameter.parent.mkdir()
                parameter.write_text('initial')
                executable = proc / 'exe'
                executable.write_text('synthetic executable')
                expected = dict(source_commit='a' * 40, source_tree='b' * 40,
                                container_id=cid, image_id='sha256:' + 'b' * 64, mounts=[],
                                exe_sha256=tool.sha(executable), libraries={},
                                parameter_files=[dict(path='/a.parm', sha256=tool.sha(parameter))])
                state = 123, 'fixture', 123, []

                def docker_state(*_):
                    if docker.call_count == 2:
                        if changed == 'network':
                            (proc / 'net/dev').write_text('header\nheader\n lo: 0\n eth0: 0\n')
                        else:
                            parameter.write_text('changed')
                    return state

                with patch.object(tool, 'Path', side_effect=lambda path: root if path == '/proc' else Path(path)), \
                     patch.object(tool, 'start_time', return_value='123'), \
                     patch.object(tool, 'command', side_effect=['a' * 40 + ' ' + 'b' * 40, '']), \
                     patch.object(tool, 'docker_state', side_effect=docker_state) as docker:
                    pattern = 'non-loopback' if changed == 'network' else 'Parameter file changed'
                    with self.assertRaisesRegex(ValueError, pattern):
                        tool.inspect(expected, {})

    def test_fifo_returns_complete_failure_json(self):
        with tempfile.TemporaryDirectory() as tmp:
            fifo = Path(tmp) / 'manifest.fifo'
            output = Path(tmp) / 'result.json'
            os.mkfifo(fifo)
            run = subprocess.run([sys.executable, '-B', tool.__file__, '--manifest', str(fifo),
                                  '--manifest-sha256', '0' * 64, '--output', str(output)], timeout=2)
            self.assertEqual(run.returncode, 1)
            report = json.loads(output.read_text())
            self.assertEqual(report['snapshot'], 'FAIL')
            self.assertEqual(report['e1'], 'NOT TESTED')
            self.assertIn('regular file', report['error'])

    def test_create_response_timeout_reconciles_only_owned_fixture(self):
        cid = 'a' * 64
        calls = []
        ownership = {}

        def docker(*args):
            calls.append(args)
            if args[1] == 'create':
                name = args[args.index('--name') + 1]
                key, value = args[args.index('--label') + 1].split('=')
                ownership.update(Id=cid, Name='/' + name, Config={'Labels': {key: value}})
                raise subprocess.TimeoutExpired(args, 8)
            if args[1] == 'ps':
                return cid + '\n' if ownership else ''
            if args[1:3] == ('container', 'inspect'):
                return json.dumps([ownership])
            if args[1:3] == ('rm', '-f'):
                self.assertEqual(args[3], cid)
                ownership.clear()
                return cid
            self.fail(f'Unexpected Docker command: {args}')

        with patch.object(test_container, 'command', side_effect=docker):
            with self.assertRaises(subprocess.TimeoutExpired):
                test_container.run('sha256:' + 'b' * 64)
        self.assertFalse(ownership)
        self.assertEqual([call[1] for call in calls], ['create', 'ps', 'container', 'rm', 'ps'])

    def test_unknown_create_outcome_is_not_cleanup_pass(self):
        with patch.object(test_container, 'command', return_value='') as docker:
            with self.assertRaisesRegex(ValueError, 'cleanup unconfirmed'):
                test_container.cleanup_fixture('fixture', 'org.e1.fixture=token', None)
            docker.assert_called_once()

    def test_local_endpoint_overrides_context_and_checks_proc_identity(self):
        with patch.dict(os.environ, {'DOCKER_HOST': 'tcp://remote:2375', 'DOCKER_CONTEXT': 'remote'}), \
             patch.object(tool.os, 'stat', return_value=type('Socket', (), {'st_mode': stat.S_IFSOCK})()), \
             patch.object(tool.subprocess, 'run') as run:
            tool.command('docker', 'top', 'fixture')
            args, opts = run.call_args
            self.assertEqual(args[0][:3], ('docker', '--host', 'unix:///var/run/docker.sock'))
            self.assertNotIn('DOCKER_HOST', opts['env'])
            self.assertNotIn('DOCKER_CONTEXT', opts['env'])
        with tempfile.TemporaryDirectory() as tmp:
            proc = Path(tmp)
            with self.assertRaises(FileNotFoundError):
                tool.check_cgroup(proc, 'a' * 64)
            (proc / 'cgroup').write_text('0::/docker/' + 'b' * 64 + '\n')
            with self.assertRaisesRegex(ValueError, 'cgroup does not match'):
                tool.check_cgroup(proc, 'a' * 64)
            (proc / 'cgroup').write_text('0::/docker/' + 'a' * 64 + '\n')
            tool.check_cgroup(proc, 'a' * 64)


if __name__ == '__main__':
    unittest.main()
