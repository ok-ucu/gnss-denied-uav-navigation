"""Offline tests for stop orchestration with simulated Docker calls."""
import json
from pathlib import Path
import subprocess
import tempfile
import unittest

import dataflash
import sitl_stop
from test_e1_gate import build_log, row
from test_sitl_evidence import trace_row

FCU_ID = 'f' * 64
PARAMS = {'VISO_TYPE': 1.0, 'LOG_DISARMED': 1.0}
TARGET_US = 50_000_000


def analyze(data, stop_attestation=None):
    expected, origin = dataflash.merge_parm_files(['VISO_TYPE 1\nLOG_DISARMED 1\n'])
    return dataflash.analyze(data, expected, origin, {0}, min_span_s=48,
                             stop_attestation=stop_attestation)


def cut_log(*, dsf_us=61_000_000, dropped=0, garbage=False):
    """60 s log, a DSF sample at dsf_us, then a final record cut like a SITL stop."""
    data = build_log(PARAMS, extra=row('DSF', dsf_us, dropped))
    if garbage:
        data = data[:400] + b'\x00\x01' + data[400:]
    return data + row('TICK', 62_000_000)[:5]


class Helpers(unittest.TestCase):
    def test_fcu_from_records(self):
        rows = [{'Id': 'a', 'Config': {'Labels': {'com.docker.compose.service': 'physics'}}},
                {'Id': 'b', 'Config': {'Labels': {'com.docker.compose.service': 'fcu'}}}]
        self.assertEqual(sitl_stop.fcu_from_records(rows), 'b')
        with self.assertRaises(ValueError):
            sitl_stop.fcu_from_records(rows[:1])

CHECKS_END_NS = 5_000


class FakeDocker:
    """Scripted docker CLI: running FCU, stops on 'docker stop'."""
    def __init__(self, run_dir, *, exit_code=0, marker='Logger drained on exit: 512 bytes\nExitting\n', grow=None, mount=None, service='fcu'):
        self.calls, self.running = [], True
        self.run_dir, self.exit_code, self.marker, self.grow = run_dir, exit_code, marker, grow
        self.mount, self.service = mount or str(run_dir), service
        self.stop_error = None

    def __call__(self, cmd, **kwargs):
        self.calls.append(cmd)
        if cmd[1] == 'inspect':
            state = dict(Running=self.running, Pid=123 if self.running else 0,
                         ExitCode=0 if self.running else self.exit_code, OOMKilled=False,
                         StartedAt='start', FinishedAt='later')
            row = {'Id': FCU_ID, 'State': state,
                   'Config': {'Labels': {'com.docker.compose.service': self.service}},
                   'Mounts': [{'Type': 'bind', 'Destination': '/run/integration', 'Source': self.mount}]}
            return subprocess.CompletedProcess(cmd, 0, json.dumps([row]), '')
        if cmd[1] == 'stop':
            if self.stop_error:
                raise self.stop_error
            self.running = False
            return subprocess.CompletedProcess(cmd, 0, FCU_ID, '')
        if cmd[1] == 'logs':
            return subprocess.CompletedProcess(cmd, 0, 'boot\n', self.marker)
        raise AssertionError(cmd)


class StopProtocol(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.run_dir = Path(self.tmp.name)
        self.logs = self.run_dir / 'state/fcu/logs'
        self.logs.mkdir(parents=True)
        (self.run_dir / 'evidence').mkdir()

    def tearDown(self):
        self.tmp.cleanup()

    def stop(self, docker, *, max_drain_s=10, **kw):
        clock = iter(range(0, 1000))
        sleeps = []

        def sleep(_):
            sleeps.append(1)
            if docker.grow:
                docker.grow(len(sleeps))
        report = sitl_stop.stop_sitl(FCU_ID, self.run_dir, self.run_dir / 'evidence',
                                     checks_ended_ns=CHECKS_END_NS, max_drain_s=max_drain_s,
                                     run=docker, clock=lambda: next(clock), sleep=sleep, **kw)
        return report, sleeps

    def trace(self, *rows):
        with (self.run_dir / 'evidence/applied.csv').open('ab') as out:
            for host_ns, micros in rows:
                out.write(trace_row(host_ns, micros))

    def test_waits_for_log_to_cover_checks_end_then_stops(self):
        path = self.logs / '00000001.BIN'
        path.write_bytes(build_log(PARAMS, span_s=20))  # FCU at ~23 s < 50 s target
        self.trace((CHECKS_END_NS - 1, 49_000_000))     # before the checks end: not the target

        def grow(step):
            if step == 1:
                self.trace((CHECKS_END_NS + 7, TARGET_US))
            if step == 3:
                path.write_bytes(cut_log())  # complete records + DSF reach 61 s
        docker = FakeDocker(self.run_dir, grow=grow)
        report, sleeps = self.stop(docker)
        self.assertEqual(len(sleeps), 3)
        self.assertEqual(report['coverage'], 'PASS')
        self.assertEqual(report['target_time_us'], 50_000_000)
        self.assertEqual(report['stop'], 'GRACEFUL')
        stop_calls = [c for c in docker.calls if c[1] == 'stop']
        self.assertEqual(stop_calls, [['docker', 'stop', '--time', '30', FCU_ID]])
        self.assertLess(docker.calls.index(stop_calls[0]),
                        max(i for i, c in enumerate(docker.calls) if c[1] == 'logs'))
        saved = json.loads((self.run_dir / 'evidence/SITL_STOP.json').read_text())
        self.assertEqual(saved['stop'], 'GRACEFUL')
        self.assertEqual(saved['container_id'], FCU_ID)
        self.assertEqual(saved['log_name'], path.name)
        self.assertEqual({key: saved[key] for key in ('log_size', 'log_sha256')},
                         dataflash.bin_identity(path.read_bytes()))
        self.assertEqual(analyze(path.read_bytes(), saved)['checks']['log_parsed'], 'FAIL')

    def test_drain_timeout_still_stops_and_reports_not_tested(self):
        (self.logs / '00000001.BIN').write_bytes(build_log(PARAMS, span_s=20))
        self.trace((CHECKS_END_NS, TARGET_US))
        docker = FakeDocker(self.run_dir)
        report, _ = self.stop(docker, max_drain_s=3)
        self.assertEqual(report['coverage'], 'NOT TESTED')
        self.assertTrue(any(c[1] == 'stop' for c in docker.calls))

    def test_sigkill_is_not_graceful(self):
        (self.logs / '00000001.BIN').write_bytes(cut_log())
        self.trace((CHECKS_END_NS, TARGET_US))
        report, _ = self.stop(FakeDocker(self.run_dir, exit_code=137, marker=''))
        self.assertEqual(report['coverage'], 'PASS')
        self.assertEqual(report['stop'], 'NOT GRACEFUL')
        self.assertEqual(analyze(cut_log(), report)['checks']['log_parsed'], 'FAIL')

    def test_missing_trace_is_not_tested_never_a_wall_clock_guess(self):
        (self.logs / '00000001.BIN').write_bytes(cut_log())
        docker = FakeDocker(self.run_dir)
        report, _ = self.stop(docker, max_drain_s=2)
        self.assertEqual(report['coverage'], 'NOT TESTED')
        self.assertIsNone(report['target_time_us'])
        self.assertIn('no FCU trace row', report['drain_error'])
        self.assertEqual(analyze(cut_log(), report)['checks']['log_parsed'], 'FAIL')

    def test_interrupt_during_drain_stops_then_reraises(self):
        (self.logs / '00000001.BIN').write_bytes(build_log(PARAMS, span_s=20))
        self.trace((CHECKS_END_NS, TARGET_US))
        docker = FakeDocker(self.run_dir)

        def interrupt():
            raise KeyboardInterrupt('SIGTERM')
        docker.grow = lambda step: interrupt()
        with self.assertRaises(KeyboardInterrupt):
            self.stop(docker)
        self.assertTrue(any(c[1] == 'stop' for c in docker.calls))
        saved = json.loads((self.run_dir / 'evidence/SITL_STOP.json').read_text())
        self.assertEqual(saved['coverage'], 'NOT TESTED')
        self.assertIn('interrupted', saved['drain_error'])

    def test_commands_are_audited(self):
        (self.logs / '00000001.BIN').write_bytes(cut_log())
        self.trace((CHECKS_END_NS, TARGET_US))
        self.stop(FakeDocker(self.run_dir))
        rows = [json.loads(line) for line in
                (self.run_dir / 'evidence/sitl-stop-commands.jsonl').read_text().splitlines()]
        self.assertEqual([r['command'][1] for r in rows], ['inspect', 'stop', 'inspect', 'logs'])
        self.assertTrue(all(r['exit'] == 0 for r in rows))

    def test_manual_use_refuses_a_foreign_container(self):
        for docker in (FakeDocker(self.run_dir, mount='/elsewhere'), FakeDocker(self.run_dir, service='physics')):
            with self.subTest(mount=docker.mount, service=docker.service):
                with self.assertRaises(ValueError):
                    self.stop(docker, require_owner=True)
                self.assertFalse(any(c[1] == 'stop' for c in docker.calls))

    def test_missing_log_still_stops(self):
        self.trace((CHECKS_END_NS, TARGET_US))
        docker = FakeDocker(self.run_dir)
        report, _ = self.stop(docker, max_drain_s=2)
        self.assertEqual(report['coverage'], 'NOT TESTED')
        self.assertIn('found 0', report['drain_error'])
        self.assertTrue(any(c[1] == 'stop' for c in docker.calls))

    def test_failed_or_interrupted_docker_stop_is_still_attested(self):
        (self.logs / '00000001.BIN').write_bytes(cut_log())
        self.trace((CHECKS_END_NS, TARGET_US))
        for error, raised in ((FileNotFoundError('docker'), None), (KeyboardInterrupt('SIGTERM'), KeyboardInterrupt)):
            with self.subTest(error=type(error).__name__):
                (self.run_dir / 'evidence/SITL_STOP.json').unlink(missing_ok=True)
                docker = FakeDocker(self.run_dir)
                docker.stop_error = error
                if raised:
                    with self.assertRaises(raised):
                        self.stop(docker)
                else:
                    self.stop(docker)
                saved = json.loads((self.run_dir / 'evidence/SITL_STOP.json').read_text())
                self.assertEqual(saved['stop'], 'NOT GRACEFUL')
                self.assertNotEqual(saved['docker_stop_exit'], 0)

    def test_no_drain_when_checks_did_not_complete(self):
        (self.logs / '00000001.BIN').write_bytes(build_log(PARAMS, span_s=20))
        self.trace((CHECKS_END_NS, TARGET_US))
        docker = FakeDocker(self.run_dir)
        report, sleeps = self.stop(docker, drain=False)
        self.assertEqual(sleeps, [])
        self.assertEqual(report['coverage'], 'NOT TESTED')
        self.assertIn('drain skipped', report['drain_error'])
        self.assertTrue(any(c[1] == 'stop' for c in docker.calls))

    def test_stalled_fcu_ends_the_drain_early(self):
        (self.logs / '00000001.BIN').write_bytes(build_log(PARAMS, span_s=20))
        self.trace((CHECKS_END_NS, TARGET_US))
        clock = iter(range(0, 10_000, 10))
        coverage = sitl_stop.wait_for_coverage(self.run_dir, CHECKS_END_NS, 900, clock=lambda: next(clock),
                                               sleep=lambda _: None, stall_s=60)
        self.assertEqual(coverage['status'], 'NOT TESTED')
        self.assertIn('stopped growing', coverage['error'])
        self.assertLess(coverage['waited_s'], 120)

    def test_manual_stop_requires_successful_ownership_inspect(self):
        for output, code in (('', 1), ('[]', 0), ('malformed', 0)):
            with self.subTest(output=output, code=code):
                calls = []

                def docker(cmd, **kwargs):
                    calls.append(cmd[1])
                    return subprocess.CompletedProcess(cmd, code, output, 'unavailable')

                with self.assertRaisesRegex(ValueError, 'Cannot confirm FCU ownership'):
                    sitl_stop.stop_sitl(FCU_ID, self.run_dir, self.run_dir / 'evidence',
                                        require_owner=True, run=docker)
                self.assertEqual(calls, ['inspect'])

    def test_logs_error_cannot_supply_success_marker(self):
        class FailedLogs(FakeDocker):
            def __call__(self, cmd, **kwargs):
                reply = super().__call__(cmd, **kwargs)
                if cmd[1] == 'logs':
                    reply.returncode = 1
                return reply

        (self.logs / '00000001.BIN').write_bytes(build_log(PARAMS, extra=row('DSF', 61_000_000, 0)))
        self.trace((CHECKS_END_NS, TARGET_US))
        report, _ = self.stop(FailedLogs(self.run_dir))
        self.assertEqual(report['stop'], 'NOT GRACEFUL')
        self.assertNotIn('log_sha256', report)

    def test_rejects_short_id(self):
        with self.assertRaises(ValueError):
            sitl_stop.stop_sitl('abc', self.run_dir, self.run_dir / 'evidence')



class StopOwnedInterruption(unittest.TestCase):
    """An interruption inside the SITL protocol must not cancel the owned stop."""
    def test_owned_containers_are_stopped_before_the_interrupt_propagates(self):
        import sys as _sys
        _sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
        from unittest.mock import patch
        from linux_gpu import run_source_runtime as runtime

        def row(name, digit):
            return {'Id': digit * 64, 'Name': '/' + name, 'Created': 'c', 'Image': 'sha256:' + digit * 64,
                    'Config': {'Labels': {'com.docker.compose.project': 'p'}},
                    'HostConfig': {'RestartPolicy': {'Name': 'no'}},
                    'State': {'Running': False, 'Paused': False, 'Restarting': False, 'Pid': 0}}
        records = [row('phys', 'a'), row('fcu', 'b')]

        class Docker:
            def verify(self, identity, until_ns):
                return next(r for r in records if r['Id'] == identity.full_id)

            def stop(self, identity, until_ns):
                raise AssertionError('fallback not expected')
        calls = []

        def call(cmd, label, timeout=30):
            calls.append(cmd)

        def before_stop(_records, _drain):
            raise KeyboardInterrupt('SIGTERM')
        with tempfile.TemporaryDirectory() as tmp, patch.object(runtime, 'DockerByIdentity', Docker):
            with self.assertRaises(KeyboardInterrupt):
                runtime.stop_owned(['phys', 'fcu'], 'p', Path(tmp), call, records, before_stop=before_stop)
            self.assertTrue((Path(tmp) / 'source-owned-final.json').exists())
        stops = [c[-1] for c in calls if c[1] == 'stop']
        self.assertEqual(stops, ['b' * 64, 'a' * 64])
        # With `interrupts` the caller re-raises after its own bookkeeping.
        calls.clear()
        pending = []
        with tempfile.TemporaryDirectory() as tmp, patch.object(runtime, 'DockerByIdentity', Docker):
            errors = runtime.stop_owned(['phys', 'fcu'], 'p', Path(tmp), call, records,
                                        before_stop=before_stop, interrupts=pending)
        self.assertEqual([type(e) for e in pending], [KeyboardInterrupt])
        self.assertTrue(any('interrupted' in e for e in errors))
        self.assertEqual([c[-1] for c in calls if c[1] == 'stop'], ['b' * 64, 'a' * 64])

    def test_interrupt_during_one_owned_stop_still_stops_the_rest(self):
        import sys as _sys
        _sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
        from unittest.mock import patch
        from linux_gpu import run_source_runtime as runtime

        def row(name, digit):
            return {'Id': digit * 64, 'Name': '/' + name, 'Created': 'c', 'Image': 'sha256:' + digit * 64,
                    'Config': {'Labels': {'com.docker.compose.project': 'p'}},
                    'HostConfig': {'RestartPolicy': {'Name': 'no'}},
                    'State': {'Running': False, 'Paused': False, 'Restarting': False, 'Pid': 0}}
        records = [row('phys', 'a'), row('fcu', 'b')]
        fallback = []

        class Docker:
            def verify(self, identity, until_ns):
                return next(r for r in records if r['Id'] == identity.full_id)

            def stop(self, identity, until_ns):
                fallback.append(identity.full_id)
        calls = []

        def call(cmd, label, timeout=30):
            calls.append(cmd)
            if cmd[1] == 'stop' and cmd[-1] == 'b' * 64:
                raise KeyboardInterrupt('SIGTERM')
        with tempfile.TemporaryDirectory() as tmp, patch.object(runtime, 'DockerByIdentity', Docker):
            with self.assertRaises(KeyboardInterrupt):
                runtime.stop_owned(['phys', 'fcu'], 'p', Path(tmp), call, records)
        self.assertEqual([c[-1] for c in calls if c[1] == 'stop'], ['b' * 64, 'a' * 64])
        self.assertEqual(fallback, ['b' * 64])

    def test_interrupt_while_collecting_logs_still_stops_without_drain(self):
        import sys as _sys
        _sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
        from unittest.mock import patch
        from linux_gpu import run_source_runtime as runtime

        def row(name, digit):
            return {'Id': digit * 64, 'Name': '/' + name, 'Created': 'c', 'Image': 'sha256:' + digit * 64,
                    'Config': {'Labels': {'com.docker.compose.project': 'p'}},
                    'HostConfig': {'RestartPolicy': {'Name': 'no'}},
                    'State': {'Running': False, 'Paused': False, 'Restarting': False, 'Pid': 0}}
        records = [row('phys', 'a'), row('fcu', 'b')]

        class Docker:
            def verify(self, identity, until_ns):
                return next(r for r in records if r['Id'] == identity.full_id)

            def stop(self, identity, until_ns):
                raise AssertionError('fallback not expected')
        calls, drains = [], []

        def call(cmd, label, timeout=30):
            calls.append(cmd)
            if cmd[1] == 'logs':
                raise KeyboardInterrupt('SIGTERM')
        with tempfile.TemporaryDirectory() as tmp, patch.object(runtime, 'DockerByIdentity', Docker):
            with self.assertRaises(KeyboardInterrupt):
                runtime.stop_owned(['phys', 'fcu'], 'p', Path(tmp), call, records,
                                   before_stop=lambda _r, drain: drains.append(drain))
        self.assertEqual(drains, [False])
        self.assertEqual(len([c for c in calls if c[1] == 'logs']), 1)
        self.assertEqual([c[-1] for c in calls if c[1] == 'stop'], ['b' * 64, 'a' * 64])


if __name__ == '__main__':
    unittest.main()
