"""Offline tests for the AMD64-R1 E3 clock-only gate. Never starts Docker."""
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import run_e1_gate as gate
import run_e3_r1 as e3

HERE = Path(__file__).resolve().parent
MANIFEST = HERE / 'AMD64_R1_MANIFEST.json'
DIGEST = hashlib.sha256(MANIFEST.read_bytes()).hexdigest()
RUN = Path('/srv/repo/integration/linux_gpu_runs/20261208-e3a')
PLAN = dict(run_id='20261208-e3a', overlay='/srv/repo/integration/linux_gpu_runs/cand/overlay',
            names={k: 'gnss-p1-%s-20261208-e3a' % k for k in e3.SERVICES},
            volumes={'/var/lib/phase1-guard': 'gnss-p1-guard-20261208-e3a',
                     '/var/lib/phase1-control': 'gnss-p1-control-20261208-e3a'})


def manifest():
    return gate.load_manifest(MANIFEST, DIGEST)


def transport_row(m):
    return dict(Image=m['images']['transport'], State=dict(Running=True),
                HostConfig=dict(NetworkMode='container:' + 'p' * 64, RestartPolicy=dict(Name='no')),
                Mounts=[dict(Type='bind', Source=str(gate.INTEGRATION), Destination='/opt/integration', RW=False),
                        dict(Type='bind', Source=str(RUN), Destination='/run/integration', RW=True),
                        dict(Type='bind', Source=PLAN['overlay'], Destination='/tmp/patch_install', RW=False),
                        dict(Type='volume', Name='gnss-p1-guard-20261208-e3a', Destination='/var/lib/phase1-guard', RW=True),
                        dict(Type='volume', Name='gnss-p1-control-20261208-e3a', Destination='/var/lib/phase1-control', RW=True)])


def clock_result(**override):
    result = dict(clock_mapping_verified=True, clock_latched=False, mapping_reason='ok', anchors_validated=3000,
                  fcu_brackets=290, probe=dict(labels=600, accepted=590, stale=2, refused=0,
                                               max_uncertainty_ns=11_000_000, max_anchor_age_ns=80_000_000),
                  fcu_egress=dict(TIMESYNC_PROBE=600, PARAM_REQUEST_READ=16, REQUEST_MESSAGE_SYSTEM_TIME=300,
                                  MAVROS_TIMESYNC=600),
                  vision_received=0, vision_sent_to_fcu=0, heartbeat=60, armed_samples=0)
    result.update(override)
    return result


class TransportIsolationTests(unittest.TestCase):
    def test_clean_transport(self):
        self.assertEqual(e3.check_transport(transport_row(manifest()), 'p' * 64, PLAN, manifest(), RUN), [])

    def test_violations(self):
        cases = {
            'image': lambda r: r.update(Image='sha256:' + '0' * 64),
            'netns': lambda r: r['HostConfig'].update(NetworkMode='bridge'),
            'ports': lambda r: r['HostConfig'].update(PortBindings={'14890/udp': [{}]}),
            'gpu': lambda r: r['HostConfig'].update(DeviceRequests=[dict(Count=1)]),
            'overlay rw': lambda r: r['Mounts'][2].update(RW=True),
            'foreign volume': lambda r: r['Mounts'][3].update(Name='shared-guard'),
            'extra mount': lambda r: r['Mounts'].append(dict(Type='bind', Source='/var/run/docker.sock',
                                                             Destination='/var/run/docker.sock', RW=True)),
        }
        for label, mutate in cases.items():
            row = transport_row(manifest())
            mutate(row)
            with self.subTest(label):
                self.assertTrue(e3.check_transport(row, 'p' * 64, PLAN, manifest(), RUN))


class OverlayTests(unittest.TestCase):
    LIB = '/tmp/patch_install/gnss_mavros_time_patch/lib/libgnss_mavros_time_patch.so'

    def text(self, sha=None, inode='42', maps=True):
        sha = sha or manifest()['overlay']['binary_sha256']
        lines = ['MAP 42 ' + self.LIB] if maps else []
        return '\n'.join(lines + ['FILE %s %s %s' % (sha, inode, self.LIB)]) + '\n'

    def test_overlay(self):
        expected = manifest()['overlay']['binary_sha256']
        self.assertEqual(e3.check_overlay(self.text(), expected), [])
        self.assertTrue(e3.check_overlay(self.text(sha='0' * 64), expected))
        self.assertTrue(e3.check_overlay(self.text(inode='43'), expected))
        self.assertTrue(e3.check_overlay(self.text(maps=False), expected))
        self.assertTrue(e3.check_overlay('MAP 42 ' + self.LIB + '\n', expected))

    def test_probe_command_targets_mavros_maps(self):
        self.assertIn('/proc/$pid/maps', e3.OVERLAY_PROBE)
        self.assertIn('libgnss_mavros_time_patch\\.so', e3.OVERLAY_PROBE)


class ClockCriteriaTests(unittest.TestCase):
    def test_main_window(self):
        self.assertEqual(e3.clock_window_status(clock_result(), 60)[0], 'PASS')
        for override in (dict(clock_mapping_verified=False), dict(clock_latched=True), dict(anchors_validated=2),
                         dict(fcu_brackets=9),
                         dict(probe=dict(labels=600, accepted=50, stale=0, refused=0,
                                         max_uncertainty_ns=1, max_anchor_age_ns=1)),
                         dict(probe=dict(labels=600, accepted=500, stale=30, refused=0,
                                         max_uncertainty_ns=1, max_anchor_age_ns=1)),
                         dict(probe=dict(labels=600, accepted=590, stale=0, refused=0,
                                         max_uncertainty_ns=21_000_000, max_anchor_age_ns=1)),
                         dict(probe=dict(labels=600, accepted=590, stale=0, refused=0,
                                         max_uncertainty_ns=1, max_anchor_age_ns=None))):
            with self.subTest(override=override):
                self.assertEqual(e3.clock_window_status(clock_result(**override), 60)[0], 'FAIL')
        self.assertEqual(e3.clock_window_status(None, 60)[0], 'NOT TESTED')

    def sockets(self, n=6, override=None):
        row = {5760: 1, 5762: 0, 5763: 0}
        row.update(override or {})
        return [dict(row) for _ in range(n)]

    def test_interlock(self):
        results = dict(main=clock_result(), reset=clock_result(), post=clock_result())
        self.assertEqual(e3.interlock_status(results, self.sockets(), 50)[0], 'PASS')
        bad = dict(results, reset=clock_result(fcu_egress=dict(MAVROS_VISION_POSITION_ESTIMATE=1)))
        self.assertEqual(e3.interlock_status(bad, self.sockets(), 50)[0], 'FAIL')
        bad = dict(results, main=clock_result(vision_received=2))
        self.assertEqual(e3.interlock_status(bad, self.sockets(), 50)[0], 'FAIL')
        bad = dict(results, main=clock_result(fcu_egress=dict(TIMESYNC_PROBE=1)))
        self.assertEqual(e3.interlock_status(bad, self.sockets(), 50)[0], 'FAIL')
        self.assertEqual(e3.interlock_status(results, self.sockets(), 3)[0], 'FAIL')
        self.assertEqual(e3.interlock_status(results, self.sockets(override={5762: 1}), 50)[0], 'FAIL')
        self.assertEqual(e3.interlock_status(results, self.sockets(override={5760: 2}), 50)[0], 'FAIL')
        self.assertEqual(e3.interlock_status(results, [], 50)[0], 'NOT TESTED')
        self.assertEqual(e3.interlock_status(dict(results, post=None), self.sockets(), 50)[0], 'NOT TESTED')

    def test_reset(self):
        latched = clock_result(clock_latched=True, mapping_reason='physics clock reset or unordered applied anchors')
        self.assertEqual(e3.reset_status(latched, clock_result())[0], 'PASS')
        self.assertEqual(e3.reset_status(clock_result(), clock_result())[0], 'FAIL')
        self.assertEqual(e3.reset_status(latched, clock_result(clock_mapping_verified=False))[0], 'FAIL')
        self.assertEqual(e3.reset_status(latched, None)[0], 'NOT TESTED')

    def test_disarmed(self):
        ok = dict(main=clock_result(), reset=clock_result(), post=clock_result())
        self.assertEqual(e3.disarmed_status(ok), 'PASS')
        self.assertEqual(e3.disarmed_status(dict(ok, post=clock_result(armed_samples=1))), 'FAIL')
        self.assertEqual(e3.disarmed_status(dict(ok, post=clock_result(heartbeat=0))), 'NOT TESTED')
        self.assertEqual(e3.disarmed_status(dict(ok, post=None)), 'NOT TESTED')

    def test_line_boundary(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'applied.csv'
            path.write_bytes(b'a\nb\npartial')
            self.assertEqual(e3.line_boundary(path), 4)
            path.write_bytes(b'')
            self.assertEqual(e3.line_boundary(path), 0)


class SampleWindowTests(unittest.TestCase):
    """The main-window TCP snapshots stay inside the transport's own FCU link (rog 2026-12-11: the
    sixth snapshot at hold_s fell between the main and reset transports and saw 5760 empty)."""

    class Child:
        def __init__(self, clock, exits_at):
            self.clock, self.exits_at = clock, exits_at

        def poll(self):
            return 0 if self.clock.now >= self.exits_at else None

    class Clock:
        now = 0.0

        def __call__(self):
            return self.now

        def sleep(self, seconds):
            self.now += seconds

    def sample(self, hold_s, exits_at, start=0.0):
        clock = self.Clock()
        clock.now = start
        child = self.Child(clock, start + exits_at)
        times = []
        taken = e3.sample_window(child, hold_s, lambda i: times.append((i, clock.now)) or {5760: 1},
                                 clock=clock, sleep=clock.sleep)
        return taken, times

    def test_no_sample_at_or_near_the_end_of_the_window(self):
        for hold_s, expected in ((60, 5), (240, 23)):
            with self.subTest(hold_s=hold_s):
                # The transport is still alive at hold_s (it starts after the deadline is set).
                taken, times = self.sample(hold_s, hold_s + 1, start=1000.0)
                self.assertEqual(len(taken), expected)
                self.assertEqual([i for i, _ in times], list(range(1, expected + 1)))
                self.assertTrue(all(t <= 1000.0 + hold_s - e3.SOCKET_MARGIN_S for _, t in times))

    def test_early_transport_exit_stops_sampling(self):
        taken, times = self.sample(60, 25)
        self.assertEqual([t for _, t in times], [10.0, 20.0])
        self.assertEqual(self.sample(60, 0)[0], [])


class DrainAndBindingTests(unittest.TestCase):
    """F-1: E3 binds SITL_STOP.json to its own FCU; F-2: no log drain after a protective failure."""
    CLEAN = {'E3.3_fcu_live_identity': 'PASS', 'E3.4_overlay_runtime_identity': 'PASS'}

    def test_drain_only_after_clean_checks(self):
        sockets = [{5760: 1, 5762: 0, 5763: 0}] * 3
        self.assertTrue(e3.drain_allowed(self.CLEAN, sockets))
        cases = {
            'E3.3 FAIL': (dict(self.CLEAN, **{'E3.3_fcu_live_identity': 'FAIL'}), sockets),
            'E3.4 FAIL': (dict(self.CLEAN, **{'E3.4_overlay_runtime_identity': 'FAIL'}), sockets),
            'E3.4 NOT TESTED': (dict(self.CLEAN, **{'E3.4_overlay_runtime_identity': 'NOT TESTED'}), sockets),
            'no snapshots': (self.CLEAN, []),
            'unobserved snapshot': (self.CLEAN, sockets + [None]),
            'foreign 5762': (self.CLEAN, sockets + [{5760: 1, 5762: 1, 5763: 0}]),
            'second 5760 client': (self.CLEAN, sockets + [{5760: 2, 5762: 0, 5763: 0}]),
        }
        for label, (criteria, snaps) in cases.items():
            with self.subTest(label):
                self.assertFalse(e3.drain_allowed(criteria, snaps))

    def test_execute_binds_its_fcu_and_stops_without_drain_after_failure(self):
        m = manifest()
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp) / PLAN['run_id']
            for sub in ('evidence', 'artifacts', 'state/fcu'):
                (run / sub).mkdir(parents=True)
            plan = dict(PLAN, project='gnss-p1-e3-' + PLAN['run_id'], network='gnss-p1-e3-net')
            ids = {'physics': 'a' * 64, 'fcu': 'b' * 64, 'transport': 'c' * 64}

            def rows():
                labels = json.loads((run / 'e3-owner.compose.json').read_text())
                return [dict(Id=ids[k], Created='2026-12-10T00:00:00Z', Name='/' + plan['names'][k],
                             Image=m['images'][k], HostConfig=dict(RestartPolicy=dict(Name='no')),
                             Config=dict(Labels={**labels['services'][k]['labels'],
                                                 'com.docker.compose.project': plan['project'],
                                                 'com.docker.compose.service': k}),
                             Mounts=[dict(Type='bind', Source=str(run), Destination='/run/integration', RW=True)])
                        for k in e3.SERVICES]

            def fake_run(cmd, stdout=None, stderr=None, **kw):
                code, out = 0, ''
                if cmd[1:3] in (['container', 'inspect'], ['network', 'inspect']) and stdout is None:
                    code = 1  # nothing pre-existing
                elif cmd[1:3] == ['image', 'inspect']:
                    out = json.dumps([dict(Os='linux', Architecture='amd64')] * 3)
                elif cmd[1:3] == ['inspect', '--type']:
                    out = json.dumps(rows())
                elif cmd[1:3] == ['network', 'inspect']:
                    code = 1  # protective stop right after ownership
                if stdout is not None:
                    stdout.write(out)
                return gate.subprocess.CompletedProcess(cmd, code, out, '')

            with patch.object(e3.subprocess, 'run', side_effect=fake_run), \
                 patch('linux_gpu.run_source_runtime.stop_owned', return_value=[]) as stop:
                status, _ = e3.execute(run, plan, m, None, {}, 60)
            report = json.loads((run / 'E3_RESULT.json').read_text())
        self.assertNotEqual(status, 'PASS')
        self.assertEqual(report['expected_fcu_id'], ids['fcu'])
        self.assertEqual(stop.call_count, 1)
        self.assertIs(stop.call_args.kwargs['drain'], False)


class AdmissionTests(unittest.TestCase):
    ARGS = ['--run-id', '20261208-e3a', '--manifest-sha256', DIGEST, '--runtime-candidate', '/nonexistent.json']

    def test_execute_without_approval_is_not_blocked_by_admission(self):
        # Team decision 2026-12-08: no approval file is required to run.
        with patch.object(gate, 'git_identity', return_value=dict(commit='a' * 40, tree='t', branch='b')), \
             patch.object(e3.sys, 'platform', 'linux'), \
             patch('linux_gpu.run_source_runtime.check_host_egl_vendor'), \
             patch('runtime_candidate.load_candidate', return_value={}), \
             patch.object(e3, 'prepare', side_effect=gate.Blocked('stop after admission')) as prepare, \
             patch.object(e3.subprocess, 'run') as run:
            self.assertEqual(e3.main(self.ARGS + ['--execute']), 2)
        prepare.assert_called_once()
        self.assertIsNone(prepare.call_args.args[-1])
        run.assert_not_called()

    def approval(self, tmp, **override):
        record = dict(scope='E3', profile='AMD64-R1', commit='a' * 40, manifest_sha256=DIGEST,
                      approved_by='Owner', reviewed_by='Reviewer', reference='DEC-3', valid_until='2099-12-31',
                      max_runs=6, e1_reference='E1 PASS run', e2_reference='E2 PASS series')
        record.update(override)
        path = Path(tmp) / 'a.json'
        path.write_text(json.dumps(record))
        return gate.check_approval(path, commit='a' * 40, manifest_sha=DIGEST, scope='E3')

    def test_prerequisites(self):
        with tempfile.TemporaryDirectory() as tmp:
            e3.check_prerequisites(self.approval(tmp))
            for missing in ('e1_reference', 'e2_reference'):
                with self.subTest(missing), self.assertRaises(gate.Blocked):
                    e3.check_prerequisites(self.approval(tmp, **{missing: ''}))
            with self.assertRaises(gate.Blocked):
                self.approval(tmp, scope='E2')

    def test_run_id_and_hold(self):
        self.assertEqual(e3.validate_run_id('20261208-e3a'), '20261208-e3a')
        with self.assertRaises(ValueError):
            e3.validate_run_id('20261208-e2a')
        with self.assertRaises(SystemExit):
            e3.main(self.ARGS + ['--hold-s', '30'])

    def test_prepare_adds_clock_epoch_and_transport(self):
        m = manifest()
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp) / '20261208-e3a'
            (run / 'artifacts').mkdir(parents=True)

            def fake_prepare(run_id, manifest, candidate, path, approval_sha):
                (run / 'artifacts/run_identity.json').write_text(json.dumps(dict(run_id=run_id)))
                (run / 'E1_PLAN.json').write_text('{}')
                return run, dict(run_id=run_id, names={})
            with patch.object(gate, 'prepare', side_effect=fake_prepare):
                _, plan = e3.prepare('20261208-e3a', m, dict(overlay='/o'), Path('/c.json'), 'sha')
            identity = json.loads((run / 'artifacts/run_identity.json').read_text())
            self.assertIn('clock_epoch', identity)
            self.assertFalse((run / 'E1_PLAN.json').exists())
            self.assertEqual(set(plan['names']), set(e3.SERVICES))
            self.assertEqual(json.loads((run / 'E3_PLAN.json').read_text())['stage'], 'E3')


if __name__ == '__main__':
    unittest.main()
