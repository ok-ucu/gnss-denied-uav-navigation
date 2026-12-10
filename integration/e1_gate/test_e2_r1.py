"""Offline tests for the AMD64-R1 E2 route. Never starts Docker, Gazebo or SITL."""
import copy
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import run_e1_gate as gate
import run_e2_r1 as e2
from test_e1_gate import EXPECTED_TEXTS, build_log, expected, row, write_attestation

HERE = Path(__file__).resolve().parent
MANIFEST = HERE / 'AMD64_R1_MANIFEST.json'
DIGEST = hashlib.sha256(MANIFEST.read_bytes()).hexdigest()


def manifest():
    return gate.load_manifest(MANIFEST, DIGEST)


class CommandTests(unittest.TestCase):
    def test_only_the_third_parameter_file_changes(self):
        text = e2.CAMERA_COMPOSE.read_text()
        v9, r1 = e2.v9_fcu_command(text), e2.r1_fcu_command(text)
        self.assertIn('/opt/phase1/arducopter', v9)
        self.assertEqual(r1, v9.replace(e2.V9_PARAM, e2.R1_PARAM))
        self.assertEqual(e2.defaults_order(r1), [p['path'] for p in manifest()['parameters']['load_order']])
        self.assertEqual(e2.defaults_order(v9)[:2], e2.defaults_order(r1)[:2])

    def test_command_drift_blocks(self):
        with self.assertRaises(gate.Blocked):
            e2.v9_fcu_command('command: []\n')
        with self.assertRaises(gate.Blocked):
            e2.r1_fcu_command("      - 'exec /opt/phase1/arducopter --defaults a,b'\n")

    def test_images_must_match_manifest(self):
        m = manifest()
        command, text = e2.check_inputs(m, m['images']['physics'], m['images']['fcu'])
        self.assertIn(e2.R1_PARAM, command)
        self.assertEqual(hashlib.sha256(text.encode()).hexdigest(), m['parameters']['load_order'][-1]['sha256'])
        retired = 'sha256:8195bb92e1c8b997f046799ed862d154adb56e5733b2a2cdf859fe968dd987d0'
        for images in ((m['images']['physics'], retired), ('gnss-phase1-camera:linux-gpu', m['images']['fcu'])):
            with self.subTest(images=images), self.assertRaises(gate.Blocked):
                e2.check_inputs(m, *images)

    def test_run_id(self):
        self.assertEqual(e2.validate_run_id('20261207-e2a'), '20261207-e2a')
        with self.assertRaises(ValueError):
            e2.validate_run_id('20261207-e1a')


class ResultTests(unittest.TestCase):
    def write(self, tmp, data):
        path = Path(tmp) / 'r.json'
        path.write_text(json.dumps(data))
        return path

    def test_source_checks(self):
        passing = [dict(name=name, status='PASS') for name in sorted(e2.EXPECTED_CHECK_IDS)]
        with tempfile.TemporaryDirectory() as tmp:
            self.assertEqual(e2.source_checks(self.write(tmp, dict(checks=passing)))[0], 'PASS')
            failing = copy.deepcopy(passing)
            failing[5]['status'] = 'FAIL'
            self.assertEqual(e2.source_checks(self.write(tmp, dict(checks=failing)))[0], 'FAIL')
            self.assertEqual(e2.source_checks(self.write(tmp, dict(checks=passing[:61])))[0], 'NOT TESTED')
        self.assertEqual(e2.source_checks('/nonexistent/SOURCE_RESULT.json')[0], 'NOT TESTED')

    def test_duplicate_and_conflicting_criteria(self):
        passing = [dict(name=name, status='PASS') for name in sorted(e2.EXPECTED_CHECK_IDS)]
        for status in ('PASS', 'FAIL'):
            with self.subTest(status=status), tempfile.TemporaryDirectory() as tmp:
                checks = passing[:-1] + [dict(passing[0], status=status)]
                verdict, detail = e2.source_checks(self.write(tmp, dict(checks=checks)))
                self.assertEqual(verdict, 'NOT TESTED')
                self.assertIn('Duplicate criterion', detail)

    def test_unexpected_criterion_cannot_replace_missing_check(self):
        passing = [dict(name=name, status='PASS') for name in sorted(e2.EXPECTED_CHECK_IDS)]
        passing[-1] = dict(name='unexpected_fixture_id', status='PASS')
        with tempfile.TemporaryDirectory() as tmp:
            verdict, detail = e2.source_checks(self.write(tmp, dict(checks=passing)))
            self.assertEqual(verdict, 'NOT TESTED')
            self.assertIn('missing=', detail)
            self.assertIn('unexpected_fixture_id', detail)

    def test_invalid_checks_schema(self):
        cases = (None, [], {}, {'checks': None}, {'checks': {}}, {'checks': 'PASS'},
                 {'checks': [None]}, {'checks': [{}]},
                 {'checks': [{'name': [], 'status': 'PASS'}]},
                 {'checks': [{'name': 'capture_bounds'}]},
                 {'checks': [{'name': 'capture_bounds', 'status': 'OK'}]})
        with tempfile.TemporaryDirectory() as tmp:
            for data in cases:
                with self.subTest(data=data):
                    self.assertEqual(e2.source_checks(self.write(tmp, data))[0], 'NOT TESTED')
            broken = Path(tmp) / 'r.json'
            broken.write_text('{')
            self.assertEqual(e2.source_checks(broken)[0], 'NOT TESTED')

    def test_runtime_status(self):
        with tempfile.TemporaryDirectory() as tmp:
            ok = dict(startup='PASS', vio_source='PASS', cleanup='PASS')
            self.assertEqual(e2.runtime_status(self.write(tmp, ok))[0], 'PASS')
            self.assertEqual(e2.runtime_status(self.write(tmp, dict(ok, vio_source='FAIL')))[0], 'FAIL')
            self.assertEqual(e2.runtime_status(self.write(tmp, dict(ok, cleanup='INCOMPLETE')))[0], 'NOT TESTED')

    def test_runtime_non_object_and_error_with_pass(self):
        with tempfile.TemporaryDirectory() as tmp:
            for data in (None, [], 'PASS'):
                with self.subTest(data=data):
                    self.assertEqual(e2.runtime_status(self.write(tmp, data))[0], 'NOT TESTED')
            contradictory = dict(startup='PASS', vio_source='PASS', cleanup='PASS', error='witness failed')
            status, details = e2.runtime_status(self.write(tmp, contradictory))
            self.assertEqual(status, 'FAIL')
            self.assertEqual(details['error'], 'witness failed')


class ParameterTests(unittest.TestCase):
    def setup_run(self, tmp, log, *, order=None, firmware=None, attested=True):
        m = copy.deepcopy(manifest())
        for item, text in zip(m['parameters']['load_order'], EXPECTED_TEXTS):
            item['sha256'] = hashlib.sha256(text.encode()).hexdigest()
        run = Path(tmp) / '20261207-e2a'
        (run / 'evidence').mkdir(parents=True)
        (run / 'artifacts').mkdir()
        (run / 'state/fcu/logs').mkdir(parents=True)
        (run / 'artifacts/externalnav.parm').write_text(EXPECTED_TEXTS[2])
        if log is not None:
            (run / 'state/fcu/logs/00000001.BIN').write_bytes(log)
        if attested:
            write_attestation(run / 'evidence')
        order = order or [p['path'] for p in m['parameters']['load_order']]
        record = dict(Id='f' * 64, Name='/gnss-gpu-fcu-20261207-e2a', Path='bash',
                      Args=['-lc', 'cd x; exec /opt/phase1/arducopter --defaults ' + ','.join(order) + ' --serial0 tcp:5760'])
        record.update(Created='2026-12-07T00:00:00Z', Image=m['images']['fcu'],
                      Config={'Labels': {'com.docker.compose.project': 'gnss-gpu-' + run.name,
                                         'com.docker.compose.service': 'fcu'}})
        (run / 'evidence/source-owned-before.json').write_text(json.dumps([record]))
        record['State'] = dict(Pid=0, Running=False, Paused=False, Restarting=False)
        (run / 'evidence/source-owned-final.json').write_text(json.dumps([record]))
        files = {p['path']: t for p, t in zip(m['parameters']['load_order'], EXPECTED_TEXTS)}
        files['/opt/phase1/firmware.sha256'] = (firmware or m['firmware']['sha256']) + '  arducopter\n'

        def fake_copy(container, path):
            self.assertEqual(container, 'f' * 64)
            return files[path]
        return run, m, fake_copy

    def analyse(self, log, **kw):
        with tempfile.TemporaryDirectory() as tmp:
            run, m, fake = self.setup_run(tmp, log, **kw)
            return e2.analyse_parameters(run, m, 60, copy=fake)

    def test_clean_run(self):
        merged, _ = expected()
        out, notes = self.analyse(build_log(merged))
        self.assertEqual(set(out.values()), {'PASS'}, notes)

    def test_attestation_must_bind_expected_container_and_exact_bin(self):
        for case in ('container', 'name', 'bytes', 'size', 'legacy', 'drain_error', 'oom'):
            with self.subTest(case=case), tempfile.TemporaryDirectory() as tmp:
                merged, _ = expected()
                run, m, copy = self.setup_run(tmp, build_log(merged))
                path = run / 'evidence/SITL_STOP.json'
                attestation = json.loads(path.read_text())
                if case == 'container':
                    attestation['container_id'] = 'b' * 64
                elif case == 'name':
                    attestation['log_name'] = 'another.BIN'
                elif case == 'size':
                    attestation['log_size'] += 1
                elif case == 'legacy':
                    attestation['schema'] = 2
                elif case == 'drain_error':
                    attestation['drain_error'] = 'writer reported failure'
                elif case == 'oom':
                    attestation['oom_killed'] = True
                else:
                    bin_path = run / 'state/fcu/logs/00000001.BIN'
                    before = bin_path.read_bytes()
                    after = before.replace(b'ArduCopter', b'ArduCoPter', 1)
                    self.assertEqual(len(before), len(after))
                    self.assertNotEqual(before, after)
                    bin_path.write_bytes(after)
                path.write_text(json.dumps(attestation))
                out, _ = e2.analyse_parameters(run, m, 60, copy=copy)
                self.assertEqual(out['E2.4_r1_parameters_applied'], 'NOT TESTED')
                self.assertEqual(out['E2.5_zero_vision_never_armed'], 'NOT TESTED')
                self.assertEqual(out['E2.6_fcu_command_and_firmware'], 'PASS')

    def test_complete_log_without_stop_attestation_is_not_tested(self):
        merged, _ = expected()
        out, notes = self.analyse(build_log(merged), attested=False)
        self.assertEqual(out['E2.4_r1_parameters_applied'], 'NOT TESTED')
        self.assertEqual(out['E2.5_zero_vision_never_armed'], 'NOT TESTED')
        self.assertTrue(any("'log_covers_checks': 'NOT TESTED'" in n for n in notes), notes)

    def test_v9_parameters_are_rejected(self):
        merged, _ = expected()
        merged.update(VISO_TYPE=0, GPS_TYPE=1)  # what camera.parm would leave applied
        out, _ = self.analyse(build_log(merged))
        self.assertEqual(out['E2.4_r1_parameters_applied'], 'FAIL')

    def test_vision_or_arming_fails(self):
        merged, _ = expected()
        for extra in (row('VISP', 9_000_000, 1., 2., 3.), row('EV', 9_000_000, 10)):
            out, _ = self.analyse(build_log(merged, extra=extra))
            self.assertEqual(out['E2.5_zero_vision_never_armed'], 'FAIL')

    def test_wrong_order_or_firmware(self):
        merged, _ = expected()
        order = [p['path'] for p in manifest()['parameters']['load_order']]
        out, _ = self.analyse(build_log(merged), order=list(reversed(order)))
        self.assertEqual(out['E2.6_fcu_command_and_firmware'], 'FAIL')
        out, _ = self.analyse(build_log(merged), firmware='0' * 64)
        self.assertEqual(out['E2.6_fcu_command_and_firmware'], 'FAIL')

    def test_missing_or_short_log_is_not_tested(self):
        merged, _ = expected()
        for log in (None, build_log(merged, span_s=5)):
            out, notes = self.analyse(log)
            self.assertEqual(out['E2.4_r1_parameters_applied'], 'NOT TESTED')
            self.assertEqual(out['E2.5_zero_vision_never_armed'], 'NOT TESTED')
            self.assertTrue(notes)

    def test_invalid_parameter_inputs_preserve_firmware_verdict(self):
        for data in (None, b'\xff', b'changed\n'):
            with self.subTest(data=data), tempfile.TemporaryDirectory() as tmp:
                run, m, fake = self.setup_run(tmp, build_log(expected()[0]))
                path = run / 'artifacts/externalnav.parm'
                if data is None:
                    path.unlink()
                else:
                    path.write_bytes(data)
                out, notes = e2.analyse_parameters(run, m, 60, copy=fake)
                self.assertEqual(out['E2.6_fcu_command_and_firmware'], 'PASS')
                self.assertEqual(out['E2.4_r1_parameters_applied'],
                                 'FAIL' if data == b'changed\n' else 'NOT TESTED')
                self.assertTrue(notes)

    def test_copy_timeout_preserves_other_parameter_checks(self):
        with tempfile.TemporaryDirectory() as tmp:
            run, m, fake = self.setup_run(tmp, build_log(expected()[0]))

            def timed_copy(container, path):
                if path.endswith('firmware.sha256'):
                    raise e2.subprocess.TimeoutExpired('synthetic copy', 30)
                return fake(container, path)

            out, notes = e2.analyse_parameters(run, m, 60, copy=timed_copy)
            self.assertEqual(out['E2.6_fcu_command_and_firmware'], 'NOT TESTED')
            self.assertEqual(out['E2.4_r1_parameters_applied'], 'PASS')
            self.assertEqual(out['E2.5_zero_vision_never_armed'], 'PASS')
            self.assertTrue(notes)

    def test_unverified_fcu_records_never_trigger_copy(self):
        cases = {
            'foreign run': {'Name': '/gnss-gpu-fcu-other'},
            'identity conflict': {'Id': 'a' * 64},
            'malformed ID': {'Id': 'short'},
            'wrong project': {'Config': {'Labels': {}}},
            'wrong image': {'Image': 'sha256:' + 'a' * 64},
            'unconfirmed stop': {'State': {'Pid': 0}},
        }
        for label, updates in cases.items():
            with self.subTest(label=label), tempfile.TemporaryDirectory() as tmp:
                run, m, _ = self.setup_run(tmp, build_log(expected()[0]))
                path = run / 'evidence/source-owned-final.json'
                rows = json.loads(path.read_text())
                rows[0].update(updates)
                path.write_text(json.dumps(rows))
                with patch.object(e2, 'copy_from_stopped') as copy:
                    out, notes = e2.analyse_parameters(run, m, 60, copy=copy)
                    copy.assert_not_called()
                self.assertEqual(set(out.values()), {'NOT TESTED'})
                self.assertIn('FCU provenance unavailable', notes[0])

    def test_missing_or_malformed_fcu_inventory_never_falls_back(self):
        for data in (None, 'null', '[null]', 'not JSON'):
            with self.subTest(data=data), tempfile.TemporaryDirectory() as tmp:
                run, m, _ = self.setup_run(tmp, build_log(expected()[0]))
                path = run / 'evidence/source-owned-final.json'
                if data is None:
                    path.unlink()
                else:
                    path.write_text(data)
                with patch.object(e2, 'copy_from_stopped') as copy:
                    out, _ = e2.analyse_parameters(run, m, 60, copy=copy)
                    copy.assert_not_called()
                self.assertEqual(set(out.values()), {'NOT TESTED'})



class MainTests(unittest.TestCase):
    ARGS = ['--run-id', '20261207-e2a', '--manifest-sha256', DIGEST,
            '--camera-image', manifest()['images']['physics'], '--fcu-image', manifest()['images']['fcu']]

    def test_execute_without_approval_is_not_blocked_by_admission(self):
        # Team decision 2026-12-08: no approval file is required to run.
        with patch.object(gate, 'git_identity', return_value=dict(commit='a' * 40, tree='t', branch='b')), \
             patch.object(e2.sys, 'platform', 'linux'), \
             patch.object(e2, 'prepare', side_effect=gate.Blocked('stop after admission')) as prepare, \
             patch.object(e2.subprocess, 'run') as run:
            self.assertEqual(e2.main(self.ARGS + ['--execute']), 2)
        prepare.assert_called_once()
        self.assertIsNone(prepare.call_args.args[-1])
        run.assert_not_called()

    def test_e1_approval_is_not_an_e2_approval(self):
        record = dict(scope='E1', profile='AMD64-R1', commit='a' * 40, manifest_sha256=DIGEST,
                      approved_by='Owner', reviewed_by='Reviewer', reference='DEC-1',
                      valid_until='2099-12-31', max_runs=3)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'a.json'
            path.write_text(json.dumps(record))
            with self.assertRaises(gate.Blocked):
                gate.check_approval(path, commit='a' * 40, manifest_sha=DIGEST, scope='E2')
            path.write_text(json.dumps(dict(record, scope='E2')))
            self.assertEqual(gate.check_approval(path, commit='a' * 40, manifest_sha=DIGEST, scope='E2')['scope'], 'E2')

    def test_malformed_source_checks_preserve_final_report(self):
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp)
            (run / 'artifacts').mkdir()
            evidence = run / 'evidence'
            (evidence / 'source-probe').mkdir(parents=True)
            (evidence / 'source-probe/SOURCE_RESULT.json').write_text('{"checks": null}')

            def fake_compose(cmd, *, stdout, check):
                stdout.write(e2.R1_PARAM)

            with patch.object(gate, 'git_identity', return_value={'commit': 'synthetic'}), \
                 patch.object(e2.sys, 'platform', 'linux'), \
                 patch.object(gate, 'check_approval', return_value={
                     'sha256': 'synthetic', 'reference': 'fixture', 'max_runs': 1}), \
                 patch.object(gate, 'RUNS', run), \
                 patch.object(e2, 'prepare', return_value=(run, {}, ['synthetic-compose'])), \
                 patch.object(e2.subprocess, 'run', side_effect=fake_compose), \
                 patch.object(e2.signal, 'signal'), \
                 patch('linux_gpu.run_source_runtime.execute'):
                self.assertEqual(e2.main(self.ARGS + ['--execute']), 2)
            report = json.loads((run / 'E2_RESULT.json').read_text())
            self.assertEqual(report['criteria']['E2.3_source_checks_62'], 'NOT TESTED')
            self.assertEqual(report['e2_run'], 'NOT TESTED')
            self.assertIn('checks must be a list', report['source'])

    def test_incomplete_parameters_and_runtime_error_preserve_final_report(self):
        with tempfile.TemporaryDirectory() as tmp:
            run, manifest, copy = ParameterTests().setup_run(tmp, build_log(expected()[0]))
            evidence = run / 'evidence'
            (run / 'artifacts/externalnav.parm').unlink()
            (evidence / 'SOURCE_RUNTIME_RESULT.json').write_text(
                '{"startup":"PASS","vio_source":"PASS","cleanup":"PASS"}')
            (evidence / 'source-probe').mkdir()
            (evidence / 'source-probe/SOURCE_RESULT.json').write_text(json.dumps(
                {'checks': [dict(name=name, status='PASS') for name in e2.EXPECTED_CHECK_IDS]}))

            def fake_compose(cmd, *, stdout, check):
                stdout.write(e2.R1_PARAM)

            analyse = e2.analyse_parameters
            with patch.object(gate, 'load_manifest', return_value=manifest), \
                 patch.object(e2.sys, 'platform', 'linux'), \
                 patch.object(gate, 'git_identity', return_value={'commit': 'synthetic'}), \
                 patch.object(gate, 'check_approval', return_value={
                     'sha256': 'synthetic', 'reference': 'fixture', 'max_runs': 1}), \
                 patch.object(gate, 'RUNS', run), \
                 patch.object(e2, 'prepare', return_value=(run, {}, ['synthetic-compose'])), \
                 patch.object(e2.subprocess, 'run', side_effect=fake_compose), \
                 patch.object(e2.signal, 'signal'), \
                 patch.object(e2, 'analyse_parameters', side_effect=lambda *args: analyse(*args, copy=copy)), \
                 patch('linux_gpu.run_source_runtime.execute', side_effect=RuntimeError('witness failed')):
                self.assertEqual(e2.main(self.ARGS + ['--execute']), 1)
            report = json.loads((run / 'E2_RESULT.json').read_text())
            self.assertEqual(report['criteria']['E2.2_runtime_startup_cleanup'], 'FAIL')
            self.assertEqual(report['criteria']['E2.3_source_checks_62'], 'PASS')
            self.assertEqual(report['criteria']['E2.4_r1_parameters_applied'], 'NOT TESTED')
            self.assertEqual(report['criteria']['E2.6_fcu_command_and_firmware'], 'PASS')

    def test_prepare_only_writes_r1_override(self):
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp) / '20261207-e2a'
            (run / 'artifacts').mkdir(parents=True)

            def fake_prepare(run_id, camera, fcu, egl, domain):
                (run / 'compose.env').write_text('')
                (run / 'device.override.yaml').write_text('{}')
                return run, dict(run_id=run_id, names=['p', 'f'])

            def fake_run(cmd, stdout=None, check=False, **_):
                stdout.write('command: ' + e2.R1_PARAM + '\n')
            with patch.object(gate, 'git_identity', return_value=dict(commit='a' * 40, tree='t', branch='b')), \
                 patch('linux_gpu.run_source_runtime.prepare', side_effect=fake_prepare), \
                 patch.object(e2.subprocess, 'run', side_effect=fake_run):
                self.assertEqual(e2.main(self.ARGS), 2)
            override = json.loads((run / 'r1.override.yaml').read_text())
            command = override['services']['fcu']['command'][0]
            self.assertIn(e2.R1_PARAM, command)
            self.assertNotIn(e2.V9_PARAM, command)
            self.assertEqual((run / 'artifacts/externalnav.parm').read_text(), gate.externalnav_text())
            plan = json.loads((run / 'E2_PLAN.json').read_text())
            self.assertIsNone(plan['approval_sha256'])


if __name__ == '__main__':
    unittest.main()
