import copy
import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

import test_e1_gate as fixture
import run_e1_gate as gate
from linux_gpu import run_source_runtime


def synthetic_execute(scenario, log=None):
    if log is None:
        log = fixture.build_log(fixture.expected()[0])
    with tempfile.TemporaryDirectory() as tmp:
        run, manifest = fixture.FcuStateTests().run_dir(tmp, log)
        # DataFlash appears after mocked startup, as in the real interface.
        bin_path = run / 'state/fcu/logs/00000001.BIN'
        proof_path = run / 'evidence/SITL_STOP.json'
        proof = json.loads(proof_path.read_text())
        proof['container_id'] = 'b' * 64
        proof_path.write_text(json.dumps(proof))
        bin_path.unlink()
        bin_path.parent.rmdir()
        for captured in (run / "evidence").glob("param-*.txt"):
            captured.unlink()
        names = fixture.PLAN['names']
        rows, network = fixture.records(manifest)
        for kind, record in zip(names, rows):
            record['Id'] = ('a' if kind == 'physics' else 'b') * 64
            record['Created'] = '2026-12-07T12:00:00Z'
            record['Config']['Labels']['com.docker.compose.service'] = kind
            for mount in record['Mounts']:
                mount['Source'] = mount['Source'].replace(str(fixture.RUN), str(run))
        network['Containers'] = {rows[0]['Id']: {}}
        rows[1]['HostConfig']['NetworkMode'] = 'container:' + rows[0]['Id']
        renderer = fixture.RuntimeParsingTests()
        renderer.manifest = manifest
        live = renderer.live_text()
        probe_count = 0

        def fake_run(cmd, *, stdout=None, stderr=None, **kwargs):
            nonlocal probe_count
            code, out = 0, ''
            if cmd[1:3] in (['container','inspect'], ['network','inspect']) and stdout is None:
                code = 1
            elif cmd[1:3] == ['image','inspect']:
                out = json.dumps([dict(Os='linux', Architecture='amd64')] * 2)
            elif 'up' in cmd:
                bin_path.parent.mkdir()
                bin_path.write_bytes(log)
                if scenario in ('lost startup response', 'recover after startup timeout'):
                    raise subprocess.TimeoutExpired(cmd, 90)
            elif cmd[1] == 'inspect':
                override = json.loads((run / 'e1-owner.compose.json').read_text())
                for kind, record in zip(names, rows):
                    record['Config']['Labels'].update(override['services'][kind]['labels'])
                if len(cmd) > 5:
                    if scenario in ('lost inspect response', 'recover after inspect timeout',
                                    'foreign metadata', 'contradictory metadata', 'terminal unknown'):
                        raise subprocess.TimeoutExpired(cmd, 30)
                    out = json.dumps(rows)
                elif scenario in ('lost startup response', 'lost inspect response'):
                    raise subprocess.TimeoutExpired(cmd, 10)
                else:
                    record = copy.deepcopy(next(row for row in rows if row['Name'] == '/' + cmd[-1]))
                    if scenario == 'foreign metadata' and cmd[-1] == names['fcu']:
                        record['Config']['Labels'].pop(gate.OWNER_LABEL)
                    if scenario == 'contradictory metadata' and cmd[-1] == names['fcu']:
                        record['Id'] = rows[0]['Id']
                    out = json.dumps([record])
            elif cmd[1:3] == ['network','inspect']:
                out = json.dumps([network])
            elif cmd[1] == 'exec':
                if '/proc/net/tcp' in cmd:
                    code = 1 if scenario == 'missing TCP' else 0
                    out = '' if code else 'sl local_address rem_address st\n' * 2
                elif 'verified_disarmed.py' in cmd[-1]:
                    code = 1 if scenario == 'failed heartbeat with PASS text' else 0
                    out = json.dumps(dict(status='PASS', expected_system=1, expected_component=1,
                                          heartbeats=100))
                elif '/proc/1/exe' in cmd[-1]:
                    probe_count += 1
                    out = live
                    if probe_count == 2 and scenario == 'final parameter drift':
                        out = out.replace(manifest['parameters']['load_order'][0]['sha256'], '0' * 64)
                    if probe_count == 2 and scenario == 'missing final parameter':
                        out = out.rsplit('\n', 2)[0] + '\n'
                    if probe_count == 2 and scenario == 'duplicate final parameter':
                        digest, path = out.splitlines()[-1].split()
                        out += f'{"0" * 64}  {path}\n'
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
             patch.object(run_source_runtime, 'stop_owned', return_value=(
                 ['INCOMPLETE final inspect'] if scenario == 'terminal unknown' else [])) as stop:
            result = gate.execute(run, copy.deepcopy(fixture.PLAN), manifest,
                                  {'sha256': 'synthetic', 'reference': 'synthetic'}, {})
        evidence = json.loads((run / 'E1_RESULT.json').read_text())
        if stop.called:
            evidence['mock_stop_ids'] = [row['Id'] for row in stop.call_args.args[-1]]
            evidence['mock_stop_drain'] = stop.call_args.kwargs.get('drain')
        return result, evidence, stop.call_count


class ReviewCorrections(unittest.TestCase):
    def test_missing_tcp(self):
        result, report, _ = synthetic_execute('missing TCP')
        self.assertEqual(result, ('NOT TESTED', 2))
        self.assertEqual(report['criteria']['E1.7_zero_vision_ingress'], 'NOT TESTED')
        self.assertIs(report['mock_stop_drain'], False)

    def test_partial_tcp_snapshot(self):
        self.assertIsNone(gate.tcp_snapshot(0, 'sl local_address rem_address st\n'))
        self.assertIsNone(gate.tcp_snapshot(0, 'sl local_address rem_address st\n' * 2 + 'broken'))

    def test_failed_heartbeat_with_pass_text(self):
        result, report, _ = synthetic_execute('failed heartbeat with PASS text')
        self.assertEqual(result, ('FAIL', 1))
        self.assertEqual(report['criteria']['E1.6_disarmed_heartbeat'], 'FAIL')

    def test_no_log_drain_after_disarmed_violation(self):
        verdict, report, stop_calls = synthetic_execute('failed heartbeat with PASS text')
        self.assertEqual((verdict, stop_calls), (('FAIL', 1), 1))
        self.assertIs(report['mock_stop_drain'], False)

    def test_no_log_drain_after_live_identity_violation(self):
        verdict, report, stop_calls = synthetic_execute('final parameter drift')
        self.assertEqual((verdict, stop_calls), (('FAIL', 1), 1))
        self.assertIs(report['mock_stop_drain'], False)

    def test_incomplete_heartbeat(self):
        self.assertEqual(gate.heartbeat_status(0, '{"status":"PASS"}', 1, 1), 'NOT TESTED')

    def test_changed_final_parameter(self):
        result, report, _ = synthetic_execute('final parameter drift')
        self.assertEqual(result, ('FAIL', 1))
        self.assertEqual(report['criteria']['E1.3_live_identity'], 'FAIL')

    def test_missing_final_parameter(self):
        result, report, _ = synthetic_execute('missing final parameter')
        self.assertEqual(result, ('FAIL', 1))
        self.assertEqual(report['criteria']['E1.3_live_identity'], 'FAIL')

    def test_conflicting_final_parameter(self):
        result, report, _ = synthetic_execute('duplicate final parameter')
        self.assertEqual(result, ('NOT TESTED', 2))
        self.assertTrue(any('Duplicate parameter digest' in err for err in report['errors']))

    def test_missing_drop_counter(self):
        log = fixture.build_log(fixture.expected()[0])
        result, report, _ = synthetic_execute('clean', log[:-len(fixture.row('DSF', 4000, 0))])
        self.assertEqual(result, ('NOT TESTED', 2))
        self.assertEqual(report['dataflash']['checks']['log_no_drops'], 'NOT TESTED')

    def test_malformed_parm_still_writes_report(self):
        log = fixture.fmt_row(64, 'PARM', 'Q', 'TimeUS') + b'\xa3\x95\x40' + bytes(8)
        result, report, _ = synthetic_execute('clean', log)
        self.assertEqual(result, ('NOT TESTED', 2))
        self.assertEqual(report['dataflash']['checks']['log_parsed'], 'FAIL')
        self.assertTrue(any('PARM record' in err for err in report['errors']))

    def test_lost_startup_response_reports_unconfirmed_cleanup(self):
        result, report, stops = synthetic_execute('lost startup response')
        self.assertEqual(result, ('NOT TESTED', 2))
        self.assertEqual(stops, 0)
        self.assertEqual(report['criteria']['E1.8_cleanup'], 'NOT TESTED')
        self.assertIn('recover-physics failed (exit timeout)', report['cleanup_errors'][0])
        self.assertEqual(report['owned_after_stop']['exit'], 0)

    def test_lost_inspect_response_reports_unconfirmed_cleanup(self):
        result, report, stops = synthetic_execute('lost inspect response')
        self.assertEqual(result, ('NOT TESTED', 2))
        self.assertEqual(stops, 0)
        self.assertEqual(report['criteria']['E1.8_cleanup'], 'NOT TESTED')
        self.assertTrue(any('owned-initial failed (exit timeout)' in err for err in report['errors']))

    def test_launcher_accepts_any_branch(self):
        from launch_phase1 import validate_branch
        for branch in ('synthetic-unlisted-branch', 'main', ''):
            self.assertEqual(validate_branch(branch), branch)

    def test_complete_mock_control(self):
        result, report, stops = synthetic_execute('clean')
        self.assertEqual(result, ('PASS', 0))
        self.assertEqual(stops, 1)
        self.assertIs(report['mock_stop_drain'], True)

    def test_no_log_drain_when_the_checks_did_not_complete(self):
        result, report, stops = synthetic_execute('recover after inspect timeout')
        self.assertEqual(stops, 1)
        self.assertIs(report['mock_stop_drain'], False)

    def test_resolved_lost_responses_stop_only_recovered_ids(self):
        for scenario in ('recover after startup timeout', 'recover after inspect timeout'):
            with self.subTest(scenario=scenario):
                result, report, stops = synthetic_execute(scenario)
                self.assertEqual(result, ('NOT TESTED', 2))
                self.assertEqual(stops, 1)
                self.assertEqual(report['criteria']['E1.8_cleanup'], 'PASS')
                self.assertEqual(report['mock_stop_ids'], ['a' * 64, 'b' * 64])

    def test_nonowned_record_is_never_stopped(self):
        result, report, stops = synthetic_execute('foreign metadata')
        self.assertEqual(result, ('NOT TESTED', 2))
        self.assertEqual(stops, 1)
        self.assertEqual(report['mock_stop_ids'], ['a' * 64])
        self.assertEqual(report['criteria']['E1.8_cleanup'], 'NOT TESTED')

    def test_contradictory_recovered_ids_are_not_stopped(self):
        result, report, stops = synthetic_execute('contradictory metadata')
        self.assertEqual(result, ('NOT TESTED', 2))
        self.assertEqual(stops, 0)
        self.assertEqual(report['criteria']['E1.8_cleanup'], 'NOT TESTED')

    def test_unavailable_terminal_state_stays_unconfirmed(self):
        result, report, _ = synthetic_execute('terminal unknown')
        self.assertEqual(result, ('NOT TESTED', 2))
        self.assertEqual(report['criteria']['E1.8_cleanup'], 'NOT TESTED')

    def test_documented_branch_contract_against_existing_guard(self):
        from launch_phase1 import validate_branch
        manifest = json.loads(fixture.MANIFEST.read_text())
        expected = manifest['source']['integration_branch']
        self.assertEqual(expected, 'phase1-integration-merge')
        validate_branch(expected)
        for branch in ('gazebo-sitl-integration', 'fix/example', ''):
            with self.subTest(branch=branch):
                self.assertNotEqual(branch, expected)
        validate_branch('gazebo-sitl-integration')  # General guard is wider than R1.


class ExecutableDigestTests(unittest.TestCase):
    digest = 'a' * 64
    row = digest + '  /proc/1/exe'

    def test_single_executable_digest(self):
        self.assertEqual(gate.parse_live_identity('### exe_sha\n' + self.row)['exe_sha256'],
                         self.digest)

    def test_missing_executable_digest(self):
        for snapshot in ('### exe_sha\n', '### exe_link\n/run/integration/artifacts/arducopter'):
            with self.subTest(snapshot=snapshot), self.assertRaisesRegex(ValueError, 'found 0'):
                gate.parse_live_identity(snapshot)

    def test_invalid_executable_digest(self):
        for row in ('invalid  /proc/1/exe', self.digest, self.digest + '  /other'):
            with self.subTest(row=row), self.assertRaisesRegex(ValueError, 'Malformed executable digest'):
                gate.parse_live_identity('### exe_sha\n' + row)

    def test_repeated_identical_executable_digest(self):
        with self.assertRaisesRegex(ValueError, 'found 2'):
            gate.parse_live_identity('### exe_sha\n' + self.row + '\n' + self.row)

    def test_conflicting_final_executable_digests(self):
        parse_original = gate.parse_live_identity
        is_final = iter((False, True))

        def parse(snapshot):
            if next(is_final):
                snapshot = snapshot.replace(
                    '### exe_link\n', '0' * 64 + '  /proc/1/exe\n### exe_link\n', 1)
            return parse_original(snapshot)

        with patch.object(gate, 'parse_live_identity', side_effect=parse):
            result, report, _ = synthetic_execute('clean')
        self.assertEqual(result, ('NOT TESTED', 2))
        self.assertEqual(report['criteria']['E1.3_live_identity'], 'NOT TESTED')
        self.assertTrue(any('exactly one executable digest row' in error for error in report['errors']))

    def test_duplicate_executable_digest_section(self):
        section = '### exe_sha\n' + self.row + '\n'
        with self.assertRaisesRegex(ValueError, 'Duplicate identity section: exe_sha'):
            gate.parse_live_identity(section + section)
