"""Offline tests for the AMD64-R1 E1 gate. Never starts Docker, Gazebo or SITL.

python3 -B -m unittest discover -s integration/e1_gate -p 'test_*.py'
"""
from datetime import date
import copy
import hashlib
import json
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch

import dataflash
import run_e1_gate as gate

HERE = Path(__file__).resolve().parent
MANIFEST = HERE / 'AMD64_R1_MANIFEST.json'


# ----------------------------------------------------------------- synthetic DataFlash

def fmt_row(mtype, name, fmt, columns):
    length = 3 + struct.calcsize('<' + ''.join(dataflash.FORMAT_CHARS[c] for c in fmt))
    body = struct.pack('<BB4s16s64s', mtype, length, name.encode(), fmt.encode(), columns.encode())
    return b'\xa3\x95\x80' + body


FORMATS = {
    'PARM': (64, 'QNff', 'TimeUS,Name,Value,Default'),
    'EV': (65, 'QB', 'TimeUS,Id'),
    'VISP': (66, 'Qfff', 'TimeUS,PX,PY,PZ'),
    'DSF': (67, 'QI', 'TimeUS,Dp'),
    'MSG': (68, 'QZ', 'TimeUS,Message'),
    'TICK': (69, 'Q', 'TimeUS'),
    'ARM': (70, 'QB', 'TimeUS,ArmState'),
}


def row(name, *values):
    mtype, fmt, _ = FORMATS[name]
    packed = []
    for char, value in zip(fmt, values):
        packed.append(value.encode() if char in 'nNZ' else value)
    return b'\xa3\x95' + bytes([mtype]) + struct.pack(
        '<' + ''.join(dataflash.FORMAT_CHARS[c] for c in fmt), *packed)


def build_log(params, *, extra=b'', span_s=60, dropped=0):
    data = b''.join(fmt_row(t, n, f, c) for n, (t, f, c) in FORMATS.items())
    data += row('MSG', 1000, 'ArduCopter V4.4.4')
    for name, value in params.items():
        data += row('PARM', 2000, name, float(value), 0.0)
    for second in range(0, span_s + 1):
        data += row('TICK', 3000 + second * 1_000_000)
    data += row('DSF', 4000, dropped)
    return data + extra


FCU_ID = "f" * 64
LOG_NAME = "00000001.BIN"


def write_attestation(evidence, *, target_time_us=4000, exit_code=0):
    """SITL_STOP.json as sitl_stop.py writes it after a graceful, covered stop."""
    path = Path(evidence).parent / 'state/fcu/logs' / LOG_NAME
    identity = dataflash.bin_identity(path.read_bytes() if path.exists() else b'')
    (Path(evidence) / 'SITL_STOP.json').write_text(json.dumps(dict(
        schema=3, container_id=FCU_ID, log_name=LOG_NAME, **identity,
        exit_marker_seen=True, drain_marker_seen=True, oom_killed=False, docker_stop_exit=0,
        stop='GRACEFUL', coverage='PASS', target_time_us=target_time_us, exit_code=exit_code)))



EXPECTED_TEXTS = ['SERIAL0_PROTOCOL 2\nFRAME_CLASS 1\n', 'SIM_OPOS_LAT -35.3\n',
                  'VISO_TYPE 1\nGPS_TYPE 0\nLOG_DISARMED 1\n']


def expected():
    return dataflash.merge_parm_files(EXPECTED_TEXTS)


class DataflashTests(unittest.TestCase):
    def analyze(self, data, **kw):
        merged, origin = expected()
        return dataflash.analyze(data, merged, origin, {2}, min_span_s=kw.get('min_span_s', 48))

    def params(self, **override):
        merged, _ = expected()
        merged.update(override)
        return merged

    def test_clean_log_passes(self):
        report = self.analyze(build_log(self.params()))
        self.assertEqual(report['status'], 'PASS', report['checks'])
        self.assertEqual(report['vision_rows'], 0)
        self.assertEqual(report['viso_type'], 1)

    def test_contradictory_stop_cannot_validate_log_coverage(self):
        merged, origin = expected()
        complete = build_log(merged, extra=row('DSF', 61_000_000, 0))
        cut = complete + row('TICK', 62_000_000)[:5]
        proof = dict(stop='GRACEFUL', coverage='PASS', target_time_us=50_000_000,
                     exit_marker_seen=True, drain_marker_seen=True, oom_killed=False, docker_stop_exit=0)
        for data, exit_code, parsed, covered in (
            (cut, 137, 'FAIL', 'NOT TESTED'),
            (cut, 0, 'FAIL', 'NOT TESTED'),
            (complete, 137, 'PASS', 'NOT TESTED'),
            (complete, 0, 'PASS', 'PASS'),
        ):
            with self.subTest(parsed=parsed, exit_code=exit_code):
                report = dataflash.analyze(data, merged, origin, {2}, min_span_s=48,
                                           stop_attestation=dict(proof, exit_code=exit_code, schema=3,
                                                                 container_id=FCU_ID, log_name=LOG_NAME,
                                                                 **dataflash.bin_identity(data)),
                                           expected_fcu_id=FCU_ID, log_name=LOG_NAME)
                self.assertEqual(report['checks']['log_parsed'], parsed)
                self.assertEqual(report['checks']['log_covers_checks'], covered)
                self.assertEqual(report['status'] == 'PASS', covered == 'PASS')

    def test_complete_sim2_log_with_nonzero_drops_fails(self):
        merged, origin = expected()
        sim2_fmt = fmt_row(71, 'SIM2', 'Q', 'TimeUS')
        sim2 = b'\xa3\x95\x47' + struct.pack('<Q', 3000)
        data = sim2_fmt + build_log(merged, dropped=1, extra=sim2 + row('DSF', 61_000_000, 1))
        proof = dict(stop='GRACEFUL', coverage='PASS', target_time_us=50_000_000, exit_code=0)
        for attestation in (None, proof):
            with self.subTest(attestation=attestation):
                report = dataflash.analyze(data, merged, origin, {2}, min_span_s=48,
                                           stop_attestation=attestation)
                self.assertEqual(report['checks']['log_parsed'], 'PASS')
                self.assertEqual(report['dropped_blocks'], 1)
                self.assertEqual(report['checks']['log_no_drops'], 'FAIL')
                self.assertEqual(report['status'], 'FAIL')

    def test_vision_row_fails(self):
        report = self.analyze(build_log(self.params(), extra=row('VISP', 9_000_000, 1., 2., 3.)))
        self.assertEqual(report['checks']['zero_vision_rows'], 'FAIL')

    def test_vision_logging_disabled_is_not_a_negative(self):
        report = self.analyze(build_log(self.params(VISO_TYPE=0)))
        self.assertEqual(report['checks']['vision_logging_sensitive'], 'FAIL')
        self.assertEqual(report['checks']['applied_parameters_match'], 'FAIL')

    def test_armed_event_and_arm_state_fail(self):
        for extra in (row('EV', 5_000_000, 10), row('ARM', 5_000_000, 1)):
            self.assertEqual(self.analyze(build_log(self.params(), extra=extra))['checks']['never_armed'], 'FAIL')

    def test_disarm_event_is_fine(self):
        self.assertEqual(self.analyze(build_log(self.params(), extra=row('EV', 5_000_000, 11)))['status'], 'PASS')

    def test_mismatch_and_missing_required(self):
        bad = self.params(GPS_TYPE=1)
        self.assertIn('GPS_TYPE', self.analyze(build_log(bad))['mismatched'])
        missing = self.params()
        del missing['LOG_DISARMED']
        report = self.analyze(build_log(missing))
        self.assertEqual(report['missing_required'], ['LOG_DISARMED'])
        self.assertEqual(report['checks']['applied_parameters_match'], 'FAIL')

    def test_missing_optional_default_is_reported_not_failed(self):
        partial = self.params()
        del partial['SIM_OPOS_LAT']
        report = self.analyze(build_log(partial))
        self.assertEqual(report['missing_optional'], ['SIM_OPOS_LAT'])
        self.assertEqual(report['status'], 'PASS')

    def test_short_span_drops_and_truncation(self):
        self.assertEqual(self.analyze(build_log(self.params(), span_s=10))['checks']['log_span'], 'FAIL')
        self.assertEqual(self.analyze(build_log(self.params(), dropped=3))['checks']['log_no_drops'], 'FAIL')
        truncated = build_log(self.params()) + row('TICK', 99_000_000)[:5]
        report = self.analyze(truncated)
        self.assertTrue(report['stats']['truncated_tail'])
        self.assertFalse(report['framing_complete'])
        self.assertGreater(report['records_decoded'], 0)
        self.assertEqual(report['checks']['log_parsed'], 'FAIL')
        self.assertEqual(report['checks']['log_no_drops'], 'NOT TESTED')
        self.assertEqual(report['checks']['zero_vision_rows'], 'NOT TESTED')
        self.assertEqual(report['checks']['never_armed'], 'NOT TESTED')
        self.assertEqual(report['status'], 'FAIL')

    def test_cumulative_drop_counter(self):
        for samples, count, decreases in (
            ((0, 0), 0, 0),
            ((1, 1, 1), 1, 0),
            ((0, 2, 2, 5), 5, 0),
            ((2, 5, 0, 3), 8, 1),
            ((4, 1, 1), 5, 1),
        ):
            with self.subTest(samples=samples):
                extra = b''.join(row('DSF', 61_000_000 + i, value)
                                 for i, value in enumerate(samples))
                report = self.analyze(build_log(self.params(), extra=extra))
                self.assertEqual(report['dropped_blocks'], count)
                self.assertIs(report['drop_count_is_lower_bound'], True)
                self.assertEqual(report['drop_counter_decreases'], decreases)
                self.assertEqual(report['last_dsf_drop_count'], samples[-1])
                self.assertEqual(report['checks']['log_no_drops'],
                                 'FAIL' if count else 'PASS')

    def test_missing_dsf_reports_unknown(self):
        data = build_log(self.params())[:-len(row('DSF', 4000, 0))]
        report = self.analyze(data)
        self.assertIsNone(report['dropped_blocks'])
        self.assertIsNone(report['drop_count_is_lower_bound'])
        self.assertIsNone(report['last_dsf_drop_count'])
        self.assertTrue(report['framing_complete'])
        self.assertEqual(report['checks']['log_no_drops'], 'NOT TESTED')

    def test_incomplete_log_preserves_positive_observations(self):
        extra = row('VISP', 61_000_000, 1., 2., 3.) + row('TICK', 62_000_000)[:5]
        report = self.analyze(build_log(self.params(), dropped=1, extra=extra))
        self.assertEqual(report['dropped_blocks'], 1)
        self.assertEqual(report['checks']['log_parsed'], 'FAIL')
        self.assertEqual(report['checks']['log_no_drops'], 'FAIL')
        self.assertEqual(report['checks']['zero_vision_rows'], 'FAIL')

    def test_garbage_bytes_fail_parse_integrity(self):
        data = build_log(self.params())
        report = self.analyze(data[:400] + b'\x00\x01\x02' + data[400:])
        self.assertEqual(report['checks']['log_parsed'], 'FAIL')

    def test_parm_syntax(self):
        values = dataflash.parse_parm_file('# c\nA 1\nB,2.5 # tail\n\nA\t3\n')
        self.assertEqual(values, {'A': 3.0, 'B': 2.5})
        with self.assertRaises(ValueError):
            dataflash.parse_parm_file('A 1 2\n')
        with self.assertRaises(ValueError):
            dataflash.parse_parm_file('A nan\n')


# ----------------------------------------------------------------- admission

class AdmissionTests(unittest.TestCase):
    def setUp(self):
        self.digest = hashlib.sha256(MANIFEST.read_bytes()).hexdigest()

    def test_externalnav_matches_launcher_and_manifest(self):
        source = (gate.INTEGRATION / 'launch_phase1.py').read_text()
        self.assertIn("(INTEGRATION / 'ekf3_dry_run.parm').read_text() + '\\nSERIAL0_PROTOCOL 2\\nLOG_DISARMED 1\\n'", source)
        manifest = gate.load_manifest(MANIFEST, self.digest)
        self.assertEqual(hashlib.sha256(gate.externalnav_text().encode()).hexdigest(),
                         manifest['parameters']['load_order'][-1]['sha256'])
        self.assertEqual(gate.sha_file(gate.INTEGRATION / 'ekf3_dry_run.parm'),
                         manifest['parameters']['template_sha256'])

    def test_manifest_digest_required(self):
        with self.assertRaises(gate.Blocked):
            gate.load_manifest(MANIFEST, '0' * 64)
        with self.assertRaises(gate.Blocked):
            gate.load_manifest(MANIFEST, 'not-a-digest')

    def test_manifest_values(self):
        manifest = gate.load_manifest(MANIFEST, self.digest)
        # The FCU image changes with each reviewed rebuild (update_fcu_manifest.py); it must
        # stay an immutable ID that is not retired.
        self.assertRegex(manifest['images']['fcu'], r'^sha256:[0-9a-f]{64}$')
        self.assertNotIn(manifest['images']['fcu'], manifest['retired_images'])
        self.assertRegex(manifest['firmware']['sha256'], r'^[0-9a-f]{64}$')
        self.assertEqual(manifest['e1']['services'], list(gate.SERVICES))

    def approval(self, tmp, **override):
        record = dict(scope='E1', profile='AMD64-R1', commit='a' * 40, manifest_sha256=self.digest,
                      approved_by='Owner', reviewed_by='Reviewer', reference='DEC-1',
                      valid_until='2026-12-31', max_runs=3)
        record.update(override)
        path = Path(tmp) / 'approval.json'
        path.write_text(json.dumps(record))
        return path

    def check(self, path):
        return gate.check_approval(path, commit='a' * 40, manifest_sha=self.digest, today=date(2026, 12, 7))

    def test_approval_binding(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertEqual(self.check(self.approval(tmp))['reference'], 'DEC-1')
            # Independent review is optional: missing, null or empty reviewed_by is accepted.
            for optional in (dict(reviewed_by=None), dict(reviewed_by=''), dict(reviewed_by='  ')):
                with self.subTest(optional=optional):
                    self.assertEqual(self.check(self.approval(tmp, **optional))['reference'], 'DEC-1')
            record = json.loads(self.approval(tmp).read_text())
            del record['reviewed_by']
            (Path(tmp) / 'no_reviewer.json').write_text(json.dumps(record))
            self.assertEqual(self.check(Path(tmp) / 'no_reviewer.json')['reference'], 'DEC-1')
            for bad in (dict(commit='b' * 40), dict(manifest_sha256='0' * 64), dict(scope='E2'),
                        dict(valid_until='2026-12-01'), dict(reviewed_by='Owner'), dict(reviewed_by=' Owner '),
                        dict(approved_by=''), dict(reference=''),
                        dict(max_runs=0), dict(valid_until='soon')):
                with self.subTest(bad=bad), self.assertRaises(gate.Blocked):
                    self.check(self.approval(tmp, **bad))
        with self.assertRaises(gate.Blocked):
            gate.check_approval(None, commit='a' * 40, manifest_sha=self.digest)

    def test_run_budget(self):
        with tempfile.TemporaryDirectory() as tmp:
            runs = Path(tmp)
            for index, value in enumerate(('x', 'x', 'y')):
                (runs / str(index)).mkdir()
                (runs / str(index) / 'E1_PLAN.json').write_text(json.dumps(dict(approval_sha256=value)))
            self.assertEqual(gate.runs_used('x', runs), 2)
            self.assertEqual(gate.runs_used('z', runs), 0)

    def test_dirty_tree_blocks(self):
        def fake(cmd, **_):
            return ' M integration/launch_phase1.py\n' if cmd[1] == 'status' else 'x\n'
        with self.assertRaises(gate.Blocked):
            gate.git_identity(fake)

    def test_execute_without_approval_is_not_blocked_by_admission(self):
        # Team decision 2026-12-08: no approval file is required to run.
        with patch.object(gate, 'git_identity', return_value=dict(commit='a' * 40, tree='t', branch='b')), \
             patch.object(gate.sys, 'platform', 'linux'), \
             patch('linux_gpu.run_source_runtime.check_host_egl_vendor'), \
             patch('runtime_candidate.load_candidate', return_value={}), \
             patch.object(gate, 'prepare', side_effect=gate.Blocked('stop after admission')) as prepare, \
             patch.object(gate.subprocess, 'run') as run:
            code = gate.main(['--run-id', '20261207-e1a', '--manifest-sha256', self.digest,
                              '--runtime-candidate', '/nonexistent.json', '--execute'])
        self.assertEqual(code, 2)
        prepare.assert_called_once()
        self.assertIsNone(prepare.call_args.args[-1])
        run.assert_not_called()

    def test_run_id(self):
        self.assertEqual(gate.validate_run_id('20261207-e1a'), '20261207-e1a')
        with self.assertRaises(ValueError):
            gate.validate_run_id('20261207-check1')


# ----------------------------------------------------------------- runtime evidence parsing

RUN = Path('/srv/repo/integration/linux_gpu_runs/20261207-e1a')
PLAN = dict(run_id='20261207-e1a', project='gnss-phase1-integrated-20261207-e1a',
            network='gnss-p1-integrated-20261207-e1a',
            names={'physics': 'gnss-p1-physics-20261207-e1a', 'fcu': 'gnss-p1-fcu-20261207-e1a'})


def records(manifest):
    def mounts(extra=()):
        base = [dict(Type='bind', Source=str(gate.INTEGRATION), Destination='/opt/integration', RW=False),
                dict(Type='bind', Source=str(RUN), Destination='/run/integration', RW=True),
                dict(Type='bind', Source=str(RUN / 'artifacts/vio'), Destination='/opt/vio', RW=False)]
        return base + list(extra)
    egl = manifest['host']['egl_vendor_file']
    physics = dict(Id='p' * 64, Name='/' + PLAN['names']['physics'], Image=manifest['images']['physics'],
                   State=dict(Running=True), Config=dict(Labels={'com.docker.compose.project': PLAN['project']}),
                   HostConfig=dict(RestartPolicy=dict(Name='no'), NetworkMode=PLAN['network'],
                                   DeviceRequests=[dict(Count=-1, Capabilities=[['gpu']])]),
                   NetworkSettings=dict(Networks={PLAN['network']: {}}),
                   Mounts=mounts([dict(Type='bind', Source=egl, Destination=egl, RW=False)]))
    fcu = dict(Id='f' * 64, Name='/' + PLAN['names']['fcu'], Image=manifest['images']['fcu'],
               State=dict(Running=True), Config=dict(Labels={'com.docker.compose.project': PLAN['project']}),
               HostConfig=dict(RestartPolicy=dict(Name='no'), NetworkMode='container:' + 'p' * 64),
               NetworkSettings=dict(Networks={}), Mounts=mounts())
    network = dict(Name=PLAN['network'], Internal=True, Containers={'p' * 64: {}})
    return [physics, fcu], network


class RuntimeParsingTests(unittest.TestCase):
    def setUp(self):
        self.manifest = gate.load_manifest(MANIFEST, hashlib.sha256(MANIFEST.read_bytes()).hexdigest())

    def test_isolation_pass_and_violations(self):
        rows, network = records(self.manifest)
        self.assertEqual(gate.check_isolation(rows, network, PLAN, self.manifest, RUN), [])
        cases = {
            'ports': lambda r, n: r[0]['HostConfig'].update(PortBindings={'5760/tcp': [{}]}),
            'image': lambda r, n: r[1].update(Image='sha256:' + '0' * 64),
            'external': lambda r, n: n.update(Internal=False),
            'foreign': lambda r, n: n['Containers'].update({'x' * 64: {}}),
            'rw': lambda r, n: r[1]['Mounts'][0].update(RW=True),
            'extra mount': lambda r, n: r[1]['Mounts'].append(dict(Type='bind', Source='/dev', Destination='/dev', RW=True)),
            'privileged': lambda r, n: r[1]['HostConfig'].update(Privileged=True),
            'gpu on fcu': lambda r, n: r[1]['HostConfig'].update(DeviceRequests=[dict(Count=1)]),
            'netns': lambda r, n: r[1]['HostConfig'].update(NetworkMode='bridge'),
            'restart': lambda r, n: r[0]['HostConfig'].update(RestartPolicy=dict(Name='always')),
        }
        for label, mutate in cases.items():
            rows, network = records(self.manifest)
            mutate(rows, network)
            with self.subTest(label):
                self.assertTrue(gate.check_isolation(rows, network, PLAN, self.manifest, RUN))

    def live_text(self, order=None, exe=None):
        order = order or [p['path'] for p in self.manifest['parameters']['load_order']]
        lines = ['### exe_sha', (exe or self.manifest['firmware']['sha256']) + '  /proc/1/exe',
                 '### exe_link', '/run/integration/artifacts/arducopter', '### cmdline',
                 '/run/integration/artifacts/arducopter', '--model', 'JSON', '--defaults', ','.join(order),
                 '--serial0', 'tcp:5760', '', '### stat',
                 '1 (arducopter) S 0 1 1 0 -1 4194560 1 0 0 0 0 0 0 0 20 0 3 0 777 1 1',
                 '### maps', '/run/integration/artifacts/arducopter', '/usr/lib/x86_64-linux-gnu/libc.so.6',
                 '### param_sha']
        lines += ['%s  %s' % (p['sha256'], p['path']) for p in self.manifest['parameters']['load_order']]
        return '\n'.join(lines) + '\n'

    def test_live_identity(self):
        live = gate.parse_live_identity(self.live_text())
        self.assertEqual(live['pid1_starttime'], '777')
        self.assertEqual(gate.check_live_identity(live, self.manifest), [])
        order = [p['path'] for p in self.manifest['parameters']['load_order']]
        bad = gate.parse_live_identity(self.live_text(order=list(reversed(order))))
        self.assertTrue(gate.check_live_identity(bad, self.manifest))
        bad = gate.parse_live_identity(self.live_text(exe='0' * 64))
        self.assertTrue(gate.check_live_identity(bad, self.manifest))

    def test_socket_parse(self):
        text = ('  sl  local_address rem_address   st\n'
                '   0: 0100007F:1680 00000000:0000 0A\n'      # LISTEN 5760
                '   1: 0100007F:1680 0100007F:9C40 01\n'      # ESTABLISHED 5760
                '   2: 0100007F:1682 0100007F:9C41 01\n')     # ESTABLISHED 5762
        self.assertEqual(gate.established_on_fcu_ports(text), {5760: 1, 5762: 1, 5763: 0})

    def test_verdict(self):
        self.assertEqual(gate.verdict(dict(a='PASS', b='PASS')), ('PASS', 0))
        self.assertEqual(gate.verdict(dict(a='PASS', b='NOT TESTED')), ('NOT TESTED', 2))
        self.assertEqual(gate.verdict(dict(a='FAIL', b='NOT TESTED')), ('FAIL', 1))


class FcuStateTests(unittest.TestCase):
    """analyse_fcu_state on a synthetic run directory."""

    def run_dir(self, tmp, log, *, attested=True):
        manifest = copy.deepcopy(gate.load_manifest(MANIFEST, hashlib.sha256(MANIFEST.read_bytes()).hexdigest()))
        run = Path(tmp)
        (run / 'evidence').mkdir()
        (run / 'artifacts').mkdir()
        (run / 'state/fcu/logs').mkdir(parents=True)
        for item, text in zip(manifest['parameters']['load_order'], EXPECTED_TEXTS):
            item['sha256'] = hashlib.sha256(text.encode()).hexdigest()
        for item, text in zip(manifest['parameters']['load_order'][:2], EXPECTED_TEXTS):
            (run / 'evidence' / ('param-' + Path(item['path']).stem + '.txt')).write_text(text)
        (run / 'artifacts/externalnav.parm').write_text(EXPECTED_TEXTS[2])
        if log is not None:
            (run / 'state/fcu/logs/00000001.BIN').write_bytes(log)
        if attested:
            write_attestation(run / 'evidence')
        return run, manifest

    def criteria(self):
        return {'E1.4_parameters_applied': 'NOT TESTED', 'E1.6_disarmed_heartbeat': 'PASS',
                'E1.7_zero_vision_ingress': 'NOT TESTED'}

    def test_clean_state(self):
        merged, _ = expected()
        with tempfile.TemporaryDirectory() as tmp:
            run, manifest = self.run_dir(tmp, build_log(merged))
            result, criteria = dict(errors=[], expected_fcu_id=FCU_ID), self.criteria()
            gate.analyse_fcu_state(run, manifest, result, criteria)
        self.assertEqual(criteria['E1.4_parameters_applied'], 'PASS')
        self.assertEqual(criteria['E1.7_zero_vision_ingress'], 'PASS')
        self.assertIn('logs/00000001.BIN', result['fcu_state_after'])

    def test_complete_log_without_stop_attestation_is_not_tested(self):
        # A SIGKILL can end a BIN on a record boundary: only the attestation proves coverage.
        merged, _ = expected()
        for attestation in (None, dict(exit_code=137)):
            with self.subTest(attestation=attestation), tempfile.TemporaryDirectory() as tmp:
                run, manifest = self.run_dir(tmp, build_log(merged), attested=attestation is not None)
                if attestation:
                    write_attestation(run / 'evidence', **attestation)
                result, criteria = dict(errors=[], expected_fcu_id=FCU_ID), self.criteria()
                gate.analyse_fcu_state(run, manifest, result, criteria)
                self.assertEqual(result['dataflash']['checks']['log_covers_checks'], 'NOT TESTED')
                self.assertEqual(criteria['E1.4_parameters_applied'], 'NOT TESTED')
                self.assertEqual(criteria['E1.7_zero_vision_ingress'], 'NOT TESTED')
                self.assertTrue(any('integrity incomplete' in e for e in result['errors']))

    def test_different_attested_fcu_cannot_validate_e1(self):
        with tempfile.TemporaryDirectory() as tmp:
            run, manifest = self.run_dir(tmp, build_log(expected()[0]))
            result, criteria = dict(errors=[], expected_fcu_id='b' * 64), self.criteria()
            gate.analyse_fcu_state(run, manifest, result, criteria)
            self.assertEqual(criteria['E1.4_parameters_applied'], 'NOT TESTED')
            self.assertEqual(criteria['E1.7_zero_vision_ingress'], 'NOT TESTED')

    def test_attestation_target_after_last_dsf_is_not_covered(self):
        merged, _ = expected()
        with tempfile.TemporaryDirectory() as tmp:
            run, manifest = self.run_dir(tmp, build_log(merged))
            write_attestation(run / 'evidence', target_time_us=61_000_000)  # DSF only at 4000 us
            result, criteria = dict(errors=[], expected_fcu_id=FCU_ID), self.criteria()
            gate.analyse_fcu_state(run, manifest, result, criteria)
        self.assertEqual(result['dataflash']['checks']['log_covers_checks'], 'NOT TESTED')
        self.assertEqual(criteria['E1.7_zero_vision_ingress'], 'NOT TESTED')

    def test_vision_and_arming_fail(self):
        merged, _ = expected()
        with tempfile.TemporaryDirectory() as tmp:
            run, manifest = self.run_dir(tmp, build_log(merged, extra=row('VISP', 9_000_000, 1., 2., 3.) +
                                                         row('EV', 9_500_000, 10)))
            result, criteria = dict(errors=[], expected_fcu_id=FCU_ID), self.criteria()
            gate.analyse_fcu_state(run, manifest, result, criteria)
        self.assertEqual(criteria['E1.7_zero_vision_ingress'], 'FAIL')
        self.assertEqual(criteria['E1.6_disarmed_heartbeat'], 'FAIL')

    def test_incomplete_witness_stays_not_tested(self):
        merged, _ = expected()
        with tempfile.TemporaryDirectory() as tmp:
            run, manifest = self.run_dir(tmp, build_log(merged, span_s=5))
            result, criteria = dict(errors=[], expected_fcu_id=FCU_ID), self.criteria()
            gate.analyse_fcu_state(run, manifest, result, criteria)
        self.assertEqual(criteria['E1.7_zero_vision_ingress'], 'NOT TESTED')
        self.assertEqual(criteria['E1.4_parameters_applied'], 'NOT TESTED')

    def test_missing_log(self):
        with tempfile.TemporaryDirectory() as tmp:
            run, manifest = self.run_dir(tmp, None)
            result, criteria = dict(errors=[], expected_fcu_id=FCU_ID), self.criteria()
            gate.analyse_fcu_state(run, manifest, result, criteria)
        self.assertEqual(criteria['E1.7_zero_vision_ingress'], 'NOT TESTED')
        self.assertTrue(result['errors'])


if __name__ == '__main__':
    unittest.main()
