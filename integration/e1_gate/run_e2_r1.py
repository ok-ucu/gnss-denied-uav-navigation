"""E2 for AMD64-R1: the accepted V9 source-only harness with ONE change, the
FCU's third parameter file is the R1 externalnav.parm instead of camera.parm.

Everything else is the V9 route: linux_gpu/camera.compose.yaml (resources raised
2026-12-12: physics mem_limit 4g, FCU 1 CPU; the source streams its buffers to
disk), run_source_runtime.prepare/execute, the OFF/ON/OFF probe and its 62 checks,
the independent local ROS receiver and owned cleanup. No transport, MAVROS
or FCU vision route exists in this compose project.

After the run the FCU's own DataFlash log proves the R1 values were applied
(PARM), VISO_TYPE != 0, zero VIS* rows and no arming. Image default parameter
files are copied from the stopped, owned FCU container by full ID.

Exit codes: 0 run PASS, 1 FAIL, 2 BLOCKED/NOT TESTED.
"""
import argparse
import json
from pathlib import Path
import re
import signal
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
INTEGRATION = HERE.parent
sys.path.insert(0, str(INTEGRATION))
sys.path.insert(0, str(HERE))

import dataflash  # noqa: E402
import run_e1_gate as gate  # noqa: E402
import sitl_evidence  # noqa: E402

CAMERA_COMPOSE = INTEGRATION / 'linux_gpu/camera.compose.yaml'
V9_PARAM = '/run/integration/artifacts/camera.parm'
R1_PARAM = '/run/integration/artifacts/externalnav.parm'
# Successful SOURCE_RESULT.json contract of vio_source_probe.analyze (62 checks).
EXPECTED_CHECK_IDS = frozenset((
    'collection_exits_and_cleanup',
    'phases_complete',
    'phase_order',
    'camera_shape_preserved',
    'witness_health',
    'expected_disarmed_heartbeat_evidence',
    'witness_covers_phases',
    'capture_bounds',
    'isolated_profile_enabled',
    'publication_limit_unchanged',
    'worker_health',
    'profile_complete',
    'no_record_overflow',
    'no_recovery_or_imu_gap',
    'one_clock_publisher',
    'source_and_independent_messages',
    'stamp_order_unique',
    'independent_delivery',
    'independent_data_valid',
    'source_rows_match_publications',
    'publication_checks',
    'no_post_ready_clock_errors',
    'publication_host_order',
    'publication_availability',
    'subscriber_host_order',
    'subscriber_availability',
    'bounded_readiness_and_observation',
    'ipc_trace_present',
    'no_publication_while_gate_blocked',
    'before_camera_present',
    'before_camera_order',
    'before_clock_present',
    'before_clock_order',
    'before_imu_present',
    'before_imu_order',
    'before_resources_present',
    'before_cpu_stat_available',
    'on_camera_present',
    'on_camera_order',
    'on_clock_present',
    'on_clock_order',
    'on_imu_present',
    'on_imu_order',
    'on_resources_present',
    'on_cpu_stat_available',
    'after_camera_present',
    'after_camera_order',
    'after_clock_present',
    'after_clock_order',
    'after_imu_present',
    'after_imu_order',
    'after_resources_present',
    'after_cpu_stat_available',
    'imu_order_and_max_gap',
    'ros_clock_order',
    'imu_ipc_receipt_order',
    'clock_ipc_receipt_order',
    'evidence_clocks.jsonl',
    'evidence_native_imu.jsonl',
    'evidence_ros_camera.jsonl',
    'evidence_native_camera.jsonl',
    'evidence_process_load.json',
))
SERIES = dict(short_runs=3, short_duration_s=60, long_runs=1, long_duration_s=300)


def validate_run_id(value):
    if not re.fullmatch(r'[0-9]{8}-e2[a-z0-9]+', value):
        raise ValueError('Use a new E2 run ID such as 20261207-e2a')
    return value


def v9_fcu_command(compose_text):
    """The single V9 FCU command line from camera.compose.yaml, verbatim."""
    lines = [l.strip() for l in compose_text.splitlines() if 'exec /opt/phase1/arducopter' in l]
    if len(lines) != 1 or not lines[0].startswith("- '") or not lines[0].endswith("'"):
        raise gate.Blocked('Cannot locate exactly one V9 FCU command')
    return lines[0][3:-1].replace("''", "'")


def r1_fcu_command(compose_text):
    command = v9_fcu_command(compose_text)
    if command.count(V9_PARAM) != 1:
        raise gate.Blocked('V9 FCU command must reference camera.parm exactly once')
    return command.replace(V9_PARAM, R1_PARAM)


def defaults_order(command):
    match = re.search(r'--defaults (\S+)', command)
    return match.group(1).split(',') if match else None


def check_inputs(manifest, camera_image, fcu_image):
    if camera_image != manifest['images']['physics'] or fcu_image != manifest['images']['fcu']:
        raise gate.Blocked('E2-R1 requires the manifest physics/FCU image IDs')
    command = r1_fcu_command(CAMERA_COMPOSE.read_text())
    if defaults_order(command) != [p['path'] for p in manifest['parameters']['load_order']]:
        raise gate.Blocked('R1 FCU --defaults order differs from manifest')
    text = gate.externalnav_text()
    if gate.sha(text.encode()) != manifest['parameters']['load_order'][-1]['sha256']:
        raise gate.Blocked('Generated externalnav.parm differs from manifest')
    return command, text


def prepare(args, manifest, approval_sha):
    from linux_gpu import run_source_runtime as runtime
    command, text = check_inputs(manifest, args.camera_image, args.fcu_image)
    run, plan = runtime.prepare(args.run_id, args.camera_image, args.fcu_image,
                                manifest['host']['egl_vendor_file'], args.ros_domain)
    (run / 'artifacts/externalnav.parm').write_text(text)
    override = dict(services=dict(fcu=dict(command=[command])))
    (run / 'r1.override.yaml').write_text(json.dumps(override, indent=2) + '\n')
    plan = dict(plan, profile=manifest['profile'], stage='E2', approval_sha256=approval_sha,
                parameter_profile='externalnav.parm (AMD64-R1)', probe_duration_s=args.probe_duration_s,
                only_difference_from_v9='FCU third --defaults file: camera.parm -> externalnav.parm')
    (run / 'E2_PLAN.json').write_text(json.dumps(plan, indent=2) + '\n')
    compose = ['docker', 'compose', '--env-file', str(run / 'compose.env'), '-f', str(CAMERA_COMPOSE),
               '-f', str(run / 'device.override.yaml'), '-f', str(run / 'r1.override.yaml')]
    return run, plan, compose


def source_checks(path):
    """(status, detail) for the probe's own SOURCE_RESULT.json."""
    try:
        result = json.loads(Path(path).read_text())
    except (OSError, ValueError) as exc:
        return 'NOT TESTED', 'SOURCE_RESULT unavailable: %s' % exc
    if not isinstance(result, dict) or not isinstance(result.get('checks'), list):
        return 'NOT TESTED', 'SOURCE_RESULT checks must be a list'
    statuses = {}
    for index, row in enumerate(result['checks']):
        if not isinstance(row, dict):
            return 'NOT TESTED', 'Invalid check record at index %d' % index
        name, status = row.get('name'), row.get('status')
        if not isinstance(name, str) or not name:
            return 'NOT TESTED', 'Invalid check name at index %d' % index
        if name in statuses:
            return 'NOT TESTED', 'Duplicate criterion: ' + name
        if status not in ('PASS', 'FAIL'):
            return 'NOT TESTED', 'Invalid status for criterion: ' + name
        statuses[name] = status
    failed = sorted(name for name, status in statuses.items() if status == 'FAIL')
    if failed:
        return 'FAIL', 'failed: %s' % failed
    missing = sorted(EXPECTED_CHECK_IDS - statuses.keys())
    unexpected = sorted(statuses.keys() - EXPECTED_CHECK_IDS)
    if missing or unexpected:
        return 'NOT TESTED', 'Criterion IDs differ: missing=%s; unexpected=%s' % (missing, unexpected)
    return 'PASS', '62/62'


def runtime_status(path):
    try:
        data = json.loads(Path(path).read_text())
    except (OSError, ValueError) as exc:
        return 'NOT TESTED', str(exc)
    if not isinstance(data, dict):
        return 'NOT TESTED', 'SOURCE_RUNTIME_RESULT must be an object'
    parts = {k: data.get(k) for k in ('startup', 'vio_source', 'cleanup')}
    if data.get('error'):
        return 'FAIL', dict(parts, error=data['error'])
    if all(v == 'PASS' for v in parts.values()):
        return 'PASS', parts
    return ('FAIL' if 'FAIL' in parts.values() else 'NOT TESTED'), parts


def fcu_record(run, manifest):
    evidence = run / 'evidence'
    expected_name = '/gnss-gpu-fcu-' + run.name
    project = 'gnss-gpu-' + run.name
    records = []
    for filename in ('source-owned-before.json', 'source-owned-final.json'):
        rows = json.loads((evidence / filename).read_text())
        if not isinstance(rows, list) or any(not isinstance(row, dict) for row in rows):
            raise ValueError('Invalid container records in ' + filename)
        matches = [row for row in rows if row.get('Name') == expected_name]
        if len(matches) != 1:
            raise ValueError('Expected one FCU for this run in ' + filename)
        row = matches[0]
        config = row.get('Config')
        labels = config.get('Labels') if isinstance(config, dict) else None
        if (not isinstance(row.get('Id'), str) or not re.fullmatch(r'[a-f0-9]{64}', row['Id']) or
                sum(other.get('Id') == row['Id'] for other in rows) != 1 or
                not isinstance(row.get('Created'), str) or not row['Created'] or
                row.get('Image') != manifest['images']['fcu'] or not isinstance(labels, dict) or
                labels.get('com.docker.compose.project') != project or
                labels.get('com.docker.compose.service') != 'fcu' or
                not isinstance(row.get('Path'), str) or not row['Path'] or
                not isinstance(row.get('Args'), list) or
                not all(isinstance(arg, str) for arg in row['Args'])):
            raise ValueError('Incomplete or inconsistent FCU identity in ' + filename)
        records.append(row)
    before, final = records
    if any(before[key] != final[key] for key in ('Id', 'Created', 'Path', 'Args')):
        raise ValueError('FCU identity changed between startup and final records')
    state = final.get('State')
    if (not isinstance(state, dict) or type(state.get('Pid')) is not int or state['Pid'] != 0 or
            any(state.get(key) is not False for key in ('Running', 'Paused', 'Restarting'))):
        raise ValueError('Stopped FCU state is not confirmed')
    return final


def copy_from_stopped(container_id, path, call=subprocess.run):
    with tempfile.TemporaryDirectory() as tmp:
        target = Path(tmp) / 'file'
        result = call(['docker', 'cp', container_id + ':' + path, str(target)],
                      capture_output=True, text=True, timeout=30)
        if result.returncode:
            raise gate.Blocked('docker cp failed for %s: %s' % (path, result.stderr.strip()))
        return target.read_text()


def analyse_parameters(run, manifest, probe_duration_s, copy=copy_from_stopped):
    """E2.4 parameters applied, E2.5 zero vision / never armed, E2.6 live command."""
    evidence = run / 'evidence'
    out = {'E2.4_r1_parameters_applied': 'NOT TESTED', 'E2.5_zero_vision_never_armed': 'NOT TESTED',
           'E2.6_fcu_command_and_firmware': 'NOT TESTED'}
    notes = []
    try:
        record = fcu_record(run, manifest)
    except (OSError, ValueError) as exc:
        return out, ['FCU provenance unavailable: ' + str(exc)]
    argv = ' '.join([record['Path'], *record['Args']])
    order_ok = defaults_order(argv) == [p['path'] for p in manifest['parameters']['load_order']]
    if not order_ok:
        out['E2.6_fcu_command_and_firmware'] = 'FAIL'
    try:
        firmware_fields = copy(record['Id'], '/opt/phase1/firmware.sha256').split()
        if not firmware_fields or not re.fullmatch('[0-9a-f]{64}', firmware_fields[0]):
            raise ValueError('Malformed firmware.sha256')
        firmware = firmware_fields[0]
        out['E2.6_fcu_command_and_firmware'] = (
            'PASS' if order_ok and firmware == manifest['firmware']['sha256'] else 'FAIL')
        if firmware != manifest['firmware']['sha256']:
            notes.append('image firmware digest differs: ' + firmware)
    except (gate.Blocked, OSError, ValueError, subprocess.TimeoutExpired) as exc:
        notes.append('Firmware evidence unavailable: ' + str(exc))
    if not order_ok:
        notes.append('FCU --defaults order differs: ' + argv)
    try:
        texts = [copy(record['Id'], p['path']) for p in manifest['parameters']['load_order'][:2]]
        texts.append((run / 'artifacts/externalnav.parm').read_text())
    except (gate.Blocked, OSError, ValueError, subprocess.TimeoutExpired) as exc:
        return out, notes + ['Parameter evidence unavailable: ' + str(exc)]
    for text, item in zip(texts, manifest['parameters']['load_order']):
        if gate.sha(text.encode()) != item['sha256']:
            out['E2.4_r1_parameters_applied'] = 'FAIL'
            return out, notes + ['parameter file differs: ' + item['path']]
    logs = sorted((run / 'state/fcu').glob('logs/*.BIN'))
    if len(logs) != 1:
        return out, notes + ['expected exactly one DataFlash log, found %d' % len(logs)]
    try:
        expected, origin = dataflash.merge_parm_files(texts)
        report = dataflash.analyze_file(logs[0], expected, origin,
                                        {manifest['parameters']['required_applied_file_index']},
                                        min_span_s=0.4 * probe_duration_s,
                                        stop_attestation=sitl_evidence.load_attestation(evidence) or {},
                                        expected_fcu_id=record['Id'])
        (evidence / 'dataflash-e2.json').write_text(json.dumps(report, indent=2) + '\n')
    except (OSError, ValueError, OverflowError) as exc:
        return out, notes + ['DataFlash evidence unavailable: ' + str(exc)]
    c = report['checks']
    if not all(c[k] == 'PASS' for k in ('log_parsed', 'log_span', 'log_no_drops', 'parameters_logged',
                                        'log_covers_checks')):
        return out, notes + ['DataFlash integrity incomplete: %s' % c]
    out['E2.4_r1_parameters_applied'] = (
        'PASS' if c['applied_parameters_match'] == 'PASS' and c['vision_logging_sensitive'] == 'PASS' else 'FAIL')
    if c['zero_vision_rows'] == 'FAIL' or c['never_armed'] == 'FAIL':
        out['E2.5_zero_vision_never_armed'] = 'FAIL'
    elif c['vision_logging_sensitive'] == 'PASS':
        out['E2.5_zero_vision_never_armed'] = 'PASS'
    return out, notes


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--run-id', required=True, type=validate_run_id)
    p.add_argument('--manifest', type=Path, default=HERE / 'AMD64_R1_MANIFEST.json')
    p.add_argument('--manifest-sha256', required=True)
    p.add_argument('--camera-image', required=True, help='Manifest physics image ID')
    p.add_argument('--fcu-image', required=True, help='Manifest FCU image ID')
    p.add_argument('--ros-domain', type=int, default=123)
    p.add_argument('--probe-duration-s', type=int, default=60, choices=(60, 300))
    p.add_argument('--approval', type=Path, help='Optional private E2 admission record; not required')
    p.add_argument('--execute', action='store_true')
    args = p.parse_args(argv)
    try:
        manifest = gate.load_manifest(args.manifest, args.manifest_sha256)
        git = gate.git_identity()
        approval = None
        if args.execute:
            if sys.platform != 'linux':
                raise gate.Blocked('Linux amd64 NVIDIA host required')
            if args.approval is not None:
                approval = gate.check_approval(args.approval, commit=git['commit'],
                                               manifest_sha=args.manifest_sha256, scope='E2')
                used = sum(1 for f in gate.RUNS.glob('*/E2_PLAN.json')
                           if json.loads(f.read_text()).get('approval_sha256') == approval['sha256'])
                if used >= int(approval['max_runs']):
                    raise gate.Blocked('Approval run budget exhausted')
        run, plan, compose = prepare(args, manifest, approval['sha256'] if approval else None)
        with (run / 'artifacts/source-resolved-compose.yaml').open('x') as out:
            subprocess.run(compose + ['config'], stdout=out, check=True)
        resolved = (run / 'artifacts/source-resolved-compose.yaml').read_text()
        if R1_PARAM not in resolved or V9_PARAM in resolved:
            raise gate.Blocked('Resolved compose must load externalnav.parm and not camera.parm')
    except (gate.Blocked, ValueError, OSError, KeyError, subprocess.CalledProcessError) as exc:
        print('E2 BLOCKED before start: ' + str(exc), file=sys.stderr)
        return 2
    print(run, flush=True)
    if not args.execute:
        print('PREPARED ONLY. E2 NOT TESTED; add --execute to run.')
        return 2
    from linux_gpu import run_source_runtime as runtime
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt('SIGTERM')))
    error = None
    try:
        runtime.execute(run, plan, compose, True, args.probe_duration_s,
                        before_stop=gate.sitl_before_stop(run, run / 'evidence'))
    except BaseException as exc:  # evidence is retained; verdict below decides
        error = type(exc).__name__ + ': ' + str(exc)
    evidence = run / 'evidence'
    criteria = {'E2.1_admission': 'PASS'}
    criteria['E2.2_runtime_startup_cleanup'], runtime_detail = runtime_status(evidence / 'SOURCE_RUNTIME_RESULT.json')
    if error and criteria['E2.2_runtime_startup_cleanup'] == 'PASS':
        criteria['E2.2_runtime_startup_cleanup'] = 'FAIL'
        runtime_detail = dict(runtime_detail, execution_error=error)
    criteria['E2.3_source_checks_62'], source_detail = source_checks(evidence / 'source-probe/SOURCE_RESULT.json')
    params, notes = analyse_parameters(run, manifest, args.probe_duration_s)
    criteria.update(params)
    status, code = gate.verdict(criteria)
    result = dict(profile=manifest['profile'], stage='E2', run_id=args.run_id, git=git,
                  approval_sha256=(approval or {}).get('sha256'),
                  approval_reference=(approval or {}).get('reference'),
                  probe_duration_s=args.probe_duration_s, criteria=criteria, e2_run=status,
                  runtime=runtime_detail, source=source_detail, notes=notes, error=error,
                  series_required=SERIES, decision='HOLD', execution_allowed=False, forwarding_enabled=False)
    (run / 'E2_RESULT.json').write_text(json.dumps(result, indent=2, default=str) + '\n')
    print('E2 run ' + status + ': ' + str(run / 'E2_RESULT.json'))
    return code


if __name__ == '__main__':
    sys.exit(main())
