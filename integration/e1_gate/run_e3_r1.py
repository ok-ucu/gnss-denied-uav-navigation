"""E3 for AMD64-R1: clock-only session on the integrated stack, NO vision route.

physics + fcu + transport of phase1.compose.yaml (NVIDIA overlay). No VIO
process, no vision publisher, no capture authorization. phase1_transport runs
with --clock-only-permit (clock_only_route.ClockOnlyRoute), which admits
exactly the firmware this gate attested live in the same session.

Session: attest isolation and FCU identity -> permit -> /clock bridge + MAVROS
-> overlay mapped-file attestation -> main clock window -> reset sub-test
(latched, then fresh anchors re-verify) -> owned stop -> DataFlash witness.

Exit codes: 0 run PASS, 1 FAIL, 2 BLOCKED/NOT TESTED.
"""
import argparse
import json
from pathlib import Path
import re
import secrets
import signal
import subprocess
import sys
import time
import uuid

HERE = Path(__file__).resolve().parent
INTEGRATION = HERE.parent
sys.path.insert(0, str(INTEGRATION))
sys.path.insert(0, str(HERE))

import run_e1_gate as gate  # noqa: E402
from clock_only_route import SCOPE as PERMIT_SCOPE, PERMIT_NAME  # noqa: E402

SERVICES = ('physics', 'fcu', 'transport')
ALLOWED_EGRESS = {'TIMESYNC_PROBE', 'PARAM_REQUEST_READ', 'REQUEST_MESSAGE_SYSTEM_TIME', 'MAVROS_TIMESYNC'}
OVERLAY_LIB = 'libgnss_mavros_time_patch.so'
ROS = 'source /opt/ros/jazzy/setup.bash; '
PATCHED = ROS + 'source /tmp/patch_install/setup.bash; '
RESET_WINDOW_S, RESET_AT_S, POST_RESET_S = 45, 25, 30
SOCKET_PERIOD_S, SOCKET_MARGIN_S = 10, 5
SERIES = dict(short_runs=3, short_hold_s=60, long_runs=1, long_hold_s=240)
CRITERIA = ('E3.1_admission', 'E3.2_isolation', 'E3.3_fcu_live_identity', 'E3.4_overlay_runtime_identity',
            'E3.5_clock_mapping', 'E3.6_interlock_zero_vision', 'E3.7_reset_reanchor',
            'E3.8_disarmed', 'E3.9_dataflash_zero_vision', 'E3.10_parameters_applied', 'E3.11_cleanup')


def validate_run_id(value):
    if not re.fullmatch(r'[0-9]{8}-e3[a-z0-9]+', value):
        raise ValueError('Use a new E3 run ID such as 20261208-e3a')
    return value


def check_prerequisites(approval):
    """E1/E2 PASS references are a human admission fact carried by the approval."""
    missing = [k for k in ('e1_reference', 'e2_reference') if not str(approval.get(k) or '').strip()]
    if missing:
        raise gate.Blocked('E3 approval must reference E1 and E2 PASS evidence: ' + ', '.join(missing))


# --------------------------------------------------------------------------- preparation

def prepare(run_id, manifest, candidate, candidate_path, approval_sha=None):
    run, plan = gate.prepare(run_id, manifest, candidate, candidate_path, approval_sha)
    (run / 'E1_PLAN.json').unlink()  # this is an E3 session, not an E1 attempt
    identity = json.loads((run / 'artifacts/run_identity.json').read_text())
    identity.update(clock_epoch=str(uuid.uuid4()), reference_nonce=str(uuid.uuid4()),
                    scope='E3 clock-only: physics+FCU+transport, no vision route')
    (run / 'artifacts/run_identity.json').write_text(json.dumps(identity, indent=2) + '\n')
    plan.update(stage='E3', services=list(SERVICES), overlay=str(candidate['overlay']),
                names={k: 'gnss-p1-%s-%s' % (k, run_id) for k in SERVICES},
                volumes={'/var/lib/phase1-guard': 'gnss-p1-guard-' + run_id,
                         '/var/lib/phase1-control': 'gnss-p1-control-' + run_id})
    (run / 'E3_PLAN.json').write_text(json.dumps(plan, indent=2) + '\n')
    return run, plan


def ownership_override(run, token):
    path = run / 'e3-owner.compose.json'
    with path.open('x') as output:
        json.dump({'services': {k: {'labels': {gate.OWNER_LABEL: token}} for k in SERVICES}}, output)
    return path


# --------------------------------------------------------------------------- pure checks

def check_transport(row, physics_id, plan, manifest, run):
    errors, host = [], row['HostConfig']
    if row['Image'] != manifest['images']['transport']:
        errors.append('transport: image ID differs from manifest')
    if host.get('NetworkMode') != 'container:' + physics_id:
        errors.append('transport: not in the physics network namespace')
    if host.get('Privileged') or host.get('CapAdd') or host.get('Devices') or host.get('PidMode'):
        errors.append('transport: privileged/capability/device/pid sharing present')
    if host.get('PortBindings') or host.get('PublishAllPorts'):
        errors.append('transport: host ports published')
    if [d for d in host.get('DeviceRequests') or [] if d.get('Count') or d.get('DeviceIDs')]:
        errors.append('transport: GPU request')
    if not row['State'].get('Running'):
        errors.append('transport: not running')
    mounts = {m['Destination']: m for m in row.get('Mounts', [])}
    binds = {'/opt/integration': (str(INTEGRATION), False), '/run/integration': (str(run), True),
             '/tmp/patch_install': (plan['overlay'], False)}
    if set(mounts) != set(binds) | set(plan['volumes']):
        errors.append('transport: mount set differs: %s' % sorted(mounts))
    for dest, (source, rw) in binds.items():
        m = mounts.get(dest)
        if m and (m.get('Type') != 'bind' or m.get('Source') != source or bool(m.get('RW')) != rw):
            errors.append('transport: mount %s differs' % dest)
    for dest, name in plan['volumes'].items():
        m = mounts.get(dest)
        if m and (m.get('Type') != 'volume' or m.get('Name') != name):
            errors.append('transport: volume %s differs' % dest)
    return errors


def parse_overlay(text):
    """Output of OVERLAY_PROBE: maps rows (inode path) and file rows (sha inode path)."""
    maps, files = set(), {}
    for line in text.splitlines():
        parts = line.split()
        if len(parts) == 3 and parts[0] == 'MAP':
            maps.add((parts[1], parts[2]))
        elif len(parts) == 4 and parts[0] == 'FILE':
            files[parts[3]] = dict(sha256=parts[1], inode=parts[2])
    return maps, files


def check_overlay(text, expected_sha):
    maps, files = parse_overlay(text)
    errors = []
    if not maps:
        errors.append('overlay library not mapped by the MAVROS process')
    for inode, path in maps:
        if not path.endswith('/' + OVERLAY_LIB):
            errors.append('unexpected mapping ' + path)
        elif path not in files:
            errors.append('mapped overlay not hashed: ' + path)
        elif files[path]['inode'] != inode:
            errors.append('mapped inode differs from file on disk: ' + path)
        elif files[path]['sha256'] != expected_sha:
            errors.append('overlay digest differs from manifest: ' + path)
    return errors


def clock_window_status(result, hold_s):
    """E3.5 on the main window's clock_only_result.json."""
    if not isinstance(result, dict):
        return 'NOT TESTED', ['clock_only_result missing']
    probe = result.get('probe') or {}
    problems = []
    if not result.get('clock_mapping_verified'):
        problems.append('mapping never verified')
    if result.get('clock_latched'):
        problems.append('mapping latched: %s' % result.get('mapping_reason'))
    if (result.get('anchors_validated') or 0) < 3:
        problems.append('fewer than 3 applied anchors')
    if (result.get('fcu_brackets') or 0) < 10:
        problems.append('fewer than 10 FCU brackets')
    labels = probe.get('labels') or 0
    if (probe.get('accepted') or 0) < max(100, 2 * hold_s):
        problems.append('too few mapped clock probes: %s' % probe.get('accepted'))
    if (probe.get('stale') or 0) + (probe.get('refused') or 0) > 0.02 * max(labels, 1):
        problems.append('stale/refused probes above 2%%: %s' % probe)
    if probe.get('max_uncertainty_ns') is None or probe['max_uncertainty_ns'] > 20_000_000:
        problems.append('uncertainty above 20 ms or unmeasured')
    if probe.get('max_anchor_age_ns') is None or probe['max_anchor_age_ns'] > 200_000_000:
        problems.append('anchor freshness above 200 ms or unmeasured')
    return ('FAIL' if problems else 'PASS'), problems


def interlock_status(results, sockets, timesync_rows):
    problems = []
    for name, result in results.items():
        if not isinstance(result, dict):
            return 'NOT TESTED', ['%s result missing' % name]
        extra = set(result.get('fcu_egress') or {}) - ALLOWED_EGRESS
        if extra:
            problems.append('%s: disallowed FCU egress %s' % (name, sorted(extra)))
        if result.get('vision_received') or result.get('vision_sent_to_fcu'):
            problems.append('%s: vision observed at the interlock' % name)
    main = results.get('main') or {}
    if not (main.get('fcu_egress') or {}).get('MAVROS_TIMESYNC'):
        problems.append('MAVROS TIMESYNC never reached the FCU')
    if timesync_rows < 10:
        problems.append('fewer than 10 /mavros/timesync_status rows')
    if not sockets or any(s is None for s in sockets):
        return ('FAIL' if problems else 'NOT TESTED'), problems + ['socket evidence incomplete']
    if any(s[5762] or s[5763] or s[5760] != 1 for s in sockets):
        problems.append('FCU serial ports: expected exactly the transport on 5760: %s' % sockets)
    return ('FAIL' if problems else 'PASS'), problems


def reset_status(reset, post):
    if not isinstance(reset, dict) or not isinstance(post, dict):
        return 'NOT TESTED', ['reset/post results missing']
    problems = []
    if not reset.get('clock_latched') or 'reset' not in str(reset.get('mapping_reason')):
        problems.append('reset did not latch the mapping: %s' % reset.get('mapping_reason'))
    if not post.get('clock_mapping_verified') or post.get('clock_latched'):
        problems.append('fresh anchors after reset did not re-verify: %s' % post.get('mapping_reason'))
    return ('FAIL' if problems else 'PASS'), problems


def disarmed_status(results):
    if any(not isinstance(r, dict) for r in results.values()):
        return 'NOT TESTED'
    if any(r.get('armed_samples') for r in results.values()):
        return 'FAIL'
    return 'PASS' if all((r.get('heartbeat') or 0) > 0 for r in results.values()) else 'NOT TESTED'


def drain_allowed(criteria, sockets):
    """Drain the FCU log only after clean checks: E3.3 and E3.4 PASS and every TCP
    snapshot shows exactly the MAVROS client. A protective failure stops at once."""
    return (criteria.get('E3.3_fcu_live_identity') == 'PASS' and
            criteria.get('E3.4_overlay_runtime_identity') == 'PASS' and bool(sockets) and
            not any(s is None or s[5762] or s[5763] or s[5760] != 1 for s in sockets))


def sample_window(child, hold_s, snapshot, clock=time.monotonic, sleep=time.sleep):
    """TCP snapshots every SOCKET_PERIOD_S while the window's transport holds its FCU link.
    The transport closes that link when its window ends, so no sample is taken in the last
    SOCKET_MARGIN_S (a sample there saw the gap before the next window: 5760 empty).
    A transport that exits early stops sampling; wait_child records its exit."""
    deadline, taken = clock() + hold_s, []
    while child.poll() is None:
        sleep(SOCKET_PERIOD_S)
        if child.poll() is not None or clock() > deadline - SOCKET_MARGIN_S:
            break
        taken.append(snapshot(len(taken) + 1))
    return taken


def line_boundary(path):
    data = Path(path).read_bytes()
    return data.rfind(b'\n') + 1


# --------------------------------------------------------------------------- execution

OVERLAY_PROBE = ('set -e; pid=$(cat /run/integration/state/mavros.pid); test -r /proc/$pid/maps; '
                 'awk \'$6 ~ /' + OVERLAY_LIB.replace('.', '\\.') + '$/ {print "MAP", $5, $6}\' /proc/$pid/maps | sort -u; '
                 'for f in $(awk \'$6 ~ /' + OVERLAY_LIB.replace('.', '\\.') + '$/ {print $6}\' /proc/$pid/maps | sort -u); do '
                 'echo "FILE $(sha256sum "$f" | cut -d" " -f1) $(stat -L -c %i "$f") $f"; done')


def execute(run, plan, manifest, approval, git, hold_s):
    names, evidence = plan['names'], run / 'evidence'
    criteria = {k: 'NOT TESTED' for k in CRITERIA}
    criteria['E3.1_admission'] = 'PASS'
    result = dict(profile=manifest['profile'], stage='E3', run_id=plan['run_id'], git=git, hold_s=hold_s,
                  approval_sha256=(approval or {}).get('sha256'),
                  approval_reference=(approval or {}).get('reference'),
                  decision='HOLD', execution_allowed=False, forwarding_enabled=False,
                  criteria=criteria, errors=[], series_required=SERIES)
    audit = (evidence / 'e3-commands.jsonl').open('x')
    children = []

    def call(cmd, label, timeout=30, check=True):
        started = time.time()
        with (evidence / (label + '.txt')).open('x') as out, (evidence / (label + '.stderr.txt')).open('x') as err:
            try:
                code = subprocess.run(cmd, stdout=out, stderr=err, timeout=timeout).returncode
            except subprocess.TimeoutExpired:
                code = 'timeout'
        audit.write(json.dumps(dict(label=label, command=cmd, exit=code, wall_start=started,
                                    wall_end=time.time())) + '\n')
        audit.flush()
        if check and code != 0:
            raise gate.Blocked('%s failed (exit %s); evidence retained' % (label, code))
        output = (evidence / (label + '.txt')).read_text()
        return output if check else (code, output)

    def start(label, kind, shell):
        out = (evidence / (label + '.console.txt')).open('x')
        cmd = ['docker', 'exec', names[kind], 'bash', '-lc', shell]
        child = subprocess.Popen(cmd, stdout=out, stderr=subprocess.STDOUT)
        children.append((label, child, out))
        audit.write(json.dumps(dict(event='start', label=label, command=cmd, wall=time.time())) + '\n')
        audit.flush()
        return child

    def transport(label, duration, offset=None):
        extra = '' if offset is None else ' --anchor-start-offset %d' % offset
        return start(label, 'transport', PATCHED + 'exec python3 -B /opt/integration/phase1_transport.py '
                     '--run /run/integration --duration %d --output-name %s --clock-only-permit '
                     '/run/integration/artifacts/%s%s' % (duration, label, PERMIT_NAME, extra))

    def sockets_snapshot(index):
        code, tcp = call(['docker', 'exec', names['fcu'], 'cat', '/proc/net/tcp', '/proc/net/tcp6'],
                         'sockets-%02d' % index, 10, check=False)
        return gate.tcp_snapshot(code, tcp)

    def wait_child(child, label, timeout):
        try:
            code = child.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            child.kill()
            code = 'timeout'
        result.setdefault('process_exits', {})[label] = code
        return code

    def load(label):
        try:
            return json.loads((evidence / label / 'clock_only_result.json').read_text())
        except (OSError, ValueError):
            return None

    for kind, name in list(names.items()) + [('network', plan['network'])]:
        obj = 'network' if kind == 'network' else 'container'
        if subprocess.run(['docker', obj, 'inspect', name], capture_output=True, timeout=10).returncode == 0:
            raise gate.Blocked('Pre-existing resource: ' + name)
    images = json.loads(call(['docker', 'image', 'inspect', *[manifest['images'][k] for k in
                                                              ('physics', 'fcu', 'transport')]], 'images'))
    if any((i['Os'], i['Architecture']) != ('linux', 'amd64') for i in images):
        raise gate.Blocked('Images must be linux/amd64')
    if any((run / 'state/fcu').iterdir()):
        raise gate.Blocked('FCU state directory is not empty before start')

    owner = secrets.token_hex(32)
    compose = gate.compose_command(run) + ['-f', str(ownership_override(run, owner))]
    call(compose + ['config'], 'resolved-compose')
    initial, attempted, completed = None, False, False
    pending = []
    sockets = []
    try:
        attempted = True
        call(compose + ['up', '-d', '--no-build', '--pull', 'never', *SERVICES], 'compose-up', 120)
        observed = json.loads(call(['docker', 'inspect', '--type', 'container', *names.values()], 'owned-initial'))
        if (not isinstance(observed, list) or len(observed) != len(names) or
                any(sum(gate.owned_record(r, k, plan, manifest, run, owner) for r in observed) != 1 for k in names)):
            raise gate.Blocked('Initial container ownership evidence missing or contradictory')
        initial = observed
        by_kind = {k: next(r for r in observed if r['Name'] == '/' + n) for k, n in names.items()}
        result['expected_fcu_id'] = by_kind['fcu']['Id']  # binds SITL_STOP.json to this FCU
        network = json.loads(call(['docker', 'network', 'inspect', plan['network']], 'network'))[0]
        sub = dict(plan, names={k: names[k] for k in ('physics', 'fcu')})
        violations = gate.check_isolation([by_kind['physics'], by_kind['fcu']], network, sub, manifest, run)
        violations += check_transport(by_kind['transport'], by_kind['physics']['Id'], plan, manifest, run)
        criteria['E3.2_isolation'] = 'FAIL' if violations else 'PASS'
        result['errors'] += violations
        if violations:
            raise RuntimeError('Isolation violation; stopping')

        # The amd64 transport image was proven for TIMESYNC replay; prove it can
        # also import the interlock before anything is started inside it.
        call(['docker', 'exec', names['transport'], 'bash', '-lc', PATCHED + 'python3 -B -c '
              '"import rclpy, mavros_msgs.msg, phase1_transport, clock_only_route"'], 'transport-imports', 60)
        paths = ' '.join(p['path'] for p in manifest['parameters']['load_order'])
        probe = ['docker', 'exec', names['fcu'], 'sh', '-c', gate.LIVE_PROBE % paths]
        first = gate.parse_live_identity(call(probe, 'fcu-live-identity-start'))
        for item in manifest['parameters']['load_order'][:2]:
            call(['docker', 'exec', names['fcu'], 'cat', item['path']], 'param-' + Path(item['path']).stem)
        identity_errors = gate.check_live_identity(first, manifest)
        if identity_errors:
            criteria['E3.3_fcu_live_identity'] = 'FAIL'
            result['errors'] += identity_errors
            raise RuntimeError('FCU live identity failed; no clock-only permit')
        permit = dict(scope=PERMIT_SCOPE, run_id=plan['run_id'], firmware_sha256=manifest['firmware']['sha256'],
                      fcu_exe_sha256=first['exe_sha256'], fcu_container_id=by_kind['fcu']['Id'],
                      fcu_pid1_starttime=first['pid1_starttime'], live_identity='PASS',
                      vision_egress=False, forwarding_enabled=False, approval_sha256=(approval or {}).get('sha256'))
        with (run / 'artifacts' / PERMIT_NAME).open('x') as f:
            json.dump(permit, f, indent=2)

        start('clock_bridge', 'physics', ROS + 'exec ros2 run ros_gz_bridge parameter_bridge '
              '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock --ros-args -r __node:=e3_clock_bridge')
        start('mavros', 'transport', PATCHED + 'echo $$ > /run/integration/state/mavros.pid; exec '
              '/opt/ros/jazzy/lib/mavros/mavros_node --ros-args --params-file /opt/integration/phase1_capture_mavros.yaml')
        time.sleep(10)
        overlay_errors = check_overlay(call(['docker', 'exec', names['transport'], 'bash', '-c', OVERLAY_PROBE],
                                            'overlay-maps', 15, check=False)[1], manifest['overlay']['binary_sha256'])
        criteria['E3.4_overlay_runtime_identity'] = 'FAIL' if overlay_errors else 'PASS'
        result['errors'] += overlay_errors

        main = transport('main', hold_s)
        sockets += sample_window(main, hold_s, sockets_snapshot)
        index = len(sockets)
        wait_child(main, 'main', 40)

        offset = line_boundary(run / 'evidence/applied.csv')
        reset_child = transport('reset', RESET_WINDOW_S, offset)
        time.sleep(RESET_AT_S)
        index += 1
        sockets.append(sockets_snapshot(index))
        call(['docker', 'exec', names['physics'], 'bash', '-lc', ROS + 'python3 -B /opt/integration/phase1_control.py '
              'reset --expected-partition ' + plan['network'] + ' --output /run/integration/evidence/reset.json'],
             'physics-reset', 30, check=False)
        wait_child(reset_child, 'reset', RESET_WINDOW_S + 30)
        time.sleep(2)
        post = transport('post', POST_RESET_S, line_boundary(run / 'evidence/applied.csv'))
        wait_child(post, 'post', POST_RESET_S + 30)

        last = gate.parse_live_identity(call(probe, 'fcu-live-identity-end'))
        final_errors = gate.check_live_identity(last, manifest)
        if last['pid1_starttime'] != first['pid1_starttime']:
            final_errors.append('FCU PID 1 start time changed during the session')
        criteria['E3.3_fcu_live_identity'] = 'FAIL' if final_errors else 'PASS'
        result['errors'] += final_errors
        completed = drain_allowed(criteria, sockets)
    except gate.Blocked as exc:
        result['errors'].append(str(exc))
    except Exception as exc:  # observed violation or tool failure; evidence retained
        result['errors'].append(type(exc).__name__ + ': ' + str(exc))
    finally:
        for label, child, out in children:
            if child.poll() is None:
                child.terminate()
        cleanup_errors = []
        if attempted:
            try:
                records = initial
                if records is None:
                    records, cleanup_errors = gate.recover_owned(call, plan, manifest, run, owner)
                if records:
                    from linux_gpu.run_source_runtime import stop_owned
                    cleanup_errors.extend(stop_owned([r['Name'].lstrip('/') for r in records], plan['project'],
                                                     evidence, lambda cmd, label, timeout=30: call(cmd, label, timeout),
                                                     records, before_stop=gate.sitl_before_stop(run, evidence),
                                                     drain=completed, interrupts=pending))
            except Exception as exc:
                cleanup_errors.append('INCOMPLETE: ' + str(exc))
            failed = any(e.startswith('FAIL:') for e in cleanup_errors)
            criteria['E3.11_cleanup'] = 'FAIL' if failed else ('NOT TESTED' if cleanup_errors else 'PASS')
        result['cleanup_errors'] = cleanup_errors
        for label, child, out in children:
            try:
                child.wait(timeout=10)
            except subprocess.TimeoutExpired:
                child.kill()
            out.close()
        audit.close()
        if pending:
            raise pending[0]

    results = {k: load(k) for k in ('main', 'reset', 'post')}
    result['clock_only'] = results
    result['fcu_port_connections'] = sockets
    criteria['E3.5_clock_mapping'], problems = clock_window_status(results['main'], hold_s)
    result['errors'] += problems
    try:
        timesync_rows = sum(1 for _ in (evidence / 'main/timesync.jsonl').open())
    except OSError:
        timesync_rows = 0
    criteria['E3.6_interlock_zero_vision'], problems = interlock_status(results, sockets, timesync_rows)
    result['errors'] += problems
    criteria['E3.7_reset_reanchor'], problems = reset_status(results['reset'], results['post'])
    result['errors'] += problems
    criteria['E3.8_disarmed'] = disarmed_status(results)
    witness = {'E1.4_parameters_applied': 'NOT TESTED', 'E1.6_disarmed_heartbeat': 'PASS',
               'E1.7_zero_vision_ingress': 'NOT TESTED'}
    if any(s is None or s[5762] or s[5763] or s[5760] != 1 for s in sockets) or not sockets:
        result['foreign_fcu_connections'] = [s for s in sockets if s is None or s[5762] or s[5763] or s[5760] != 1]
    try:
        gate.analyse_fcu_state(run, manifest, result, witness)
    except (OSError, ValueError, OverflowError) as exc:
        result['errors'].append('DataFlash or FCU state evidence unavailable: ' + str(exc))
    criteria['E3.10_parameters_applied'] = witness['E1.4_parameters_applied']
    criteria['E3.9_dataflash_zero_vision'] = witness['E1.7_zero_vision_ingress']
    if witness['E1.6_disarmed_heartbeat'] == 'FAIL':
        criteria['E3.8_disarmed'] = 'FAIL'
    status, code = gate.verdict(criteria)
    result['e3_run'] = status
    (run / 'E3_RESULT.json').write_text(json.dumps(result, indent=2, default=str) + '\n')
    return status, code


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--run-id', required=True, type=validate_run_id)
    p.add_argument('--manifest', type=Path, default=HERE / 'AMD64_R1_MANIFEST.json')
    p.add_argument('--manifest-sha256', required=True)
    p.add_argument('--runtime-candidate', type=Path, required=True)
    p.add_argument('--hold-s', type=int, default=SERIES['short_hold_s'],
                   choices=(SERIES['short_hold_s'], SERIES['long_hold_s']))
    p.add_argument('--approval', type=Path, help='Optional private E3 admission record; not required')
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
                                               manifest_sha=args.manifest_sha256, scope='E3')
                check_prerequisites(approval)
                used = sum(1 for f in gate.RUNS.glob('*/E3_PLAN.json')
                           if json.loads(f.read_text()).get('approval_sha256') == approval['sha256'])
                if used >= int(approval['max_runs']):
                    raise gate.Blocked('Approval run budget exhausted')
            from linux_gpu.run_source_runtime import check_host_egl_vendor
            check_host_egl_vendor(manifest['host']['egl_vendor_file'])
        from runtime_candidate import load_candidate
        candidate = load_candidate(args.runtime_candidate)
        run, plan = prepare(args.run_id, manifest, candidate, args.runtime_candidate.resolve(),
                            approval['sha256'] if approval else None)
    except (gate.Blocked, ValueError, OSError, KeyError, subprocess.CalledProcessError) as exc:
        print('E3 BLOCKED before start: ' + str(exc), file=sys.stderr)
        return 2
    print(run, flush=True)
    if not args.execute:
        print('PREPARED ONLY. E3 NOT TESTED; add --execute to run.')
        return 2
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt('SIGTERM')))
    try:
        status, code = execute(run, plan, manifest, approval, git, args.hold_s)
    except gate.Blocked as exc:
        print('E3 BLOCKED: ' + str(exc), file=sys.stderr)
        return 2
    print('E3 run ' + status + ': ' + str(run / 'E3_RESULT.json'))
    return code


if __name__ == '__main__':
    sys.exit(main())
