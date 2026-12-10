"""E1 gate for AMD64-R1: start ONLY physics + FCU of phase1.compose.yaml, prove
identity, isolation, applied parameters, DISARMED and zero vision ingress for
the whole window, then stop exactly the owned containers.

No transport/MAVROS/VIO process is started, so no process in the stack can
send vision. The FCU's own DataFlash log (LOG_DISARMED 1, VISO_TYPE 1) is the
complete-window witness for every serial port. No MAVLink bytes are sent; the
heartbeat witness only reads. No ARM, mode, PARAM_SET, image build/pull,
container removal or network/volume removal.

Without --execute it only checks admission inputs and prepares a new run dir.
Exit codes: 0 E1 PASS, 1 FAIL (observed violation), 2 BLOCKED/INCOMPLETE.
"""
import argparse
from datetime import date
import hashlib
import json
from pathlib import Path
import re
import secrets
import shutil
import signal
import subprocess
import sys
import time

INTEGRATION = Path(__file__).resolve().parents[1]
ROOT = INTEGRATION.parent
sys.path.insert(0, str(INTEGRATION))
sys.path.insert(0, str(INTEGRATION / 'e1_gate'))

import dataflash  # noqa: E402
import sitl_evidence  # noqa: E402
import sitl_stop  # noqa: E402

RUNS = INTEGRATION / 'linux_gpu_runs'
SERVICES = ('physics', 'fcu')
EXTERNALNAV_SUFFIX = '\nSERIAL0_PROTOCOL 2\nLOG_DISARMED 1\n'
FCU_PORTS = (5760, 5762, 5763)


class Blocked(RuntimeError):
    """Required input or evidence is missing; E1 stays NOT TESTED."""


def sha(data):
    return hashlib.sha256(data).hexdigest()


def sha_file(path):
    return sha(Path(path).read_bytes())


def externalnav_text(integration=INTEGRATION):
    """Byte-identical to launch_phase1.py's generation (test guards drift)."""
    return (integration / 'ekf3_dry_run.parm').read_text() + EXTERNALNAV_SUFFIX


# --------------------------------------------------------------------------- admission

def load_manifest(path, expected_sha):
    data = Path(path).read_bytes()
    if not re.fullmatch('[0-9a-f]{64}', expected_sha or '') or sha(data) != expected_sha:
        raise Blocked('Manifest SHA-256 does not match the reviewed digest')
    manifest = json.loads(data)
    if manifest.get('schema') != 1 or manifest.get('document_type') != 'e1_gate_input':
        raise Blocked('Unsupported manifest schema')
    if manifest.get('platform') != 'linux/amd64':
        raise Blocked('AMD64-R1 requires linux/amd64')
    for kind in ('physics', 'fcu', 'transport'):
        if not re.fullmatch(r'sha256:[0-9a-f]{64}', manifest['images'].get(kind, '')):
            raise Blocked('Manifest image must be an immutable ID: ' + kind)
    order = manifest['parameters']['load_order']
    if len(order) != 3 or not order[-1]['path'].endswith('/externalnav.parm'):
        raise Blocked('Manifest parameter order must end with externalnav.parm')
    return manifest


def git_identity(run=subprocess.check_output):
    status = run(['git', 'status', '--porcelain', '--untracked-files=normal'], cwd=ROOT, text=True)
    if status.strip():
        raise Blocked('Working tree is not clean; commit or stash before E1')
    commit = run(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip()
    tree = run(['git', 'rev-parse', 'HEAD^{tree}'], cwd=ROOT, text=True).strip()
    branch = run(['git', 'branch', '--show-current'], cwd=ROOT, text=True).strip()
    return dict(commit=commit, tree=tree, branch=branch)


def check_approval(path, *, commit, manifest_sha, today=None, scope='E1'):
    """Optional admission record (team decision 2026-12-08: no approval is required
    to run). When a record is supplied, its binding is still checked."""
    if path is None:
        raise Blocked('no approval file given (see %s_APPROVAL.template.json)' % scope)
    data = Path(path).read_bytes()
    record = json.loads(data)
    today = today or date.today()
    problems = []
    if record.get('scope') != scope:
        problems.append('scope must be ' + scope)
    if record.get('profile') != 'AMD64-R1':
        problems.append('profile must be AMD64-R1')
    if record.get('commit') != commit:
        problems.append('approved commit differs from HEAD')
    if record.get('manifest_sha256') != manifest_sha:
        problems.append('approved manifest digest differs')
    for key in ('approved_by', 'reference'):
        if not str(record.get(key) or '').strip():
            problems.append('missing ' + key)
    # Independent review is optional (AMD64_R1_DECISIONS_UK.md §7). When a
    # reviewer is recorded, it must not be the approver.
    reviewer = str(record.get('reviewed_by') or '').strip()
    if reviewer and reviewer == str(record.get('approved_by') or '').strip():
        problems.append('optional reviewed_by must differ from approved_by')
    try:
        if date.fromisoformat(record.get('valid_until', '')) < today:
            problems.append('approval expired')
    except ValueError:
        problems.append('valid_until must be YYYY-MM-DD')
    if int(record.get('max_runs', 0)) < 1:
        problems.append('max_runs must be >= 1')
    if problems:
        raise Blocked('Approval rejected: ' + '; '.join(problems))
    return dict(record, sha256=sha(data))


def runs_used(approval_sha, runs=None):
    """Attempts already charged to this approval (any E1_RESULT or started plan)."""
    used = 0
    for plan in sorted((runs or RUNS).glob('*/E1_PLAN.json')):
        try:
            if json.loads(plan.read_text()).get('approval_sha256') == approval_sha:
                used += 1
        except (OSError, ValueError):
            used += 1  # unreadable record counts against the budget
    return used


def validate_run_id(value):
    if not re.fullmatch(r'[0-9]{8}-e1[a-z0-9]+', value):
        raise ValueError('Use a new E1 run ID such as 20261207-e1a')
    return value


# --------------------------------------------------------------------------- preparation

def prepare(run_id, manifest, candidate, candidate_path, approval_sha=None):
    from launch_phase1 import verified_file, install_runtime_world
    from linux_gpu import prepare_vio
    if candidate['images'] != manifest['images']:
        raise Blocked('Runtime candidate images differ from manifest')
    if candidate['firmware_sha256'] != manifest['firmware']['sha256']:
        raise Blocked('Runtime candidate firmware differs from manifest')
    if candidate['overlay_sha256'] != manifest['overlay']['binary_sha256']:
        raise Blocked('Runtime candidate overlay differs from manifest')
    if prepare_vio.PIN != manifest['vio']['pin']:
        raise Blocked('VIO pin differs from manifest')
    template = INTEGRATION / 'ekf3_dry_run.parm'
    if sha_file(template) != manifest['parameters']['template_sha256']:
        raise Blocked('ekf3_dry_run.parm template differs from manifest')
    text = externalnav_text()
    if sha(text.encode()) != manifest['parameters']['load_order'][-1]['sha256']:
        raise Blocked('Generated externalnav.parm differs from manifest')
    run = RUNS / run_id
    if run.exists():
        raise ValueError('Refuse to reuse a run directory')
    for sub in ('models/iris_with_gimbal', 'artifacts', 'evidence', 'state/fcu'):
        (run / sub).mkdir(parents=True, exist_ok=False)
    for name in ('model.sdf', 'model.config'):
        shutil.copyfile(verified_file('models/patched_c/iris_with_gimbal/' + name),
                        run / 'models/iris_with_gimbal' / name)
    world_sha = install_runtime_world(verified_file('models/patched_c_world.sdf'), run / 'models/world.sdf')
    shutil.copy2(candidate['firmware'], run / 'artifacts/arducopter')
    if sha_file(run / 'artifacts/arducopter') != manifest['firmware']['sha256']:
        raise Blocked('Copied firmware digest mismatch')
    (run / 'artifacts/externalnav.parm').write_text(text)
    prepare_vio.export(run / 'artifacts/vio')
    identity = dict(run_id=run_id, firmware_sha256=manifest['firmware']['sha256'],
                    architecture='amd64', runtime_admitted=False, execution_allowed=False,
                    forwarding_enabled=False, scope='E1 gate: physics+FCU only, no vision route')
    (run / 'artifacts/run_identity.json').write_text(json.dumps(identity, indent=2) + '\n')
    env = dict(P1_RUN_ID=run_id, INTEGRATION_ROOT=str(INTEGRATION), PHASE1_RUN_ROOT=str(run),
               VIO_ROOT=str(run / 'artifacts/vio'), P1_PHYSICS_IMAGE=manifest['images']['physics'],
               P1_FCU_IMAGE=manifest['images']['fcu'], P1_TRANSPORT_IMAGE=manifest['images']['transport'],
               P1_OVERLAY_ROOT=str(candidate['overlay']))
    if any(c in v for v in env.values() for c in '\n\r$#'):
        raise ValueError('Unsupported Compose value')
    (run / 'compose.env').write_text(''.join(k + '=' + v + '\n' for k, v in env.items()))
    plan = dict(profile=manifest['profile'], run_id=run_id, services=list(SERVICES),
                project='gnss-phase1-integrated-' + run_id, network='gnss-p1-integrated-' + run_id,
                names={k: 'gnss-p1-%s-%s' % (k, run_id) for k in SERVICES},
                world_sha256=world_sha, candidate=str(candidate_path),
                candidate_sha256=sha_file(candidate_path), approval_sha256=approval_sha, decision='HOLD',
                execution_allowed=False, forwarding_enabled=False)
    (run / 'E1_PLAN.json').write_text(json.dumps(plan, indent=2) + '\n')
    return run, plan


def compose_command(run):
    return ['docker', 'compose', '--env-file', str(run / 'compose.env'),
            '-f', str(INTEGRATION / 'phase1.compose.yaml'),
            '-f', str(INTEGRATION / 'linux_gpu/phase1.gpu.nvidia.yaml')]


OWNER_LABEL = 'org.ok-ucu.e1.owner'


def ownership_override(run, token):
    path = run / 'e1-owner.compose.json'
    with path.open('x') as output:
        json.dump({'services': {kind: {'labels': {OWNER_LABEL: token}}
                                for kind in SERVICES}}, output)
    return path


def owned_record(row, kind, plan, manifest, run, token):
    """Require an immutable invocation marker plus the expected resource identity."""
    if not isinstance(row, dict):
        return False
    try:
        labels = row['Config']['Labels']
        binds = [m for m in row['Mounts'] if m['Destination'] == '/run/integration']
        return (
            re.fullmatch('[0-9a-f]{64}', row['Id']) is not None and
            isinstance(row['Created'], str) and bool(row['Created']) and
            row['Name'] == '/' + plan['names'][kind] and
            row['Image'] == manifest['images'][kind] and
            labels[OWNER_LABEL] == token and
            labels['com.docker.compose.project'] == plan['project'] and
            labels['com.docker.compose.service'] == kind and
            row['HostConfig']['RestartPolicy']['Name'] == 'no' and
            len(binds) == 1 and binds[0]['Type'] == 'bind' and
            binds[0]['Source'] == str(run) and binds[0]['RW'] is True
        )
    except (KeyError, TypeError):
        return False


def sitl_before_stop(run, evidence):
    """Hook for stop_owned: drain the FCU log (only if drain), stop the FCU first and attest (sitl_stop.py)."""
    return lambda records, drain=True: sitl_stop.stop_sitl(sitl_stop.fcu_from_records(records), run, evidence,
                                                           drain=drain)


def recover_owned(call, plan, manifest, run, token):
    records, errors = [], []
    for kind, name in plan['names'].items():
        try:
            rows = json.loads(call(['docker', 'inspect', '--type', 'container', name],
                                   'recover-' + kind, 10))
            if (not isinstance(rows, list) or len(rows) != 1 or
                    not owned_record(rows[0], kind, plan, manifest, run, token)):
                raise ValueError('container ownership evidence missing or contradictory')
            records.append(rows[0])
        except (Blocked, ValueError, OSError) as exc:
            errors.append(f'INCOMPLETE: {kind}: {exc}')
    if len({row['Id'] for row in records}) != len(records):
        return [], errors + ['INCOMPLETE: duplicate recovered container ID']
    return records, errors


# --------------------------------------------------------------------------- pure checks

def check_isolation(records, network, plan, manifest, run):
    """Pure validation of docker inspect output. Returns list of violations."""
    errors = []
    by_name = {r['Name'].lstrip('/'): r for r in records}
    if set(by_name) != set(plan['names'].values()):
        return ['unexpected container set: %s' % sorted(by_name)]
    if network.get('Name') != plan['network'] or network.get('Internal') is not True:
        errors.append('network is not the run-specific internal network')
    if set(network.get('Containers') or {}) - {by_name[plan['names']['physics']]['Id']}:
        errors.append('foreign endpoint attached to the run network')
    physics = by_name[plan['names']['physics']]
    for kind, name in plan['names'].items():
        row, host = by_name[name], by_name[name]['HostConfig']
        tag = kind + ': '
        if row['Config'].get('Labels', {}).get('com.docker.compose.project') != plan['project']:
            errors.append(tag + 'not owned by the run project')
        if row['Image'] != manifest['images'][kind]:
            errors.append(tag + 'image ID differs from manifest')
        if not row['State'].get('Running'):
            errors.append(tag + 'not running')
        if host.get('Privileged') or host.get('CapAdd') or host.get('Devices') or host.get('PidMode'):
            errors.append(tag + 'privileged/capability/device/pid sharing present')
        if host.get('PortBindings') or host.get('PublishAllPorts'):
            errors.append(tag + 'host ports published')
        if (host.get('RestartPolicy') or {}).get('Name') not in ('no', ''):
            errors.append(tag + 'restart policy is not "no"')
        gpu = [d for d in host.get('DeviceRequests') or [] if d.get('Count') or d.get('DeviceIDs')]
        if gpu and kind != 'physics':
            errors.append(tag + 'GPU request outside physics')
        mounts = {m['Destination']: m for m in row.get('Mounts', [])}
        expected = {'/opt/integration': (str(INTEGRATION), False),
                    '/run/integration': (str(run), True),
                    '/opt/vio': (str(run / 'artifacts/vio'), False)}
        if kind == 'physics':
            egl = manifest['host']['egl_vendor_file']
            expected[egl] = (egl, False)
        if set(mounts) != set(expected):
            errors.append(tag + 'mount set differs: %s' % sorted(mounts))
        for dest, (source, rw) in expected.items():
            m = mounts.get(dest)
            if m and (m.get('Type') != 'bind' or m.get('Source') != source or bool(m.get('RW')) != rw):
                errors.append(tag + 'mount %s differs' % dest)
    if by_name[plan['names']['fcu']]['HostConfig'].get('NetworkMode') != 'container:' + physics['Id']:
        errors.append('fcu: not in the physics network namespace')
    if set(physics['NetworkSettings']['Networks']) != {plan['network']}:
        errors.append('physics: attached to networks other than the run network')
    return errors


def parse_live_identity(text):
    """Parse the fixed-format FCU namespace probe (see LIVE_PROBE)."""
    sections, current = {}, None
    for line in text.splitlines():
        if line.startswith('### '):
            current = line[4:].strip()
            if current in sections:
                raise ValueError('Duplicate identity section: ' + current)
            sections[current] = []
        elif current:
            sections[current].append(line)
    exe_rows = sections.get('exe_sha', [])
    if len(exe_rows) != 1:
        raise ValueError('Expected exactly one executable digest row in exe_sha; found %d' % len(exe_rows))
    exe = exe_rows[0].split()
    if (len(exe) != 2 or not re.fullmatch('[0-9a-f]{64}', exe[0]) or
            exe[1] != '/proc/1/exe'):
        raise ValueError('Malformed executable digest row in exe_sha')
    files = {}
    for line in sections.get('param_sha', []):
        parts = line.split()
        if len(parts) != 2 or not re.fullmatch('[0-9a-f]{64}', parts[0]):
            raise ValueError('Malformed parameter digest row')
        digest, path = parts
        if path in files:
            raise ValueError('Duplicate parameter digest: ' + path)
        files[path] = digest
    stat = ' '.join(sections.get('stat', []))
    return dict(exe_sha256=exe[0],
                exe_link=(sections.get('exe_link') or [None])[0],
                cmdline=[c for c in sections.get('cmdline', []) if c],
                param_files=files,
                pid1_starttime=stat.rsplit(') ', 1)[-1].split()[19] if ') ' in stat else None,
                maps_arducopter=[l for l in sections.get('maps', []) if l.endswith('/arducopter')])


def defaults_from_cmdline(cmdline):
    for index, arg in enumerate(cmdline):
        if arg == '--defaults' and index + 1 < len(cmdline):
            return cmdline[index + 1].split(',')
        if arg.startswith('--defaults='):
            return arg.split('=', 1)[1].split(',')
    return None


def check_live_identity(live, manifest):
    errors = []
    if live['exe_sha256'] != manifest['firmware']['sha256']:
        errors.append('live /proc/1/exe digest differs from manifest firmware')
    if live['exe_link'] != manifest['firmware']['live_path']:
        errors.append('live executable path differs: %s' % live['exe_link'])
    if not live['maps_arducopter']:
        errors.append('arducopter mapping not observed in /proc/1/maps')
    order = [p['path'] for p in manifest['parameters']['load_order']]
    if defaults_from_cmdline(live['cmdline']) != order:
        errors.append('live --defaults order differs from manifest')
    for item in manifest['parameters']['load_order']:
        if live['param_files'].get(item['path']) != item['sha256']:
            errors.append('parameter file digest differs in FCU namespace: ' + item['path'])
    if not live['pid1_starttime']:
        errors.append('FCU PID 1 start time unavailable')
    return errors


def established_on_fcu_ports(proc_net_tcp):
    """Count ESTABLISHED sockets whose LOCAL port is an FCU serial port."""
    counts = {port: 0 for port in FCU_PORTS}
    for line in proc_net_tcp.splitlines():
        parts = line.split()
        if len(parts) < 4 or ':' not in parts[1] or parts[3] != '01':
            continue
        try:
            port = int(parts[1].rsplit(':', 1)[1], 16)
        except ValueError:
            continue
        if port in counts:
            counts[port] += 1
    return counts


def heartbeat_status(code, output, expected_system, expected_component):
    if code != 0:
        return 'NOT TESTED' if code == 'timeout' else 'FAIL'
    try:
        witness = json.loads(output)
    except ValueError:
        return 'NOT TESTED'
    if not isinstance(witness, dict):
        return 'NOT TESTED'
    if witness.get('status') == 'FAIL' or witness.get('error'):
        return 'FAIL'
    if (witness.get('status') != 'PASS' or
            witness.get('expected_system') != expected_system or
            witness.get('expected_component') != expected_component or
            type(witness.get('heartbeats')) is not int or witness['heartbeats'] <= 0):
        return 'NOT TESTED'
    return 'PASS'


def tcp_snapshot(code, output):
    if code != 0:
        return None
    headers = 0
    for line in output.splitlines():
        fields = line.split()
        if not fields:
            continue
        if fields[0] == 'sl' and {'local_address', 'st'} <= set(fields):
            headers += 1
        elif (not headers or len(fields) < 4 or
              not re.fullmatch(r'[0-9]+:', fields[0]) or
              any(not re.fullmatch(r'(?:[0-9A-Fa-f]{8}|[0-9A-Fa-f]{32}):[0-9A-Fa-f]{4}', address)
                  for address in fields[1:3]) or
              not re.fullmatch(r'[0-9A-Fa-f]{2}', fields[3])):
            return None
    return established_on_fcu_ports(output) if headers == 2 else None


def verdict(criteria):
    values = list(criteria.values())
    if any(v == 'FAIL' for v in values):
        return 'FAIL', 1
    if values and all(v == 'PASS' for v in values):
        return 'PASS', 0
    return 'NOT TESTED', 2


# --------------------------------------------------------------------------- execution

LIVE_PROBE = ('set -e; echo "### exe_sha"; sha256sum /proc/1/exe; '
              'echo "### exe_link"; readlink /proc/1/exe; '
              'echo "### cmdline"; tr "\\0" "\\n" </proc/1/cmdline; echo; '
              'echo "### stat"; cat /proc/1/stat; '
              'echo "### maps"; awk \'{print $6}\' /proc/1/maps | sort -u; '
              'echo "### param_sha"; sha256sum %s')


def execute(run, plan, manifest, approval, git):
    names = plan['names']
    evidence = run / 'evidence'
    hold_s = int(manifest['e1']['hold_s'])
    window_s = int(manifest['e1']['heartbeat_window_s'])
    criteria = {k: 'NOT TESTED' for k in (
        'E1.1_admission', 'E1.2_isolation', 'E1.3_live_identity', 'E1.4_parameters_applied',
        'E1.5_persistence_fresh', 'E1.6_disarmed_heartbeat', 'E1.7_zero_vision_ingress',
        'E1.8_cleanup')}
    criteria['E1.1_admission'] = 'PASS'
    result = dict(profile=manifest['profile'], run_id=plan['run_id'], git=git,
                  approval_sha256=(approval or {}).get('sha256'),
                  approval_reference=(approval or {}).get('reference'),
                  decision='HOLD', execution_allowed=False, forwarding_enabled=False,
                  criteria=criteria, errors=[])
    audit = (evidence / 'e1-commands.jsonl').open('x')

    def call(cmd, label, timeout=30, check=True):
        started = time.time()
        with (evidence / (label + '.txt')).open('x') as out, (evidence / (label + '.stderr.txt')).open('x') as err:
            try:
                code = subprocess.run(cmd, stdout=out, stderr=err, timeout=timeout).returncode
            except subprocess.TimeoutExpired:
                code = 'timeout'
        audit.write(json.dumps(dict(label=label, command=cmd, exit=code,
                                    wall_start=started, wall_end=time.time())) + '\n')
        audit.flush()
        if check and code != 0:
            raise Blocked('%s failed (exit %s); evidence retained' % (label, code))
        output = (evidence / (label + '.txt')).read_text()
        return output if check else (code, output)

    for kind, name in list(names.items()) + [('network', plan['network'])]:
        obj = 'network' if kind == 'network' else 'container'
        if subprocess.run(['docker', obj, 'inspect', name], capture_output=True, timeout=10).returncode == 0:
            raise Blocked('Pre-existing resource: ' + name)
    images = json.loads(call(['docker', 'image', 'inspect', manifest['images']['physics'],
                              manifest['images']['fcu']], 'images'))
    if any((i['Os'], i['Architecture']) != ('linux', 'amd64') for i in images):
        raise Blocked('Images must be linux/amd64')
    if any((run / 'state/fcu').iterdir()):
        raise Blocked('FCU state directory is not empty before start')
    criteria['E1.5_persistence_fresh'] = 'PASS'

    owner = secrets.token_hex(32)
    compose = compose_command(run) + ['-f', str(ownership_override(run, owner))]
    call(compose + ['config'], 'resolved-compose')
    initial = None
    attempted = completed = False
    pending = []
    try:
        attempted = True
        call(compose + ['up', '-d', '--no-build', '--pull', 'never', *SERVICES], 'compose-up', 90)
        observed = json.loads(call(['docker', 'inspect', '--type', 'container', *names.values()],
                                   'owned-initial'))
        if (not isinstance(observed, list) or len(observed) != len(names) or
                any(sum(owned_record(row, kind, plan, manifest, run, owner) for row in observed) != 1
                    for kind in names) or len({row['Id'] for row in observed}) != len(names)):
            raise Blocked('Initial container ownership evidence missing or contradictory')
        initial = observed
        result['expected_fcu_id'] = sitl_stop.fcu_from_records(initial)
        network = json.loads(call(['docker', 'network', 'inspect', plan['network']], 'network'))[0]
        violations = check_isolation(initial, network, plan, manifest, run)
        criteria['E1.2_isolation'] = 'FAIL' if violations else 'PASS'
        result['errors'] += violations
        if violations:
            raise RuntimeError('Isolation violation; stopping')
        paths = ' '.join(p['path'] for p in manifest['parameters']['load_order'])
        probe = ['docker', 'exec', names['fcu'], 'sh', '-c', LIVE_PROBE % paths]
        first = parse_live_identity(call(probe, 'fcu-live-identity-start'))
        for item in manifest['parameters']['load_order'][:2]:
            call(['docker', 'exec', names['fcu'], 'cat', item['path']], 'param-' + Path(item['path']).stem)
        errors = check_live_identity(first, manifest)
        if errors:
            criteria['E1.3_live_identity'] = 'FAIL'
        result['errors'] += errors
        heartbeat, sockets = [], []
        deadline = time.monotonic() + hold_s
        index = 0
        while time.monotonic() < deadline:
            index += 1
            label = 'heartbeat-%02d' % index
            code, out = call(['docker', 'exec', names['physics'], 'bash', '-lc',
                        'python3 -B /opt/integration/linux_gpu/verified_disarmed.py '
                        '--expected-system %d --expected-component %d --duration %d '
                        '--directory /run/integration/evidence/%s' % (
                            manifest['e1']['expected_system'], manifest['e1']['expected_component'],
                            window_s, label)], label, window_s + 20, check=False)
            heartbeat.append(heartbeat_status(
                code, out, manifest['e1']['expected_system'], manifest['e1']['expected_component']))
            code, tcp = call(['docker', 'exec', names['fcu'], 'cat', '/proc/net/tcp', '/proc/net/tcp6'],
                       'sockets-%02d' % index, 10, check=False)
            sockets.append(tcp_snapshot(code, tcp))
        result['heartbeat_windows'] = heartbeat
        result['fcu_port_connections'] = sockets
        criteria['E1.6_disarmed_heartbeat'] = verdict(dict(enumerate(heartbeat)))[0]
        if not sockets or any(snapshot is None for snapshot in sockets):
            result['errors'].append('TCP snapshot evidence is incomplete')
        else:
            result['tcp_evidence_complete'] = True
        foreign = [row for row in sockets if row is not None and
                   (row[5762] or row[5763] or row[5760] > 1)]
        if foreign:
            result['errors'].append('unexpected connections to FCU serial ports: %s' % foreign)
            result['foreign_fcu_connections'] = foreign
        criteria['E1.3_live_identity'] = 'NOT TESTED' if not errors else 'FAIL'
        last = parse_live_identity(call(probe, 'fcu-live-identity-end'))
        final_errors = check_live_identity(last, manifest)
        if last['pid1_starttime'] != first['pid1_starttime']:
            final_errors.append('FCU PID 1 start time changed during the window')
        criteria['E1.3_live_identity'] = 'FAIL' if errors or final_errors else 'PASS'
        result['errors'].extend(final_errors)
        completed = (not foreign and result.get('tcp_evidence_complete') is True and
                     criteria['E1.6_disarmed_heartbeat'] == 'PASS' and
                     criteria['E1.3_live_identity'] == 'PASS')
    except Blocked as exc:
        result['errors'].append(str(exc))
    except Exception as exc:  # observed violation or tool failure; evidence retained
        result['errors'].append(type(exc).__name__ + ': ' + str(exc))
    finally:
        cleanup_errors = []
        if attempted:
            try:
                records = initial
                if records is None:
                    records, cleanup_errors = recover_owned(call, plan, manifest, run, owner)
                    result['recovered_container_ids'] = [row['Id'] for row in records]
                if records:
                    from linux_gpu.run_source_runtime import stop_owned
                    cleanup_errors.extend(stop_owned(
                        [row['Name'].lstrip('/') for row in records], plan['project'], evidence,
                        lambda cmd, label, timeout=30: call(cmd, label, timeout), records,
                        before_stop=sitl_before_stop(run, evidence), drain=completed, interrupts=pending))
            except Exception as exc:
                cleanup_errors.append('INCOMPLETE: ' + str(exc))
        result['cleanup_errors'] = cleanup_errors
        if attempted:
            failed = any(e.startswith('FAIL:') for e in cleanup_errors)
            criteria['E1.8_cleanup'] = 'FAIL' if failed else ('NOT TESTED' if cleanup_errors else 'PASS')
        try:
            residue = subprocess.run(['docker', 'ps', '-a', '--filter',
                                      'label=com.docker.compose.project=' + plan['project'],
                                      '--format', '{{.ID}} {{.Names}} {{.Status}}'],
                                     capture_output=True, text=True, timeout=10)
            result['owned_after_stop'] = dict(exit=residue.returncode, rows=residue.stdout.splitlines(),
                                              stderr=residue.stderr)
            volumes = subprocess.run(['docker', 'volume', 'ls', '--filter',
                                      'label=com.docker.compose.project=' + plan['project'],
                                      '--format', '{{.Name}}'], capture_output=True, text=True, timeout=10)
            result['owned_volumes_retained'] = volumes.stdout.splitlines()
        except Exception as exc:
            result['owned_after_stop_error'] = str(exc)
        audit.close()
        if pending:
            raise pending[0]
    try:
        analyse_fcu_state(run, manifest, result, criteria)
    except (OSError, ValueError, OverflowError) as exc:
        result['errors'].append('DataFlash or FCU state evidence unavailable: ' + str(exc))
    if result.get('foreign_fcu_connections'):
        criteria['E1.7_zero_vision_ingress'] = 'FAIL'
    elif criteria['E1.7_zero_vision_ingress'] == 'PASS' and not result.get('tcp_evidence_complete'):
        criteria['E1.7_zero_vision_ingress'] = 'NOT TESTED'
    status, code = verdict(criteria)
    result['e1'] = status
    (run / 'E1_RESULT.json').write_text(json.dumps(result, indent=2, default=str) + '\n')
    return status, code


def witness_last_boot_ms(raw):
    """Newest FCU time_boot_ms seen by the read-only heartbeat witness, or None."""
    try:
        from linux_gpu.verified_disarmed import load_codec
        parser = load_codec().MAVLink(None)
        parser.robust_parsing = True
        messages = parser.parse_buffer(raw) or []
    except Exception:
        return None
    stamps = [m.time_boot_ms for m in messages if isinstance(getattr(m, 'time_boot_ms', None), int)]
    return max(stamps) if stamps else None


def analyse_fcu_state(run, manifest, result, criteria):
    state = run / 'state/fcu'
    inventory = {str(p.relative_to(state)): sha_file(p) for p in sorted(state.rglob('*')) if p.is_file()}
    result['fcu_state_after'] = inventory
    logs = sorted(state.glob('logs/*.BIN')) + sorted(state.glob('logs/*.bin'))
    if len(logs) != 1:
        result['errors'].append('expected exactly one DataFlash log, found %d' % len(logs))
        return
    evidence = run / 'evidence'
    texts = [(evidence / ('param-' + Path(p['path']).stem + '.txt')) for p in manifest['parameters']['load_order'][:2]]
    if not all(t.is_file() for t in texts):
        result['errors'].append('default parameter files were not captured from the FCU namespace')
        return
    contents = [t.read_text() for t in texts] + [(run / 'artifacts/externalnav.parm').read_text()]
    for text, item in zip(contents, manifest['parameters']['load_order']):
        if sha(text.encode()) != item['sha256']:
            result['errors'].append('captured parameter text differs: ' + item['path'])
            criteria['E1.4_parameters_applied'] = 'FAIL'
            return
    expected, origin = dataflash.merge_parm_files(contents)
    required = {manifest['parameters']['required_applied_file_index']}
    # {} when absent: log_covers_checks is then always evaluated (NOT TESTED), never skipped.
    report = dataflash.analyze_file(logs[0], expected, origin, required,
                                    min_span_s=manifest['e1']['min_log_span_sim_s'],
                                    stop_attestation=sitl_evidence.load_attestation(evidence) or {},
                                    expected_fcu_id=result.get('expected_fcu_id'))
    windows = sorted((evidence).glob('heartbeat-*/tcp.bin'))
    boot_ms = witness_last_boot_ms(windows[-1].read_bytes()) if windows else None
    report['witness_last_boot_ms'] = boot_ms
    if boot_ms is not None:
        margin_us = manifest['e1']['witness_coverage_margin_s'] * 1_000_000
        covered = report['last_time_us'] is not None and report['last_time_us'] >= boot_ms * 1000 - margin_us
        report['checks']['log_covers_witness_window'] = 'PASS' if covered else 'FAIL'
    else:
        report['checks']['log_covers_witness_window'] = 'NOT TESTED'

    (evidence / 'dataflash-e1.json').write_text(json.dumps(report, indent=2) + '\n')
    result['dataflash'] = dict(file=str(logs[0].relative_to(run)), sha256=sha_file(logs[0]),
                               checks=report['checks'])
    c = report['checks']
    # Witness coverage is an extra cross-check when SERIAL0 streams time_boot_ms;
    # its absence leaves the sim-time span check as the coverage criterion.
    integrity = (all(c[k] == 'PASS' for k in ('log_parsed', 'log_span', 'log_no_drops', 'parameters_logged',
                                              'log_covers_checks'))
                 and c['log_covers_witness_window'] != 'FAIL')
    if not integrity:
        result['errors'].append('DataFlash integrity incomplete: ' + str(report.get('parse_error') or c))
        return
    criteria['E1.4_parameters_applied'] = c['applied_parameters_match']
    if c['zero_vision_rows'] == 'FAIL' or c['never_armed'] == 'FAIL':
        criteria['E1.7_zero_vision_ingress'] = 'FAIL'
    elif c['vision_logging_sensitive'] == 'PASS' and not result.get('foreign_fcu_connections'):
        criteria['E1.7_zero_vision_ingress'] = 'PASS'
    if c['never_armed'] == 'FAIL':
        criteria['E1.6_disarmed_heartbeat'] = 'FAIL'


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--run-id', required=True, type=validate_run_id)
    p.add_argument('--manifest', type=Path, default=INTEGRATION / 'e1_gate/AMD64_R1_MANIFEST.json')
    p.add_argument('--manifest-sha256', required=True)
    p.add_argument('--runtime-candidate', type=Path, required=True)
    p.add_argument('--approval', type=Path, help='Optional private admission record; not required')
    p.add_argument('--execute', action='store_true')
    args = p.parse_args(argv)
    try:
        manifest = load_manifest(args.manifest, args.manifest_sha256)
        git = git_identity()
        approval = None
        if args.execute:
            if sys.platform != 'linux':
                raise Blocked('Linux amd64 NVIDIA host required')
            if args.approval is not None:
                approval = check_approval(args.approval, commit=git['commit'], manifest_sha=args.manifest_sha256)
                if runs_used(approval['sha256']) >= int(approval['max_runs']):
                    raise Blocked('Approval run budget exhausted')
            from linux_gpu.run_source_runtime import check_host_egl_vendor
            check_host_egl_vendor(manifest['host']['egl_vendor_file'])
        from runtime_candidate import load_candidate
        candidate = load_candidate(args.runtime_candidate)
        run, plan = prepare(args.run_id, manifest, candidate, args.runtime_candidate.resolve(),
                            approval['sha256'] if approval else None)
    except (Blocked, ValueError, OSError, KeyError, subprocess.CalledProcessError) as exc:
        print('E1 BLOCKED before start: ' + str(exc), file=sys.stderr)
        return 2
    print(run, flush=True)
    if not args.execute:
        print('PREPARED ONLY. E1 NOT TESTED; add --execute to run.')
        return 2
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt('SIGTERM')))
    try:
        status, code = execute(run, plan, manifest, approval, git)
    except Blocked as exc:
        print('E1 BLOCKED: ' + str(exc), file=sys.stderr)
        return 2
    print('E1 ' + status + ': ' + str(run / 'E1_RESULT.json'))
    return code


if __name__ == '__main__':
    sys.exit(main())
