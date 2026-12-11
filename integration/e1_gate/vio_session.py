"""Shared AMD64-R1 session for E4 (capture-only) and E5 (DISARMED vision ingress).

Four services of phase1.compose.yaml (NVIDIA overlay): physics, fcu, vio (the
physics image, VIO and sensor bridges) and transport (MAVROS + interlock). The
same admission, isolation, live FCU identity, overlay attestation, owned stop
and DataFlash witness as E1/E3; the sensor side follows run_phase1_validation
(measured gimbal mount, ground fixture, camera bridge, observer, VIO stream with
--isolated-imu). Every transport window authorizes once in its own durable
store (/var/lib/phase1-guard/<label>), so a later window never inherits or
reuses an earlier window's state.

The stage modules (run_e4_r1, run_e5_r1) own the timeline and the criteria.
"""
import json
from pathlib import Path
import secrets
import shutil
import subprocess
import time
import uuid

import run_e1_gate as gate
import run_e3_r1 as e3

SERVICES = ('physics', 'fcu', 'vio', 'transport')
ROS = e3.ROS
PATCHED = e3.PATCHED
CAMERA = '/world/iris_runway/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/image'
MOUNT_PROBE = '/opt/integration/isolated_blockers/20261109_a/code/probe_experiment.py'
GUARD = '/var/lib/phase1-guard'
CONTROL = '/var/lib/phase1-control'


def with_vio_image(manifest):
    """The vio service runs the physics image; owned-record checks look it up by kind."""
    return dict(manifest, images=dict(manifest['images'], vio=manifest['images']['physics']))


def prepare(stage, run_id, manifest, candidate, candidate_path, approval_sha=None):
    from launch_phase1 import verified_file
    run, plan = gate.prepare(run_id, manifest, candidate, candidate_path, approval_sha)
    (run / 'E1_PLAN.json').unlink()  # an E4/E5 session, not an E1 attempt
    # The renderer preflight compares the live gimbal SDF with this recorded original (as launch_phase1).
    shutil.copyfile(verified_file('evidence/patched_c_gimbal_original.sdf'),
                    run / 'evidence/integrated_gimbal_original.sdf')
    identity = json.loads((run / 'artifacts/run_identity.json').read_text())
    identity.update(clock_epoch=str(uuid.uuid4()), reference_nonce=str(uuid.uuid4()),
                    scope='%s: physics+FCU+VIO+transport' % stage)
    (run / 'artifacts/run_identity.json').write_text(json.dumps(identity, indent=2) + '\n')
    plan.update(stage=stage, services=list(SERVICES), overlay=str(candidate['overlay']),
                names={k: 'gnss-p1-%s-%s' % (k, run_id) for k in SERVICES},
                volumes={GUARD: 'gnss-p1-guard-' + run_id, CONTROL: 'gnss-p1-control-' + run_id})
    (run / ('%s_PLAN.json' % stage)).write_text(json.dumps(plan, indent=2) + '\n')
    return run, plan


def ownership_override(run, token, stage):
    path = run / ('%s-owner.compose.json' % stage.lower())
    with path.open('x') as output:
        json.dump({'services': {k: {'labels': {gate.OWNER_LABEL: token}} for k in SERVICES}}, output)
    return path


# --------------------------------------------------------------------------- pure checks

def check_vio(row, physics_id, plan, manifest, run):
    """The vio container: physics image, physics netns, no GPU/ports/privilege, exact mounts."""
    errors, host = [], row['HostConfig']
    if row['Image'] != manifest['images']['physics']:
        errors.append('vio: image ID differs from the manifest physics image')
    if host.get('NetworkMode') != 'container:' + physics_id:
        errors.append('vio: not in the physics network namespace')
    if host.get('Privileged') or host.get('CapAdd') or host.get('Devices') or host.get('PidMode'):
        errors.append('vio: privileged/capability/device/pid sharing present')
    if host.get('PortBindings') or host.get('PublishAllPorts'):
        errors.append('vio: host ports published')
    if [d for d in host.get('DeviceRequests') or [] if d.get('Count') or d.get('DeviceIDs')]:
        errors.append('vio: GPU request')
    if not row['State'].get('Running'):
        errors.append('vio: not running')
    mounts = {m['Destination']: m for m in row.get('Mounts', [])}
    binds = {'/opt/integration': (str(gate.INTEGRATION), False), '/run/integration': (str(run), True),
             '/opt/vio': (str(run / 'artifacts/vio'), False)}
    if set(mounts) != set(binds) | {CONTROL}:
        errors.append('vio: mount set differs: %s' % sorted(mounts))
    for dest, (source, rw) in binds.items():
        m = mounts.get(dest)
        if m and (m.get('Type') != 'bind' or m.get('Source') != source or bool(m.get('RW')) != rw):
            errors.append('vio: mount %s differs' % dest)
    m = mounts.get(CONTROL)
    if m and (m.get('Type') != 'volume' or m.get('Name') != plan['volumes'][CONTROL]):
        errors.append('vio: volume %s differs' % CONTROL)
    return errors


def mount_errors(summary):
    """Measured gimbal preflight, the same acceptance as launch_phase1."""
    if not isinstance(summary, dict):
        return ['mount summary missing']
    errors = []
    if summary.get('mount_status') != 'PASS':
        errors.append('mount status %s' % summary.get('mount_status'))
    if not summary.get('settled_snapshots'):
        errors.append('no settled mount snapshots')
    angles = summary.get('max_angles_deg') or []
    if not angles or max(angles) > 1:
        errors.append('mount angle above 1 deg or unmeasured: %s' % angles)
    if summary.get('unexpected_commands'):
        errors.append('unexpected gimbal commands observed')
    return errors


def read_rows(path):
    try:
        with Path(path).open() as source:
            return [json.loads(line) for line in source if line.strip()]
    except (OSError, ValueError):
        return None


def read_json(path):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return None


def latches(window_dir):
    """Every interlock closure of one transport window, (host_ns, reason), time-ordered.

    phase1_transport logs its own closures as events.jsonl latched_closed; a closure inside
    NavigationLifecycle (e.g. its clock watchdog) appears only as the stages.jsonl
    lifecycle_block mark. None if neither file exists."""
    found, seen = [], False
    for name, event, key in (('events.jsonl', 'latched_closed', 'event'), ('stages.jsonl', 'lifecycle_block', 'stage')):
        try:
            with (Path(window_dir) / name).open() as source:
                seen = True
                for line in source:
                    if event not in line:
                        continue
                    try:
                        row = json.loads(line)
                    except ValueError:
                        continue
                    if row.get(key) == event and type(row.get('host_ns')) is int:
                        found.append((row['host_ns'], row.get('reason')))
        except OSError:
            continue
    return sorted(found) if seen else None


def egress_problems(summary, allowed):
    if not isinstance(summary, dict):
        return ['transport summary missing']
    extra = set(summary.get('fcu_egress') or {}) - set(allowed)
    problems = ['disallowed FCU egress %s' % sorted(extra)] if extra else []
    if summary.get('armed_samples'):
        problems.append('ARMED heartbeat observed')
    return problems


def sockets_clean(sockets):
    return bool(sockets) and not any(s is None or s[5762] or s[5763] or s[5760] != 1 for s in sockets)


def applied_rows(text):
    """(source_s, fcu_us, host_ns) rows of evidence/applied.csv; incomplete tail ignored."""
    rows = []
    for line in text.splitlines(keepends=True):
        if not line.endswith('\n'):
            break
        fields = line.strip().split(',')
        try:
            rows.append((float(fields[0]), int(fields[4]), int(fields[6])))
        except (IndexError, ValueError):
            continue
    return rows


# --------------------------------------------------------------------------- live session

class Session:
    """Owns the compose project of one run: start, attest, run children, stop."""

    def __init__(self, run, plan, manifest, approval, result, criteria, prefix):
        self.run, self.plan, self.manifest = run, plan, manifest
        self.owned_manifest = with_vio_image(manifest)
        self.approval, self.result, self.criteria, self.prefix = approval, result, criteria, prefix
        self.names, self.evidence = plan['names'], run / 'evidence'
        self.audit = (self.evidence / ('%s-commands.jsonl' % prefix.lower())).open('x')
        self.children, self.sockets, self.pending = [], [], []
        self.initial, self.attempted, self.completed = None, False, False
        self.fixture = False
        self.first_identity = None

    # ---- primitives
    def call(self, cmd, label, timeout=30, check=True):
        started = time.time()
        with (self.evidence / (label + '.txt')).open('x') as out, \
                (self.evidence / (label + '.stderr.txt')).open('x') as err:
            try:
                code = subprocess.run(cmd, stdout=out, stderr=err, timeout=timeout).returncode
            except subprocess.TimeoutExpired:
                code = 'timeout'
        self.audit.write(json.dumps(dict(label=label, command=cmd, exit=code, wall_start=started,
                                         wall_end=time.time())) + '\n')
        self.audit.flush()
        if check and code != 0:
            raise gate.Blocked('%s failed (exit %s); evidence retained' % (label, code))
        output = (self.evidence / (label + '.txt')).read_text()
        return output if check else (code, output)

    def start(self, label, kind, shell):
        out = (self.evidence / (label + '.console.txt')).open('x')
        cmd = ['docker', 'exec', self.names[kind], 'bash', '-lc', shell]
        child = subprocess.Popen(cmd, stdout=out, stderr=subprocess.STDOUT)
        self.children.append((label, child, out))
        self.audit.write(json.dumps(dict(event='start', label=label, command=cmd, wall=time.time())) + '\n')
        self.audit.flush()
        return child

    def wait(self, child, label, timeout):
        try:
            code = child.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            child.kill()
            code = 'timeout'
        self.result.setdefault('process_exits', {})[label] = code
        return code

    def signal_pid(self, kind, pid_file, label):
        """SIGTERM one owned process by the PID it wrote into the run directory."""
        try:
            pid = int((self.run / pid_file).read_text())
        except (OSError, ValueError):
            return False
        if pid <= 1:
            return False
        code, _ = self.call(['docker', 'exec', self.names[kind], 'kill', '-TERM', str(pid)], label, 10, check=False)
        return code == 0

    def sockets_snapshot(self, label):
        code, tcp = self.call(['docker', 'exec', self.names['fcu'], 'cat', '/proc/net/tcp', '/proc/net/tcp6'],
                              label, 10, check=False)
        return gate.tcp_snapshot(code, tcp)

    # ---- startup and attestation
    def start_stack(self):
        for kind, name in list(self.names.items()) + [('network', self.plan['network'])]:
            obj = 'network' if kind == 'network' else 'container'
            if subprocess.run(['docker', obj, 'inspect', name], capture_output=True, timeout=10).returncode == 0:
                raise gate.Blocked('Pre-existing resource: ' + name)
        images = json.loads(self.call(['docker', 'image', 'inspect', *[self.manifest['images'][k] for k in
                                                                        ('physics', 'fcu', 'transport')]], 'images'))
        if any((i['Os'], i['Architecture']) != ('linux', 'amd64') for i in images):
            raise gate.Blocked('Images must be linux/amd64')
        if any((self.run / 'state/fcu').iterdir()):
            raise gate.Blocked('FCU state directory is not empty before start')
        self.owner = secrets.token_hex(32)
        self.compose = gate.compose_command(self.run) + ['-f', str(ownership_override(self.run, self.owner,
                                                                                         self.prefix))]
        self.call(self.compose + ['config'], 'resolved-compose')
        self.attempted = True
        self.call(self.compose + ['up', '-d', '--no-build', '--pull', 'never', *SERVICES], 'compose-up', 120)
        observed = json.loads(self.call(['docker', 'inspect', '--type', 'container', *self.names.values()],
                                        'owned-initial'))
        if (not isinstance(observed, list) or len(observed) != len(self.names) or
                any(sum(gate.owned_record(r, k, self.plan, self.owned_manifest, self.run, self.owner)
                        for r in observed) != 1 for k in self.names)):
            raise gate.Blocked('Initial container ownership evidence missing or contradictory')
        self.initial = observed
        self.by_kind = {k: next(r for r in observed if r['Name'] == '/' + n) for k, n in self.names.items()}
        self.result['expected_fcu_id'] = self.by_kind['fcu']['Id']

    def attest(self, isolation_key, identity_key, imports):
        network = json.loads(self.call(['docker', 'network', 'inspect', self.plan['network']], 'network'))[0]
        sub = dict(self.plan, names={k: self.names[k] for k in ('physics', 'fcu')})
        physics_id = self.by_kind['physics']['Id']
        violations = gate.check_isolation([self.by_kind['physics'], self.by_kind['fcu']], network, sub,
                                          self.manifest, self.run)
        violations += e3.check_transport(self.by_kind['transport'], physics_id, self.plan, self.manifest, self.run)
        violations += check_vio(self.by_kind['vio'], physics_id, self.plan, self.manifest, self.run)
        self.criteria[isolation_key] = 'FAIL' if violations else 'PASS'
        self.result['errors'] += violations
        if violations:
            raise RuntimeError('Isolation violation; stopping')
        self.call(['docker', 'exec', self.names['transport'], 'bash', '-lc', PATCHED + 'python3 -B -c '
                   '"import rclpy, mavros_msgs.msg, phase1_transport, %s"' % imports], 'transport-imports', 60)
        paths = ' '.join(p['path'] for p in self.manifest['parameters']['load_order'])
        self.identity_probe = ['docker', 'exec', self.names['fcu'], 'sh', '-c', gate.LIVE_PROBE % paths]
        first = gate.parse_live_identity(self.call(self.identity_probe, 'fcu-live-identity-start'))
        for item in self.manifest['parameters']['load_order'][:2]:
            self.call(['docker', 'exec', self.names['fcu'], 'cat', item['path']], 'param-' + Path(item['path']).stem)
        errors = gate.check_live_identity(first, self.manifest)
        if errors:
            self.criteria[identity_key] = 'FAIL'
            self.result['errors'] += errors
            raise RuntimeError('FCU live identity failed; no permit')
        self.first_identity = first
        return first

    def final_identity(self, identity_key):
        last = gate.parse_live_identity(self.call(self.identity_probe, 'fcu-live-identity-end'))
        errors = gate.check_live_identity(last, self.manifest)
        if last['pid1_starttime'] != self.first_identity['pid1_starttime']:
            errors.append('FCU PID 1 start time changed during the session')
        self.criteria[identity_key] = 'FAIL' if errors else 'PASS'
        self.result['errors'] += errors

    def sensors(self, mount_key, overlay_key):
        """Renderer, measured mount, ground fixture, camera bridge, MAVROS, overlay maps."""
        from linux_gpu.run_source_runtime import renderer_preflight
        renderer_preflight(self.names['physics'], self.manifest['host']['egl_vendor_file'],
                           lambda cmd, label, timeout: self.call(cmd, label, timeout))
        self.call(['docker', 'exec', self.names['physics'], 'bash', '-lc', ROS + 'exec python3 -B ' + MOUNT_PROBE +
                   ' --run /run/integration --variant integrated --duration 30'], 'mount', 180)
        summary = read_json(self.evidence / 'integrated/summary.json')
        errors = mount_errors(summary)
        self.criteria[mount_key] = 'FAIL' if errors else 'PASS'
        self.result['errors'] += errors
        if errors:
            raise RuntimeError('Measured mount HOLD; no VIO started')
        shutil.copyfile(self.evidence / 'integrated/summary.json', self.run / 'artifacts/mount_calibration.json')
        self.call(['docker', 'exec', self.names['vio'], 'bash', '-lc', ROS + 'python3 -B '
                   '/opt/integration/vio_ground_fixture.py create --directory /run/integration/artifacts/fixture '
                   '--size-m 1 --tile-size-m .02'], 'fixture-create', 60)
        self.fixture = True
        self.start('camera_bridge', 'vio', ROS + 'exec ros2 run ros_gz_bridge parameter_bridge %s@sensor_msgs/msg/'
                   'Image[gz.msgs.Image --ros-args -r __node:=phase1_camera_bridge' % CAMERA)
        self.start('mavros', 'transport', PATCHED + 'echo $$ > /run/integration/state/mavros.pid; exec '
                   '/opt/ros/jazzy/lib/mavros/mavros_node --ros-args --params-file '
                   '/opt/integration/phase1_capture_mavros.yaml')
        time.sleep(10)
        overlay = e3.check_overlay(self.call(['docker', 'exec', self.names['transport'], 'bash', '-c',
                                              e3.OVERLAY_PROBE], 'overlay-maps', 15, check=False)[1],
                                   self.manifest['overlay']['binary_sha256'])
        self.criteria[overlay_key] = 'FAIL' if overlay else 'PASS'
        self.result['errors'] += overlay
        self.cpu_stat('start')

    def cpu_stat(self, label):
        """Diagnostic only: cgroup CPU throttling of every service (a quota stall shows as nr_throttled)."""
        for kind in SERVICES:
            self.call(['docker', 'exec', self.names[kind], 'cat', '/sys/fs/cgroup/cpu.stat'],
                      'cpu-stat-%s-%s' % (label, kind), 10, check=False)

    def transport(self, label, duration, route_args):
        """One interlock window in its own durable store; MAVROS death latches it."""
        return self.start(label, 'transport', PATCHED + 'export PHASE1_GUARD_STATE_DIR=%s/%s; exec python3 -B '
                          '/opt/integration/phase1_transport.py --run /run/integration --duration %d '
                          '--output-name %s --mavros-pid-file /run/integration/state/mavros.pid %s'
                          % (GUARD, label, duration, label, route_args))

    def observer(self, duration):
        return self.start('observer', 'vio', ROS + 'exec python3 -B /opt/integration/observe_frame_bridge.py '
                          '--directory /run/integration/evidence/observer --duration %d '
                          '--output-topic /integration/phase1/odometry_enu' % duration)

    def vio(self, label, duration):
        """VIO stream with the isolated IMU receiver; PID file for an owned SIGTERM."""
        return self.start(label, 'vio', ROS + 'echo $$ > /run/integration/state/%s.pid; exec python3 -B '
                          '/opt/integration/run_vio_stream.py --vio-dir /opt/vio --output-dir '
                          '/run/integration/evidence/%s --duration %d --ground-z .001 --mount-calibration '
                          '/run/integration/artifacts/mount_calibration.json --profile --async-diagnostics '
                          '--reliable-camera --isolated-imu --min-odom-subscribers 2 --min-epoch-subscribers 1'
                          % (label, label, duration))

    def physics_reset(self):
        self.call(['docker', 'exec', self.names['physics'], 'bash', '-lc', ROS + 'python3 -B '
                   '/opt/integration/phase1_control.py reset --expected-partition ' + self.plan['network'] +
                   ' --output /run/integration/evidence/reset.json'], 'physics-reset', 30, check=False)

    # ---- teardown
    def finish(self, cleanup_key):
        if self.initial is not None:
            self.cpu_stat('end')
        for label, child, out in self.children:
            if child.poll() is None:
                child.terminate()
        if self.fixture:
            self.call(['docker', 'exec', self.names['vio'], 'bash', '-lc', ROS + 'python3 -B '
                       '/opt/integration/vio_ground_fixture.py remove --directory '
                       '/run/integration/artifacts/fixture'], 'fixture-remove', 30, check=False)
        cleanup_errors = []
        if self.attempted:
            try:
                records = self.initial
                if records is None:
                    records, cleanup_errors = gate.recover_owned(self.call, self.plan, self.owned_manifest,
                                                                 self.run, self.owner)
                if records:
                    from linux_gpu.run_source_runtime import stop_owned
                    cleanup_errors.extend(stop_owned(
                        [r['Name'].lstrip('/') for r in records], self.plan['project'], self.evidence,
                        lambda cmd, label, timeout=30: self.call(cmd, label, timeout), records,
                        before_stop=gate.sitl_before_stop(self.run, self.evidence), drain=self.completed,
                        interrupts=self.pending))
            except Exception as exc:
                cleanup_errors.append('INCOMPLETE: ' + str(exc))
            failed = any(e.startswith('FAIL:') for e in cleanup_errors)
            self.criteria[cleanup_key] = 'FAIL' if failed else ('NOT TESTED' if cleanup_errors else 'PASS')
        self.result['cleanup_errors'] = cleanup_errors
        for label, child, out in self.children:
            try:
                child.wait(timeout=10)
            except subprocess.TimeoutExpired:
                child.kill()
            out.close()
        self.audit.close()
        if self.pending:
            raise self.pending[0]

    def dataflash(self):
        """E1 FCU-state witness; returns (witness, report) for the stage criteria."""
        witness = {'E1.4_parameters_applied': 'NOT TESTED', 'E1.6_disarmed_heartbeat': 'PASS',
                   'E1.7_zero_vision_ingress': 'NOT TESTED'}
        if not sockets_clean(self.sockets):
            self.result['foreign_fcu_connections'] = [s for s in self.sockets
                                                      if s is None or s[5762] or s[5763] or s[5760] != 1]
        try:
            gate.analyse_fcu_state(self.run, self.manifest, self.result, witness)
        except (OSError, ValueError, OverflowError) as exc:
            self.result['errors'].append('DataFlash or FCU state evidence unavailable: ' + str(exc))
        return witness


def main_args(p, stage, default_hold, holds):
    p.add_argument('--manifest', type=Path, default=gate.INTEGRATION / 'e1_gate/AMD64_R1_MANIFEST.json')
    p.add_argument('--manifest-sha256', required=True)
    p.add_argument('--runtime-candidate', type=Path, required=True)
    if holds:
        p.add_argument('--hold-s', type=int, default=default_hold, choices=holds)
    p.add_argument('--approval', type=Path, help='Optional private %s admission record; not required' % stage)
    p.add_argument('--execute', action='store_true')
