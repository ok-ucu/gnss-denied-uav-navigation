"""E5 for AMD64-R1: DISARMED vision ingress and EKF3 fusion on the integrated stack.

The existing launch_phase1 --simulation-disarmed-vision route (simulation_vision:
run-bound permit after Docker/process inspection, explicit EKF origin, final wire
permission) under the AMD64-R1 manifest, with the E1 admission, isolation and
live FCU identity, the E4 sensor side, the SITL stop protocol and DataFlash
criteria. No ARM, mode or flight command exists in this route.

Timeline: main window until STEADY_S of FCU time with fusion -> dropout (owned
SIGTERM of the VIO; the interlock watchdog latches and the transport exits) ->
GAP_S -> recovery: a new VIO session and a new transport window in its own
durable store (the interlock admits epoch 0 only and never re-authorizes a used
store, so recovery is a new authorization, not a reopened latch) -> owned stop.

The FCU's DataFlash decides fusion: VISP/VISV, "is using external nav data",
XKF4 test ratios, ERR/MSG failsafes, loss and recovery around the dropout, and
XKF1 position against Gazebo ground truth mapped into FCU time through the
applied clock trace (evidence/applied.csv).

Exit codes: 0 run PASS, 1 FAIL, 2 BLOCKED/NOT TESTED.
"""
import argparse
from bisect import bisect_left
import json
import math
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
INTEGRATION = HERE.parent
sys.path.insert(0, str(INTEGRATION))
sys.path.insert(0, str(HERE))

import dataflash  # noqa: E402
import run_e1_gate as gate  # noqa: E402
import run_e3_r1 as e3  # noqa: E402
import vio_session  # noqa: E402

ALLOWED_EGRESS = e3.ALLOWED_EGRESS | {'SIM_SET_GPS_GLOBAL_ORIGIN', 'SIM_REQUEST_GPS_GLOBAL_ORIGIN'}
PERMIT = '/run/integration/artifacts/simulation_vision_permit.json'
DEFAULT_ORIGIN = '-35.363261,149.165230,584'   # the FCU --home of phase1.compose.yaml
SETTLE_S, STEADY_S = 10, 120                   # FCU seconds after the first VISP; then the steady window
DROPOUT_MIN_S, GAP_S, RECOVERY_S, LATCH_WAIT_S, MAIN_EXIT_S = 2, 5, 60, 10, 120
RECOVERY_LIMIT_S = 5
STEADY_WALL_CAP_S = 600
RMS_LIMIT_M, MAX_LIMIT_M = 0.3, 0.5
SERIES = dict(runs=1, steady_fcu_s=STEADY_S)
CRITERIA = ('E5.1_admission', 'E5.2_isolation', 'E5.3_fcu_live_identity', 'E5.4_overlay_runtime_identity',
            'E5.5_mount_preflight', 'E5.6_vision_received', 'E5.7_external_nav_active',
            'E5.8_innovations_no_failsafe', 'E5.9_dropout_recovery', 'E5.10_ground_truth_error',
            'E5.11_interlock_egress', 'E5.12_disarmed', 'E5.13_parameters_applied', 'E5.14_cleanup')
USING = re.compile(r'EKF3 IMU(\d) is using external nav data')


def validate_run_id(value):
    if not re.fullmatch(r'[0-9]{8}-e5[a-z0-9]+', value):
        raise ValueError('Use a new E5 run ID such as 20261212-e5a')
    return value


# --------------------------------------------------------------------------- DataFlash

def parse_bin(data):
    """The rows E5 needs; framing integrity is judged by dataflash.analyze."""
    out = dict(VISP=[], VISV=[], XKF4=[], XKF1=[], XKF3=[], MSG=[], ERR=[], PARM={})
    for name, row in dataflash.read(data):
        if name in ('VISP', 'VISV'):
            out[name].append(row['TimeUS'])
        elif name == 'XKF4':
            out[name].append((row['TimeUS'], row['C'], row['SP'], row['SV'], row['TS']))
        elif name == 'XKF1':
            out[name].append((row['TimeUS'], row['C'], row['PN'], row['PE']))
        elif name == 'XKF3':
            out[name].append((row['TimeUS'], row['C'], row['IPN'], row['IPE'], row['IVN'], row['IVE']))
        elif name == 'MSG':
            out[name].append((row['TimeUS'], row['Message']))
        elif name == 'ERR':
            out[name].append((row['TimeUS'], row['Subsys'], row['ECode']))
        elif name == 'PARM':
            out['PARM'][row['Name']] = row['Value']
    return out


def windows(visp):
    """Steady window after the first VISP and the dropout: the longest VISP gap after it."""
    if len(visp) < 2:
        return None
    start = visp[0] + SETTLE_S * 1_000_000
    end = start + STEADY_S * 1_000_000
    gaps = [(b - a, a, b) for a, b in zip(visp, visp[1:]) if a >= end]
    gap = max(gaps) if gaps else None
    return dict(steady=(start, end), dropout=None if gap is None else (gap[1], gap[2]))


def inside(t, span):
    return span[0] <= t <= span[1]


def vision_status(bin_rows, w):
    """E5.6: positive witness (also proves E1.7 sensitivity on this firmware), sustained in steady."""
    if not bin_rows['VISP'] or not bin_rows['VISV']:
        return 'FAIL', ['no VISP/VISV in the FCU log']
    if w is None or w['dropout'] is None or w['dropout'][0] < w['steady'][1]:
        return 'NOT TESTED', ['vision did not cover the steady window before the dropout']
    problems = []
    for kind in ('VISP', 'VISV'):
        rows = [t for t in bin_rows[kind] if inside(t, w['steady'])]
        if len(rows) < 2 * STEADY_S:
            problems.append('%s: %d rows in the %d s steady window' % (kind, len(rows), STEADY_S))
        gaps = [b - a for a, b in zip(rows, rows[1:])]
        if not gaps or max(gaps) > 500_000:
            problems.append('%s: gap above 0.5 s in the steady window' % kind)
    return ('FAIL' if problems else 'PASS'), problems


def external_nav_status(bin_rows, w):
    """E5.7: both EKF3 cores report external nav before the steady window; sources are ExternalNav."""
    if w is None:
        return 'NOT TESTED', ['no steady window']
    cores = {int(m.group(1)) for t, text in bin_rows['MSG'] if t < w['steady'][0]
             for m in [USING.search(text)] if m}
    problems = []
    if not {0, 1} <= cores:
        problems.append('EKF3 cores using external nav before the steady window: %s' % sorted(cores))
    for name in ('EK3_SRC1_POSXY', 'EK3_SRC1_VELXY'):
        if bin_rows['PARM'].get(name) != 6:
            problems.append('%s is %s, not 6 (ExternalNav)' % (name, bin_rows['PARM'].get(name)))
    return ('FAIL' if problems else 'PASS'), problems


def innovation_status(bin_rows, w):
    """E5.8: XKF4 SP/SV < 1 in >=99 % per core in steady; no EKF failsafe or variance report there."""
    if w is None:
        return 'NOT TESTED', ['no steady window'], {}
    problems, stats = [], {}
    for core in (0, 1):
        rows = [r for r in bin_rows['XKF4'] if r[1] == core and inside(r[0], w['steady'])]
        if len(rows) < 10:
            problems.append('core %d: only %d XKF4 samples in steady' % (core, len(rows)))
            continue
        for index, key in ((2, 'SP'), (3, 'SV')):
            share = sum(r[index] < 1.0 for r in rows) / len(rows)
            stats['core%d_%s_below_1' % (core, key)] = share
            stats['core%d_%s_max' % (core, key)] = max(r[index] for r in rows)
            if share < 0.99:
                problems.append('core %d: %s < 1 in only %.1f %%' % (core, key, 100 * share))
    for core in (0, 1):  # descriptive only; XKF3 logs innovations in 0.01 units, so tiny ones read 0
        rows = [r for r in bin_rows.get('XKF3', []) if r[1] == core and inside(r[0], w['steady'])]
        stats['core%d_max_abs_innovation_pos_vel' % core] = (
            [max(abs(r[i]) for r in rows) for i in (2, 3, 4, 5)] if rows else None)
    failsafes = [r for r in bin_rows['ERR'] if inside(r[0], w['steady']) and r[1] in (16, 17) and r[2]]
    if failsafes:
        problems.append('EKF failsafe ERR in steady: %s' % failsafes[:3])
    variance = [m for m in bin_rows['MSG'] if inside(m[0], w['steady']) and
                ('EKF variance' in m[1] or 'failsafe' in m[1].lower())]
    if variance:
        problems.append('EKF variance/failsafe message in steady: %s' % variance[:3])
    return ('FAIL' if problems else 'PASS'), problems, stats


def dropout_status(bin_rows, w, main_result, main_latches, recovery_result, dropout_host_ns):
    """E5.9: interlock latches on the VIO loss, EKF registers it, fusion returns within 5 s of new VISP.

    The VIO process also publishes /clock, so its loss may be seen first as a clock stall, a
    producer session/epoch change or the 500 ms availability watchdog; any counts if the first
    closure is not before the dropout (vio_session.latches)."""
    if w is None or w['dropout'] is None:
        return 'NOT TESTED', ['no vision dropout found after the steady window'], {}
    last, first = w['dropout']
    stats = dict(gap_s=(first - last) / 1e6)
    if None in (main_result, main_latches, recovery_result):
        return 'NOT TESTED', ['interlock evidence for the dropout missing'], stats
    problems = []
    if stats['gap_s'] < DROPOUT_MIN_S:
        problems.append('vision gap %.1f s shorter than %d s' % (stats['gap_s'], DROPOUT_MIN_S))
    latch = main_latches[0] if main_latches else None
    if (latch is None or latch[1] == 'owner shutdown' or type(dropout_host_ns) is not int
            or latch[0] < dropout_host_ns):
        problems.append('main interlock did not latch on the VIO loss: %s' % (latch,))
    else:
        stats['interlock_latch'] = dict(after_dropout_s=(latch[0] - dropout_host_ns) / 1e9, reason=latch[1])
    loss = ([t for t, text in bin_rows['MSG'] if last < t <= first and 'stopped aiding' in text] +
            [t for t, sub, code in bin_rows['ERR'] if last < t <= first and sub == 17 and code] +
            [r[0] for r in bin_rows['XKF4'] if last < r[0] <= first and r[1] == 0 and r[4] & 3])
    stats['loss_registered_us'] = min(loss) if loss else None
    if not loss:
        problems.append('EKF registered no loss during the vision gap')
    back = [t for t, text in bin_rows['MSG'] if first <= t <= first + RECOVERY_LIMIT_S * 1_000_000 and
            (m := USING.search(text)) and m.group(1) == '0']
    stats['recovered_after_s'] = (min(back) - first) / 1e6 if back else None
    if not back:
        problems.append('EKF3 IMU0 did not use external nav within %d s of the first new VISP' % RECOVERY_LIMIT_S)
    if recovery_result.get('failure') or not recovery_result.get('vision_socket_writes'):
        problems.append('recovery window failed or forwarded nothing: %s' % recovery_result.get('failure'))
    return ('FAIL' if problems else 'PASS'), problems, stats


def interpolate(xs, ys, x):
    i = bisect_left(xs, x)
    if i == 0 or i == len(xs):
        if 0 < len(xs) and xs[min(i, len(xs) - 1)] == x:
            return ys[min(i, len(xs) - 1)]
        return None
    x0, x1 = xs[i - 1], xs[i]
    return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - x0) / (x1 - x0)


def ground_truth_status(xkf1, stream, applied, w):
    """E5.10: XKF1 core 0 PN/PE vs Gazebo GT, both relative to the window start (one translation).

    GT is the vehicle's Gazebo pose in NED that the VIO logs per frame (vio/stream.jsonl
    `gt_ned`, written live, evaluation only). Its sim time maps to FCU time through the
    applied trace; no extrapolation."""
    truth = [(row['t'], row['gt_ned']) for row in stream or [] if row.get('gt_ned') is not None]
    if w is None or len(truth) < 2 or not applied:
        return 'NOT TESTED', ['ground truth or applied trace missing'], {}
    fcu = [row[1] for row in applied]
    sim = [row[0] for row in applied]
    gt_t = [t for t, _ in truth]
    north, east = [p[0] for _, p in truth], [p[1] for _, p in truth]
    errors, origin = [], None
    for t, core, pn, pe in xkf1:
        if core != 0 or not inside(t, w['steady']):
            continue
        s = interpolate(fcu, sim, t)
        gn = None if s is None else interpolate(gt_t, north, s)
        ge = None if s is None else interpolate(gt_t, east, s)
        if gn is None or ge is None:
            return 'NOT TESTED', ['ground truth does not bracket the steady window'], {}
        if origin is None:
            origin = (pn, pe, gn, ge)
        errors.append(math.hypot((pn - origin[0]) - (gn - origin[2]), (pe - origin[1]) - (ge - origin[3])))
    if len(errors) < 10:
        return 'NOT TESTED', ['too few XKF1 samples in the steady window'], {}
    stats = dict(samples=len(errors), rms_m=math.sqrt(sum(e * e for e in errors) / len(errors)),
                 max_m=max(errors))
    problems = []
    if stats['rms_m'] > RMS_LIMIT_M or stats['max_m'] > MAX_LIMIT_M:
        problems.append('horizontal error RMS %.3f m / max %.3f m above %.1f / %.1f m'
                        % (stats['rms_m'], stats['max_m'], RMS_LIMIT_M, MAX_LIMIT_M))
    return ('FAIL' if problems else 'PASS'), problems, stats


def egress_status(summaries, sockets):
    problems = []
    for name, summary in summaries.items():
        if not isinstance(summary, dict):
            return 'NOT TESTED', ['%s summary missing' % name]
        problems += ['%s: %s' % (name, p) for p in vio_session.egress_problems(summary, ALLOWED_EGRESS)]
    if not sockets or any(s is None for s in sockets):
        return ('FAIL' if problems else 'NOT TESTED'), problems + ['socket evidence incomplete']
    if not vio_session.sockets_clean(sockets):
        problems.append('FCU serial ports: expected exactly the transport on 5760: %s' % sockets)
    return ('FAIL' if problems else 'PASS'), problems


# --------------------------------------------------------------------------- execution

def fcu_now_us(run):
    try:
        rows = vio_session.applied_rows((run / 'evidence/applied.csv').read_text())
    except OSError:
        return None
    return rows[-1][1] if rows else None


def first_forward_us(run):
    rows = vio_session.read_rows(run / 'evidence/main/mapping.jsonl')
    return rows[0]['fcu_ns'] // 1000 if rows else None


def execute(run, plan, manifest, approval, git, candidate_path, origin):
    criteria = {k: 'NOT TESTED' for k in CRITERIA}
    criteria['E5.1_admission'] = 'PASS'
    result = dict(profile=manifest['profile'], stage='E5', run_id=plan['run_id'], git=git,
                  approval_sha256=(approval or {}).get('sha256'),
                  approval_reference=(approval or {}).get('reference'), origin=origin,
                  decision='HOLD', execution_allowed=False, forwarding_enabled=False,
                  criteria=criteria, errors=[], series_required=SERIES)
    s = vio_session.Session(run, plan, manifest, approval, result, criteria, 'E5')
    route = '--simulation-vision-permit ' + PERMIT
    try:
        s.start_stack()
        s.attest('E5.2_isolation', 'E5.3_fcu_live_identity', 'simulation_vision')
        s.sensors('E5.5_mount_preflight', 'E5.4_overlay_runtime_identity')
        from simulation_vision import prepare_permit
        prepare_permit(run, candidate_path, [float(v) for v in origin.split(',')], approved=True)

        main = s.transport('main', STEADY_WALL_CAP_S + 120, route)
        s.observer(STEADY_WALL_CAP_S + 300)
        time.sleep(3)
        vio_main = s.vio('vio', STEADY_WALL_CAP_S + 60)
        began, next_socket = time.monotonic(), time.monotonic() + 10
        while True:
            time.sleep(1)
            if main.poll() is not None:
                raise RuntimeError('main interlock exited before the steady window ended')
            if time.monotonic() >= next_socket:
                s.sockets.append(s.sockets_snapshot('sockets-%02d' % (len(s.sockets) + 1)))
                next_socket += 10
            first, now = first_forward_us(run), fcu_now_us(run)
            if first is not None and now is not None and now >= first + (SETTLE_S + STEADY_S + 5) * 1_000_000:
                break
            if time.monotonic() - began > STEADY_WALL_CAP_S:
                raise gate.Blocked('steady window not reached within %d s' % STEADY_WALL_CAP_S)
        result['dropout_host_ns'] = time.monotonic_ns()  # CLOCK_MONOTONIC, shared with the containers
        s.signal_pid('vio', 'state/vio.pid', 'vio-dropout')
        s.wait(vio_main, 'vio', 30)
        # A transport-level latch exits by itself; a closure inside NavigationLifecycle (the
        # clock watchdog: the VIO also publishes /clock) keeps the closed process alive. Give it
        # LATCH_WAIT_S, then stop it by its own PID. Writing its evidence takes up to ~40 s and
        # the recovery window needs its ports, so recovery starts only after a confirmed exit.
        try:
            main.wait(timeout=LATCH_WAIT_S)
        except subprocess.TimeoutExpired:
            s.signal_pid('transport', 'evidence/main/pid', 'main-stop')
        if s.wait(main, 'main', MAIN_EXIT_S) == 'timeout':
            raise gate.Blocked('main interlock did not exit within %d s after the dropout' % MAIN_EXIT_S)
        time.sleep(GAP_S)
        recovery = s.transport('recovery', RECOVERY_S, route)
        s.vio('vio-recovery', RECOVERY_S + 30)
        time.sleep(RECOVERY_S / 2)  # a snapshot at the window start would precede its own 5760 connection
        s.sockets.append(s.sockets_snapshot('sockets-recovery'))
        s.wait(recovery, 'recovery', RECOVERY_S + 30)
        s.signal_pid('vio', 'state/vio-recovery.pid', 'vio-recovery-stop')
        s.final_identity('E5.3_fcu_live_identity')
        s.completed = (criteria['E5.3_fcu_live_identity'] == 'PASS' and
                       criteria['E5.4_overlay_runtime_identity'] == 'PASS' and vio_session.sockets_clean(s.sockets))
    except gate.Blocked as exc:
        result['errors'].append(str(exc))
    except Exception as exc:  # observed violation or tool failure; evidence retained
        result['errors'].append(type(exc).__name__ + ': ' + str(exc))
    finally:
        s.finish('E5.14_cleanup')
    analyse(run, result, criteria, s)
    status, code = gate.verdict(criteria)
    result['e5_run'] = status
    (run / 'E5_RESULT.json').write_text(json.dumps(result, indent=2, default=str) + '\n')
    return status, code


def analyse(run, result, criteria, session):
    ev = run / 'evidence'
    summaries = {k: vio_session.read_json(ev / k / 'summary.json') for k in ('main', 'recovery')}
    simulation = {k: vio_session.read_json(ev / k / 'simulation_result.json') for k in ('main', 'recovery')}
    result['transport'], result['simulation'] = summaries, simulation
    result['fcu_port_connections'] = session.sockets
    criteria['E5.11_interlock_egress'], problems = egress_status(summaries, session.sockets)
    result['errors'] += problems
    disarmed = e3.disarmed_status(summaries)
    witness = session.dataflash()  # E1.4 parameters, never armed, log integrity (VIS* rows are expected here)
    criteria['E5.13_parameters_applied'] = witness['E1.4_parameters_applied']
    criteria['E5.12_disarmed'] = 'FAIL' if witness['E1.6_disarmed_heartbeat'] == 'FAIL' else disarmed
    checks = (result.get('dataflash') or {}).get('checks') or {}
    if not all(checks.get(k) == 'PASS' for k in ('log_parsed', 'log_no_drops', 'log_covers_checks')):
        result['errors'].append('DataFlash integrity incomplete; fusion criteria NOT TESTED')
        return
    bin_rows = parse_bin((run / result['dataflash']['file']).read_bytes())
    w = windows(bin_rows['VISP'])
    result['windows_us'] = w
    criteria['E5.6_vision_received'], problems = vision_status(bin_rows, w)
    result['errors'] += problems
    criteria['E5.7_external_nav_active'], problems = external_nav_status(bin_rows, w)
    result['errors'] += problems
    criteria['E5.8_innovations_no_failsafe'], problems, result['innovations'] = innovation_status(bin_rows, w)
    result['errors'] += problems
    criteria['E5.9_dropout_recovery'], problems, result['dropout'] = dropout_status(
        bin_rows, w, simulation['main'], vio_session.latches(ev / 'main'), simulation['recovery'],
        result.get('dropout_host_ns'))
    result['errors'] += problems
    try:
        applied = vio_session.applied_rows((ev / 'applied.csv').read_text())
    except OSError:
        applied = None
    criteria['E5.10_ground_truth_error'], problems, result['ground_truth'] = ground_truth_status(
        bin_rows['XKF1'], vio_session.read_rows(ev / 'vio/stream.jsonl'), applied, w)
    result['errors'] += problems


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--run-id', required=True, type=validate_run_id)
    vio_session.main_args(p, 'E5', None, None)
    p.add_argument('--origin', default=DEFAULT_ORIGIN, help='Explicit lat,lon,alt_m simulation EKF origin')
    args = p.parse_args(argv)
    try:
        from simulation_vision import origin_values
        origin_values([float(v) for v in args.origin.split(',')])
        manifest = gate.load_manifest(args.manifest, args.manifest_sha256)
        git = gate.git_identity()
        approval = None
        if args.execute:
            if sys.platform != 'linux':
                raise gate.Blocked('Linux amd64 NVIDIA host required')
            if args.approval is not None:
                approval = gate.check_approval(args.approval, commit=git['commit'],
                                               manifest_sha=args.manifest_sha256, scope='E5')
                used = sum(1 for f in gate.RUNS.glob('*/E5_PLAN.json')
                           if json.loads(f.read_text()).get('approval_sha256') == approval['sha256'])
                if used >= int(approval['max_runs']):
                    raise gate.Blocked('Approval run budget exhausted')
            from linux_gpu.run_source_runtime import check_host_egl_vendor
            check_host_egl_vendor(manifest['host']['egl_vendor_file'])
        from runtime_candidate import load_candidate
        candidate = load_candidate(args.runtime_candidate)
        run, plan = vio_session.prepare('E5', args.run_id, manifest, candidate, args.runtime_candidate.resolve(),
                                        approval['sha256'] if approval else None)
    except (gate.Blocked, ValueError, OSError, KeyError, subprocess.CalledProcessError) as exc:
        print('E5 BLOCKED before start: ' + str(exc), file=sys.stderr)
        return 2
    print(run, flush=True)
    if not args.execute:
        print('PREPARED ONLY. E5 NOT TESTED; add --execute to run.')
        return 2
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt('SIGTERM')))
    try:
        status, code = execute(run, plan, manifest, approval, git, args.runtime_candidate.resolve(), args.origin)
    except gate.Blocked as exc:
        print('E5 BLOCKED: ' + str(exc), file=sys.stderr)
        return 2
    print('E5 run ' + status + ': ' + str(run / 'E5_RESULT.json'))
    return code


if __name__ == '__main__':
    sys.exit(main())
