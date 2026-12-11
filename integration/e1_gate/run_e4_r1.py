"""E4 for AMD64-R1: capture-only session on the integrated stack, NO FCU vision.

physics + fcu + vio + transport of phase1.compose.yaml (NVIDIA overlay). VIO
publishes ROS odometry; phase1_transport runs with --capture-only-permit
(capture_only_route.CaptureOnlyRoute, the firmware attested live in this
session), authorizes one reference, publishes to MAVROS and checks every
VISION_* packet MAVROS puts on the wire. fcu_allowed admits TIMESYNC only, so
no vision packet can reach the FCU; DataFlash (VISO_TYPE 1) is the FCU-side
witness of that.

Session: admission, isolation of all four containers, FCU identity -> permit ->
renderer and measured mount -> ground fixture, camera bridge, MAVROS, overlay
maps -> one capture window: WARMUP_S, the declared --hold-s with TCP snapshots,
then a physics reset on the same authorized stream (latch, nothing valid after
the reset takes effect) -> FCU identity, owned stop, DataFlash witness. The
E4.6-E4.8 window ends at the reset request; E4.9 judges what follows it.

Exit codes: 0 run PASS, 1 FAIL, 2 BLOCKED/NOT TESTED.
"""
import argparse
import json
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

import run_e1_gate as gate  # noqa: E402
import run_e3_r1 as e3  # noqa: E402
import vio_session  # noqa: E402
from capture_only_route import SCOPE as PERMIT_SCOPE, PERMIT_NAME  # noqa: E402
from vio_latency_contract import SOURCE_PUBLICATION_MAX_AGE_S  # noqa: E402

ALLOWED_EGRESS = e3.ALLOWED_EGRESS
WARMUP_S = 30                      # VIO readiness and clock proof before the declared window
RESET_TAIL_S = 15                  # the same window keeps running this long after the reset request
TRANSPORT_FRESHNESS_NS = 200_000_000
MAX_GAP_NS = 500_000_000
SERIES = dict(short_runs=3, short_hold_s=60, long_runs=1, long_hold_s=240)
CRITERIA = ('E4.1_admission', 'E4.2_isolation', 'E4.3_fcu_live_identity', 'E4.4_overlay_runtime_identity',
            'E4.5_mount_preflight', 'E4.6_both_channels_complete', 'E4.7_freshness_and_gaps',
            'E4.8_permission_deadlines', 'E4.9_reset_no_stale', 'E4.10_zero_vision_egress',
            'E4.11_disarmed', 'E4.12_dataflash_zero_vision', 'E4.13_parameters_applied', 'E4.14_cleanup')


def validate_run_id(value):
    if not re.fullmatch(r'[0-9]{8}-e4[a-z0-9]+', value):
        raise ValueError('Use a new E4 run ID such as 20261212-e4a')
    return value


# --------------------------------------------------------------------------- pure checks

def increasing(values):
    return all(b > a for a, b in zip(values, values[1:]))


def channels_status(summary, odom, mapping, wire, publications, hold_s):
    """E4.6: VIO -> interlock -> MAVROS -> wire, every pair on both channels, ordered stamps."""
    if not isinstance(summary, dict) or None in (odom, mapping, wire, publications):
        return 'NOT TESTED', ['main capture evidence missing']
    problems = []
    pairs = summary.get('mapped_pairs') or 0
    if pairs < max(100, 2 * hold_s):
        problems.append('too few mapped pairs: %d' % pairs)
    if not odom:
        return 'FAIL', problems + ['no VIO odometry reached the interlock']
    received = {row['acquisition_ns'] for row in odom}
    lo, hi = min(received), max(received)
    published = [round(row['t'] * 1e9) for row in publications]
    missing = [t for t in published if lo <= t <= hi and t not in received]
    if missing:
        problems.append('%d VIO publications never reached the interlock' % len(missing))
    if not increasing([row['acquisition_ns'] for row in odom]):
        problems.append('odometry acquisition stamps not strictly increasing')
    if not increasing([row['fcu_ns'] for row in mapping]):
        problems.append('mapped FCU stamps not strictly increasing')
    valid = {}
    for row in wire:
        if row.get('valid_capture'):
            valid.setdefault(row['message']['mavpackettype'], []).append(row['message']['usec'])
    for kind in ('VISION_POSITION_ESTIMATE', 'VISION_SPEED_ESTIMATE'):
        stamps = valid.get(kind, [])
        if not increasing(stamps):
            problems.append(kind + ': wire stamps not strictly increasing')
        if len(stamps) < pairs - 1:  # the last pair may be in flight at the window end
            problems.append('%s: %d valid on the wire for %d mapped pairs' % (kind, len(stamps), pairs))
    return ('FAIL' if problems else 'PASS'), problems


def freshness_status(stream, mapping, odom):
    """E4.7: source age <=157 ms, transport freshness <=200 ms, availability gaps <=500 ms."""
    if None in (stream, mapping, odom) or not mapping:
        return 'NOT TESTED', ['freshness evidence missing'], {}
    ages = [row['post_enqueue_age_sim_s'] for row in stream
            if row.get('published') and row.get('post_enqueue_age_sim_s') is not None]
    fresh = [row['source_clock_ns'] - row['acquisition_ns'] for row in mapping]
    start = mapping[0]['approved_host_ns']
    hosts = [row['callback_entry_host_ns'] for row in odom if row['callback_entry_host_ns'] >= start]
    gaps = [b - a for a, b in zip(hosts, hosts[1:])]
    stats = dict(max_source_age_s=max(ages, default=None), max_transport_freshness_ns=max(fresh),
                 max_uncertainty_ns=max(row['uncertainty_ns'] for row in mapping),
                 max_odom_gap_ns=max(gaps, default=None))
    problems = []
    if not ages or max(ages) > SOURCE_PUBLICATION_MAX_AGE_S:
        problems.append('VIO source age above %.3f s or unmeasured' % SOURCE_PUBLICATION_MAX_AGE_S)
    if max(fresh) > TRANSPORT_FRESHNESS_NS or min(fresh) < -5_000_000:
        problems.append('transport freshness outside [-5, 200] ms')
    if stats['max_uncertainty_ns'] > 20_000_000:
        problems.append('mapping uncertainty above 20 ms')
    if not gaps or max(gaps) > MAX_GAP_NS:
        problems.append('odometry availability gap above 500 ms or unmeasured')
    return ('FAIL' if problems else 'PASS'), problems, stats


def deadline_status(mapping, wire, closures):
    """E4.8: every valid packet inside its ORIGINAL permission; the window never closed early.

    `closures` are vio_session.latches rows before the reset request (transport and
    NavigationLifecycle closures alike)."""
    if None in (mapping, wire, closures):
        return 'NOT TESTED', ['permission evidence missing']
    problems = []
    original = {row['fcu_ns'] // 1000: row['allowed_host_deadline_ns'] for row in mapping}
    for row in wire:
        if not row.get('valid_capture'):
            problems.append('invalid wire packet: %s' % row.get('reason'))
            continue
        usec, deadline = row['message']['usec'], row.get('deadline_host_ns')
        if deadline is None or original.get(usec) != deadline:
            problems.append('wire packet %s lacks its original permission' % usec)
        elif row['checked_host_ns'] > deadline:
            problems.append('wire packet %s checked after its deadline' % usec)
    early = [c for c in closures if c[1] != 'owner shutdown']
    if early:
        problems.append('capture window latched early: %s' % early[0][1])
    return ('FAIL' if problems else 'PASS'), problems[:20]


def before(rows, key, cutoff):
    return None if rows is None else [row for row in rows if cutoff is None or row[key] < cutoff]


def reset_status(mapping, closures, wire, reset_record):
    """E4.9: the authorized stream meets a physics reset: it latches and nothing is valid afterwards."""
    if None in (mapping, closures, wire) or not isinstance(reset_record, dict):
        return 'NOT TESTED', ['reset evidence missing']
    started, ended = reset_record.get('start_host_ns'), reset_record.get('end_host_ns')
    if type(started) is not int or type(ended) is not int:
        return 'NOT TESTED', ['reset request/completion time missing']
    problems = []
    latch = closures[0] if closures else None
    if latch is not None and latch[0] < started:
        return 'NOT TESTED', ['window latched before the reset: %s' % latch[1]]
    if not any(row['approved_host_ns'] < started for row in mapping):
        return 'NOT TESTED', ['no authorized pair before the reset']
    if latch is None or latch[1] == 'owner shutdown':
        problems.append('physics reset did not latch the interlock')
    # Packets acquired before the reset may still pass while the reset request is in
    # flight; from the latch or the completed reset on, nothing may be valid.
    effective = min(ended, latch[0]) if latch is not None else ended
    late = [row for row in wire if row.get('valid_capture') and row['arrival_host_ns'] >= effective]
    if late:
        problems.append('%d wire packets validated after the reset took effect' % len(late))
    return ('FAIL' if problems else 'PASS'), problems


def egress_status(summaries, wire_rows, sockets):
    problems = []
    for name, summary in summaries.items():
        if not isinstance(summary, dict):
            return 'NOT TESTED', ['%s summary missing' % name]
        problems += ['%s: %s' % (name, p) for p in vio_session.egress_problems(summary, ALLOWED_EGRESS)]
        if summary.get('vision_sent_to_fcu'):
            problems.append('%s: vision sent to the FCU' % name)
    if any(row.get('forwarded_to_fcu') for rows in wire_rows for row in rows or []):
        problems.append('a wire packet was forwarded to the FCU')
    if not (summaries.get('main') or {}).get('fcu_egress', {}).get('MAVROS_TIMESYNC'):
        problems.append('MAVROS TIMESYNC never reached the FCU')
    if not sockets or any(s is None for s in sockets):
        return ('FAIL' if problems else 'NOT TESTED'), problems + ['socket evidence incomplete']
    if not vio_session.sockets_clean(sockets):
        problems.append('FCU serial ports: expected exactly the transport on 5760: %s' % sockets)
    return ('FAIL' if problems else 'PASS'), problems


def disarmed_status(summaries):
    if any(not isinstance(s, dict) for s in summaries.values()):
        return 'NOT TESTED'
    if any(s.get('armed_samples') for s in summaries.values()):
        return 'FAIL'
    return 'PASS' if all((s.get('heartbeat') or 0) > 0 for s in summaries.values()) else 'NOT TESTED'


# --------------------------------------------------------------------------- execution

def execute(run, plan, manifest, approval, git, hold_s):
    criteria = {k: 'NOT TESTED' for k in CRITERIA}
    criteria['E4.1_admission'] = 'PASS'
    result = dict(profile=manifest['profile'], stage='E4', run_id=plan['run_id'], git=git, hold_s=hold_s,
                  approval_sha256=(approval or {}).get('sha256'),
                  approval_reference=(approval or {}).get('reference'),
                  decision='HOLD', execution_allowed=False, forwarding_enabled=False,
                  criteria=criteria, errors=[], series_required=SERIES)
    s = vio_session.Session(run, plan, manifest, approval, result, criteria, 'E4')
    route = '--capture-only-permit /run/integration/artifacts/' + PERMIT_NAME
    vio_s = WARMUP_S + hold_s + RESET_TAIL_S + 20
    try:
        s.start_stack()
        first = s.attest('E4.2_isolation', 'E4.3_fcu_live_identity', 'capture_only_route')
        permit = dict(scope=PERMIT_SCOPE, run_id=plan['run_id'], firmware_sha256=manifest['firmware']['sha256'],
                      fcu_exe_sha256=first['exe_sha256'], fcu_container_id=s.by_kind['fcu']['Id'],
                      fcu_pid1_starttime=first['pid1_starttime'], live_identity='PASS',
                      vision_egress=False, forwarding_enabled=False, approval_sha256=(approval or {}).get('sha256'))
        with (run / 'artifacts' / PERMIT_NAME).open('x') as f:
            json.dump(permit, f, indent=2)
        s.sensors('E4.5_mount_preflight', 'E4.4_overlay_runtime_identity')

        main = s.transport('main', WARMUP_S + hold_s + RESET_TAIL_S, route)
        s.observer(vio_s + 10)
        time.sleep(3)
        s.vio('vio', vio_s)
        time.sleep(WARMUP_S)
        s.sockets += e3.sample_window(main, hold_s, lambda i: s.sockets_snapshot('sockets-%02d' % i))
        if main.poll() is None:
            s.sockets.append(s.sockets_snapshot('sockets-reset'))
            s.physics_reset()
        s.wait(main, 'main', RESET_TAIL_S + 90)
        s.signal_pid('vio', 'state/vio.pid', 'vio-stop')
        s.final_identity('E4.3_fcu_live_identity')
        s.completed = (criteria['E4.3_fcu_live_identity'] == 'PASS' and
                       criteria['E4.4_overlay_runtime_identity'] == 'PASS' and vio_session.sockets_clean(s.sockets))
    except gate.Blocked as exc:
        result['errors'].append(str(exc))
    except Exception as exc:  # observed violation or tool failure; evidence retained
        result['errors'].append(type(exc).__name__ + ': ' + str(exc))
    finally:
        s.finish('E4.14_cleanup')
    analyse(run, result, criteria, s, hold_s)
    status, code = gate.verdict(criteria)
    result['e4_run'] = status
    (run / 'E4_RESULT.json').write_text(json.dumps(result, indent=2, default=str) + '\n')
    return status, code


def analyse(run, result, criteria, session, hold_s):
    ev = run / 'evidence'
    rows = vio_session.read_rows
    summaries = {'main': vio_session.read_json(ev / 'main/summary.json')}
    full = dict(mapping=rows(ev / 'main/mapping.jsonl'), wire=rows(ev / 'main/wire.jsonl'),
                closures=vio_session.latches(ev / 'main'))
    reset_record = vio_session.read_json(ev / 'reset.json')
    cutoff = (reset_record or {}).get('start_host_ns')
    main = dict(odom=before(rows(ev / 'main/odom.jsonl'), 'callback_entry_host_ns', cutoff),
                mapping=before(full['mapping'], 'approved_host_ns', cutoff),
                wire=before(full['wire'], 'arrival_host_ns', cutoff),
                closures=None if full['closures'] is None else
                [c for c in full['closures'] if cutoff is None or c[0] < cutoff])
    if main['mapping'] is not None and summaries['main'] is not None:
        summaries['main'] = dict(summaries['main'], mapped_pairs_before_reset=len(main['mapping']))
    result['transport'], result['reset_request_host_ns'] = summaries, cutoff
    criteria['E4.6_both_channels_complete'], problems = channels_status(
        None if summaries['main'] is None else dict(summaries['main'], mapped_pairs=len(main['mapping'] or [])),
        main['odom'], main['mapping'], main['wire'], rows(ev / 'vio/publications.jsonl'), hold_s)
    result['errors'] += problems
    criteria['E4.7_freshness_and_gaps'], problems, stats = freshness_status(
        rows(ev / 'vio/stream.jsonl'), main['mapping'], main['odom'])
    result['errors'] += problems
    result['timing'] = stats
    criteria['E4.8_permission_deadlines'], problems = deadline_status(main['mapping'], main['wire'], main['closures'])
    result['errors'] += problems
    criteria['E4.9_reset_no_stale'], problems = reset_status(full['mapping'], full['closures'], full['wire'],
                                                             reset_record)
    result['errors'] += problems
    result['fcu_port_connections'] = session.sockets
    criteria['E4.10_zero_vision_egress'], problems = egress_status(summaries, [full['wire']], session.sockets)
    result['errors'] += problems
    criteria['E4.11_disarmed'] = disarmed_status(summaries)
    witness = session.dataflash()
    criteria['E4.13_parameters_applied'] = witness['E1.4_parameters_applied']
    criteria['E4.12_dataflash_zero_vision'] = witness['E1.7_zero_vision_ingress']
    if witness['E1.6_disarmed_heartbeat'] == 'FAIL':
        criteria['E4.11_disarmed'] = 'FAIL'


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--run-id', required=True, type=validate_run_id)
    vio_session.main_args(p, 'E4', SERIES['short_hold_s'], (SERIES['short_hold_s'], SERIES['long_hold_s']))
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
                                               manifest_sha=args.manifest_sha256, scope='E4')
                used = sum(1 for f in gate.RUNS.glob('*/E4_PLAN.json')
                           if json.loads(f.read_text()).get('approval_sha256') == approval['sha256'])
                if used >= int(approval['max_runs']):
                    raise gate.Blocked('Approval run budget exhausted')
            from linux_gpu.run_source_runtime import check_host_egl_vendor
            check_host_egl_vendor(manifest['host']['egl_vendor_file'])
        from runtime_candidate import load_candidate
        candidate = load_candidate(args.runtime_candidate)
        run, plan = vio_session.prepare('E4', args.run_id, manifest, candidate, args.runtime_candidate.resolve(),
                                        approval['sha256'] if approval else None)
    except (gate.Blocked, ValueError, OSError, KeyError, subprocess.CalledProcessError) as exc:
        print('E4 BLOCKED before start: ' + str(exc), file=sys.stderr)
        return 2
    print(run, flush=True)
    if not args.execute:
        print('PREPARED ONLY. E4 NOT TESTED; add --execute to run.')
        return 2
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt('SIGTERM')))
    try:
        status, code = execute(run, plan, manifest, approval, git, args.hold_s)
    except gate.Blocked as exc:
        print('E4 BLOCKED: ' + str(exc), file=sys.stderr)
        return 2
    print('E4 run ' + status + ': ' + str(run / 'E4_RESULT.json'))
    return code


if __name__ == '__main__':
    sys.exit(main())
