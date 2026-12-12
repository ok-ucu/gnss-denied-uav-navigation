"""Offline AMD64-R1 F1 criteria for one CLOSED simulated flight run.

No sockets, ROS or FCU. Reads the run's own evidence and DataFlash; writes
F1_RESULT.json in the run root (never inside evidence/artifacts/state).

Time domains: flight/monitor rows carry host CLOCK_MONOTONIC ns; DataFlash
TimeUS is FCU time; GT rows carry simulation seconds. evidence/applied.csv
holds (sim s, FCU us, host ns) for each applied physics step, so both map to
FCU time by interpolation, never extrapolation.

| ID | Scenario | PASS if |
|---|---|---|
| F1.1 outcome | nominal, dropout | flight PASS, LAND and DISARMED confirmed (an interlock closure in a planned LAND at <= 0.5 m is recorded, not a failure) |
|  | loss | monitor stopped VIO ("planned VIO loss"), LAND and DISARMED confirmed |
| F1.2 land reaction | loss | EMERGENCY_LAND started <= 5 s after the VIO stop |
| F1.3 planned dropout | dropout | packets withheld; exactly one airborne VISP gap > 0.5 s, lasting planned -0.3/+0.5 s and < 5 s |
| F1.4 EKF | all | no ERR 16/17 ECode != 0, no "EKF variance"/failsafe MSG from ARM to landed; nominal/dropout: ExternalNav not lost, or IMU0 back <= 5 s after the first VISP after the gap |
| F1.5 GT error | all | EKF (XKF1 core 0) vs Gazebo GT, translation removed at ARM: max <= 2 m while GT exists (to the VIO stop in loss) |
| F1.6 geofence | all | GT displacement from the ARM point <= profile max_xy_m; EKF displacement <= max_xy_m to landed |
| F1.7 route A->B | f1route, f1track | the automaton reported arrival at the last point B; GT landing point (last GT at or before landed) within ROUTE_HOLD_M of B, B = ARM point + route; GT between ARM and landing within ROUTE_CORRIDOR_M of the planned path A -> waypoints |
"""
import argparse
from bisect import bisect_left
import json
import math
from pathlib import Path

from e1_gate.dataflash import read
from simulation_flight import FCU_VISION_GAP_S, GT_ABORT_MAX_M, ROUTE_HOLD_M, ROUTE_CORRIDOR_M, polyline_distance, route_points

GAP_S = 0.5


def jsonl(path):
    path = Path(path)
    if not path.exists():
        return []
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def applied_rows(text):
    rows = []
    for line in text.splitlines(keepends=True):
        if not line.endswith('\n'):
            break
        f = line.strip().split(',')
        try:
            rows.append((float(f[0]), int(f[4]), int(f[6])))
        except (IndexError, ValueError):
            continue
    return rows


def interpolate(xs, ys, x):
    """Linear inside [xs[0], xs[-1]]; None outside (no extrapolation)."""
    if not xs or x < xs[0] or x > xs[-1]:
        return None
    i = bisect_left(xs, x)
    if xs[i] == x:
        return ys[i]
    x0, x1, y0, y1 = xs[i-1], xs[i], ys[i-1], ys[i]
    return y0 + (y1-y0)*(x-x0)/(x1-x0)


def parse_bin(data):
    out = dict(VISP=[], XKF1=[], MSG=[], ERR=[], last_us=None, stats=None)
    reader = read(data)
    while True:
        try:
            name, row = next(reader)
        except StopIteration as done:
            out['stats'] = done.value
            break
        if 'TimeUS' in row:
            out['last_us'] = max(out['last_us'] or 0, row['TimeUS'])
        if name == 'VISP':
            out['VISP'].append(row['TimeUS'])
        elif name == 'XKF1' and row['C'] == 0:
            out['XKF1'].append((row['TimeUS'], row['PN'], row['PE']))
        elif name == 'MSG':
            out['MSG'].append((row['TimeUS'], row['Message']))
        elif name == 'ERR':
            out['ERR'].append((row['TimeUS'], row['Subsys'], row['ECode']))
    return out


class Clock:
    """host ns -> FCU us and sim s -> FCU us from applied.csv."""
    def __init__(self, applied):
        rows = sorted(applied, key=lambda r: r[2])
        self.host = [r[2] for r in rows]; self.fcu_h = [r[1] for r in rows]
        rows = sorted(applied, key=lambda r: r[0])
        self.sim = [r[0] for r in rows]; self.fcu_s = [r[1] for r in rows]

    def from_host(self, ns):
        return interpolate(self.host, self.fcu_h, ns)

    def from_sim(self, s):
        return interpolate(self.sim, self.fcu_s, s)


def transitions(flight_rows):
    return [(r['state'], r['host_ns']) for r in flight_rows if r.get('event') == 'flight_transition']


def first(trans, state):
    return next((t for s, t in trans if s == state), None)


def outcome_status(scenario, result, monitor):
    problems = []
    if not result.get('landed_disarmed_confirmed'):
        problems.append('LAND/DISARMED not confirmed: %s' % result.get('reason'))
    stopped = (monitor or {}).get('stopped')
    if monitor is None:
        problems.append('monitor record (monitor_stopped) missing')
    elif monitor.get('errors'):
        problems.append('monitor errors: %s' % monitor['errors'])
    if scenario == 'loss':
        if not stopped or stopped.get('reason') != 'planned VIO loss':
            problems.append('planned VIO loss not executed by the monitor')
        if result.get('status') != 'FAIL' or not result.get('reason'):
            problems.append('no interlock reaction recorded after the VIO stop')
    else:
        if result.get('status') != 'PASS':
            problems.append('flight %s: %s' % (result.get('status'), result.get('reason')))
        if stopped:
            problems.append('monitor stopped VIO: %s' % stopped.get('reason'))
    return ('FAIL' if problems else 'PASS'), problems


def land_reaction_status(trans, monitor):
    stopped = (monitor or {}).get('stopped')
    land = first(trans, 'EMERGENCY_LAND')
    if not stopped:
        return 'NOT TESTED', ['no VIO stop'], {}
    if land is None:
        return 'FAIL', ['no EMERGENCY_LAND after the VIO stop'], {}
    delay = (land - stopped['host_ns']) / 1e9
    ok = 0 <= delay <= FCU_VISION_GAP_S
    return ('PASS' if ok else 'FAIL'), ([] if ok else ['LAND %.2f s after the VIO stop' % delay]), dict(land_after_s=delay)


def airborne_gaps(visp, arm_us, end_us):
    rows = [t for t in visp if arm_us <= t <= end_us]
    return [((b - a) / 1e6, a, b) for a, b in zip(rows, rows[1:]) if b - a > GAP_S * 1e6]


def dropout_status(visp, arm_us, hover_end_us, planned_s, withheld):
    if arm_us is None or hover_end_us is None:
        return 'NOT TESTED', ['ARM/HOVER end not mapped to FCU time'], {}
    gaps = airborne_gaps(visp, arm_us, hover_end_us)
    stats = dict(gaps_s=[round(g[0], 3) for g in gaps], withheld_packets=withheld)
    problems = []
    if not withheld:
        problems.append('no packet withheld')
    if len(gaps) != 1:
        problems.append('%d airborne VISP gaps > %.1f s (want exactly 1)' % (len(gaps), GAP_S))
    elif not planned_s - .3 <= gaps[0][0] <= planned_s + .5 or gaps[0][0] >= FCU_VISION_GAP_S:
        problems.append('gap %.2f s vs planned %.2f s' % (gaps[0][0], planned_s))
    if len(gaps) == 1:
        stats['gap_fcu_us'] = [gaps[0][1], gaps[0][2]]
    return ('FAIL' if problems else 'PASS'), problems, stats


def ekf_status(rows, arm_us, landed_us, scenario, gap, land_loss_us=None):
    if arm_us is None or landed_us is None:
        return 'NOT TESTED', ['ARM/landed not mapped to FCU time'], {}
    problems = []
    inside = lambda t: arm_us <= t <= landed_us
    bad = [(t, s, e) for t, s, e in rows['ERR'] if inside(t) and s in (16, 17) and e != 0]
    if bad:
        problems.append('EKF ERR %s' % bad[:3])
    msgs = [(t, m) for t, m in rows['MSG'] if inside(t)]
    # EKF messages only: e.g. 'PrecLand: Failsafe Measures' is LAND-mode housekeeping.
    if any('EKF' in m and ('variance' in m or 'failsafe' in m.lower()) for _, m in msgs):
        problems.append('EKF variance/failsafe message while airborne')
    stats = {}
    if scenario != 'loss':
        # After an accepted near-ground loss in LAND the EKF may stop aiding; that is not a flight loss.
        stopped = [t for t, m in msgs if 'stopped aiding' in m and (land_loss_us is None or t < land_loss_us)]
        if stopped:
            resume = next((t for t in rows['VISP'] if gap and t >= gap[1]), None)
            back = [t for t, m in rows['MSG'] if 'IMU0 is using external nav data' in m and resume
                    and t >= max(resume, stopped[-1])]
            if not back or back[0] - resume > FCU_VISION_GAP_S * 1e6:
                problems.append('ExternalNav lost in flight and not recovered within 5 s')
            else:
                stats['recovered_after_s'] = (back[0] - resume) / 1e6
        stats['stopped_aiding_messages'] = len(stopped)
    return ('FAIL' if problems else 'PASS'), problems, stats


def gt_track(stream, clock):
    """(fcu_us, n, e) for every VIO row carrying GT; sorted, unmappable rows dropped."""
    track = []
    for r in stream:
        if not r.get('gt_ned'):
            continue
        us = clock.from_sim(r['t'])
        if us is not None:
            track.append((us, r['gt_ned'][0], r['gt_ned'][1]))
    return sorted(track)


def gt_status(xkf1, track, arm_us, landed_us, max_xy):
    """F1.5 EKF vs GT and F1.6 geofence (GT and EKF displacement from the ARM point)."""
    if arm_us is None or landed_us is None or len(track) < 2:
        return ('NOT TESTED', ['no GT/ARM/landed'], {}), ('NOT TESTED', ['no GT/ARM/landed'], {})
    ts = [p[0] for p in track]; gn = [p[1] for p in track]; ge = [p[2] for p in track]
    rows = [(t, pn, pe) for t, pn, pe in xkf1 if arm_us <= t <= landed_us]
    if not rows:
        return ('NOT TESTED', ['no XKF1 airborne'], {}), ('NOT TESTED', ['no XKF1 airborne'], {})
    ref = None; errors = []; gt_disp = []
    for t, pn, pe in rows:
        n, e = interpolate(ts, gn, t), interpolate(ts, ge, t)
        if n is None:
            continue
        if ref is None:
            ref = (pn, pe, n, e)
        errors.append(math.hypot((pn - ref[0]) - (n - ref[2]), (pe - ref[1]) - (e - ref[3])))
        gt_disp.append(math.hypot(n - ref[2], e - ref[3]))
    ekf_disp = [math.hypot(pn - rows[0][1], pe - rows[0][2]) for _, pn, pe in rows]
    if not errors:
        return ('NOT TESTED', ['GT does not cover the airborne window'], {}), ('NOT TESTED', ['no GT'], {})
    rms = math.sqrt(sum(x * x for x in errors) / len(errors))
    gt_cover = (min(t for t, *_ in rows if interpolate(ts, gn, t) is not None),
                max(t for t, *_ in rows if interpolate(ts, gn, t) is not None))
    err_stats = dict(samples=len(errors), rms_m=rms, max_m=max(errors), gt_fcu_us=list(gt_cover))
    err = (('PASS', [], err_stats) if max(errors) <= GT_ABORT_MAX_M else
           ('FAIL', ['EKF-GT max %.2f m > %.1f m' % (max(errors), GT_ABORT_MAX_M)], err_stats))
    fence_stats = dict(gt_max_m=max(gt_disp), ekf_max_m=max(ekf_disp), limit_m=max_xy)
    problems = ['%s displacement %.2f m > %.2f m' % (k, v, max_xy)
                for k, v in (('GT', max(gt_disp)), ('EKF', max(ekf_disp))) if v > max_xy]
    return err, (('FAIL' if problems else 'PASS'), problems, fence_stats)


def route_status(track, arm_us, landed_us, route, flight):
    """F1.7: arrival at the last point B, GT landing point near B, GT inside the planned path corridor.

    route: one point (north, east) or a list of them (f1track waypoints), relative to the ARM point."""
    if route is None:
        return ('NOT APPLICABLE', [], {})
    points = [tuple(route)] if len(route) == 2 and all(isinstance(v, (int, float)) for v in route) else [tuple(r) for r in route]
    route = points[-1]
    arrived = any(r.get('event') == 'route_arrived' for r in flight)
    if arm_us is None or landed_us is None or len(track) < 2:
        return ('NOT TESTED', ['no GT/ARM/landed'], dict(arrived=arrived))
    ts = [p[0] for p in track]
    start = (interpolate(ts, [p[1] for p in track], arm_us), interpolate(ts, [p[2] for p in track], arm_us))
    end = [p for p in track if p[0] <= landed_us]
    if None in start or not end:
        return ('NOT TESTED', ['GT does not cover ARM/landing'], dict(arrived=arrived))
    landing = (end[-1][1]-start[0], end[-1][2]-start[1])
    miss = math.hypot(landing[0]-route[0], landing[1]-route[1])
    flown = [(p[1]-start[0], p[2]-start[1]) for p in track if arm_us <= p[0] <= landed_us]
    off = [polyline_distance(q, [(0.0, 0.0)]+points) for q in flown] or [0.0]
    stats = dict(arrived=arrived, route_ne_m=list(route), waypoints=len(points), gt_landing_ne_m=list(landing),
                 gt_travel_m=math.hypot(*landing), landing_from_b_m=miss, limit_m=ROUTE_HOLD_M,
                 gt_path_offset_max_m=max(off), gt_path_offset_mean_m=sum(off)/len(off), corridor_m=ROUTE_CORRIDOR_M)
    problems = ([] if arrived else ['automaton never reported arrival at B']) + (
        ['GT landing %.2f m from B > %.1f m' % (miss, ROUTE_HOLD_M)] if miss > ROUTE_HOLD_M else []) + (
        ['GT %.2f m off the planned path > %.1f m' % (max(off), ROUTE_CORRIDOR_M)] if max(off) > ROUTE_CORRIDOR_M else [])
    return ('FAIL' if problems else 'PASS'), problems, stats


def analyze(run, bin_path):
    run = Path(run)
    plan = json.loads((run / 'artifacts/flight_plan.json').read_text())
    scenario = plan.get('scenario', 'nominal'); limits = plan['limits']
    result = json.loads((run / 'evidence/flight-transport/flight_result.json').read_text())
    flight = jsonl(run / 'evidence/flight-transport/flight.jsonl')
    monitor_rows = jsonl(run / 'evidence/flight-monitor.jsonl')
    monitor = next((r for r in reversed(monitor_rows) if r.get('event') == 'monitor_stopped'), None)
    clock = Clock(applied_rows((run / 'evidence/applied.csv').read_text()))
    rows = parse_bin(Path(bin_path).read_bytes())
    trans = transitions(flight)
    host = lambda state: first(trans, state)
    arm_us = clock.from_host(host('ARM')) if host('ARM') else None
    land_ns = host('LAND') or host('EMERGENCY_LAND')
    hover_end_us = clock.from_host(land_ns) if land_ns else None
    landed_us = clock.from_host(host('DONE')) if host('DONE') else None
    checks = {}
    stats = rows['stats'] or {}
    log_ok = (not stats.get('skipped_bytes') and landed_us is not None and rows['last_us'] is not None
              and rows['last_us'] >= landed_us)
    checks['F1.0_dataflash'] = (('PASS', [], dict(last_us=rows['last_us'], **stats)) if log_ok else
                                ('NOT TESTED', ['DataFlash corrupt or does not cover the flight to landed'],
                                 dict(last_us=rows['last_us'], **stats)))
    checks['F1.1_outcome'] = outcome_status(scenario, result, monitor) + (dict(land_vision_loss=result.get('land_vision_loss')),)
    checks['F1.2_land_reaction'] = (land_reaction_status(trans, monitor) if scenario == 'loss' else
                                    ('NOT APPLICABLE', [], {}))
    gap = None
    if scenario == 'dropout':
        withheld = result.get('vision_withheld_by_plan', 0)
        status = dropout_status(rows['VISP'], arm_us, hover_end_us, plan['vision_dropout']['duration_s'], withheld)
        checks['F1.3_planned_dropout'] = status
        gap = status[2].get('gap_fcu_us')
    else:
        checks['F1.3_planned_dropout'] = ('NOT APPLICABLE', [], {})
    loss = result.get('land_vision_loss')
    land_loss_us = clock.from_host(loss['host_ns']) if loss else None
    checks['F1.4_ekf'] = ekf_status(rows, arm_us, landed_us, scenario, gap, land_loss_us)
    track = gt_track(jsonl(run / 'evidence/flight-source/stream.jsonl'), clock)
    err, fence = gt_status(rows['XKF1'], track, arm_us, landed_us, limits['max_xy_m'])
    checks['F1.5_gt_error'] = err; checks['F1.6_geofence'] = fence
    checks['F1.7_route'] = route_status(track, arm_us, landed_us, route_points(plan), flight)
    if not log_ok:  # absent evidence must not read as a clean log
        for key in ('F1.3_planned_dropout', 'F1.4_ekf', 'F1.5_gt_error', 'F1.6_geofence', 'F1.7_route'):
            if checks[key][0] == 'PASS':
                checks[key] = ('NOT TESTED', ['DataFlash incomplete'], checks[key][2])
    statuses = [c[0] for c in checks.values() if c[0] != 'NOT APPLICABLE']
    verdict = 'FAIL' if 'FAIL' in statuses else 'NOT TESTED' if 'NOT TESTED' in statuses else 'PASS'
    return dict(run=run.name, scenario=scenario, profile=plan.get('profile', 'baseline'), verdict=verdict,
                checks={k: dict(status=s, problems=p, **d) for k, (s, p, d) in checks.items()},
                flight_result=result, monitor=monitor,
                scope='SIMULATION ONLY; recorded evidence, not a flight GO')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('run', type=Path)
    p.add_argument('--bin', type=Path, help='DataFlash BIN (default: the only *.BIN in state/fcu/logs)')
    a = p.parse_args()
    bins = [a.bin] if a.bin else sorted((a.run / 'state/fcu/logs').glob('*.BIN'))
    if len(bins) != 1:
        p.error('Need exactly one DataFlash BIN; pass --bin')
    out = analyze(a.run, bins[0])
    (a.run / 'F1_RESULT.json').write_text(json.dumps(out, indent=2) + '\n')
    print(json.dumps(dict(verdict=out['verdict'], **{k: v['status'] for k, v in out['checks'].items()})))
    raise SystemExit({'PASS': 0, 'FAIL': 1}.get(out['verdict'], 2))


if __name__ == '__main__':
    main()
