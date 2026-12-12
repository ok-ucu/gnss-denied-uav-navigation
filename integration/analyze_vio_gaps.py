"""Where and why the VIO stopped publishing in a simulated flight (read-only).

Reads <run>/evidence/flight-source/stream.jsonl (one row per camera frame) and
reports every run of unpublished frames after the first publication, its reasons,
slow frames, and the longest run with the true position (gt_ned). Diagnostic only:
no verdict; the flight criteria stay in analyze_f1.py.

Background (20261212-f1real1/-f1real3, AUDIT): one stale frame + one admission skip
+ 3 readiness-hysteresis frames = 0.5 s = the transport VIO availability watchdog.
"""
import argparse
import json
from pathlib import Path
import sys


def load(run):
    path = Path(run) / 'evidence/flight-source/stream.jsonl'
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def gaps(rows, frame_s=.1):
    """dict summary of unpublished runs after the first publication."""
    first = next((i for i, r in enumerate(rows) if r.get('published')), None)
    if first is None:
        return dict(first_published_t=None, runs=[], longest=None, consumer_behind=0, stale=0, slow=[])
    runs, i = [], first
    while i < len(rows):
        if rows[i].get('published'):
            i += 1
            continue
        j = i
        while j < len(rows) and not rows[j].get('published'):
            j += 1
        reasons = sorted({str(r.get('skip_reason') or r.get('error') or '')[:80] for r in rows[i:j]})
        gt = next((r.get('gt_ned') for r in rows[i:j] if r.get('gt_ned')), None)
        runs.append(dict(t_start=rows[i]['t'], t_end=rows[j - 1]['t'], frames=j - i,
                         silence_s=round((j - i + 1) * frame_s, 3), reasons=reasons,
                         gt_ned=[round(v, 2) for v in gt[:3]] if gt else None,
                         until_end=j == len(rows)))
        i = j
    airborne = [r for r in runs if not r['until_end']]
    longest = max(airborne, key=lambda r: r['frames']) if airborne else None
    after = rows[first:]
    slow = [dict(t=r['t'], processing_s=round(r.get('processing_s') or 0, 3),
                 frame_gap_s=round(r.get('frame_gap_s') or 0, 3), published=bool(r.get('published')))
            for r in after if (r.get('processing_s') or 0) > .3 or (r.get('frame_gap_s') or 0) > .15]
    proc = sorted(r['processing_s'] for r in after if isinstance(r.get('processing_s'), (int, float)))
    pct = (lambda q: round(proc[min(len(proc) - 1, int(q * len(proc)))], 3)) if proc else (lambda q: None)
    return dict(first_published_t=rows[first]['t'], last_t=rows[-1]['t'], rows=len(rows), runs=runs,
                longest=longest,
                consumer_behind=sum('consumer behind' in str(r.get('skip_reason')) for r in after),
                stale=sum('stale at publication' in str(r.get('skip_reason') or r.get('error')) for r in after),
                processing_s=dict(p50=pct(.5), p90=pct(.9), p99=pct(.99), max=proc[-1] if proc else None),
                slow=slow[:20])


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('runs', nargs='+', type=Path)
    p.add_argument('--json', action='store_true', help='print the whole summary as JSON')
    a = p.parse_args(argv)
    for run in a.runs:
        s = gaps(load(run))
        if a.json:
            print(json.dumps(dict(run=str(run), **s)))
            continue
        print('==', run)
        print('published from t %s, rows %s, consumer_behind %s, stale %s, processing_s %s' % (
            s['first_published_t'], s.get('rows'), s['consumer_behind'], s['stale'], s.get('processing_s')))
        for r in s['runs']:
            print('GAP t %s..%s frames %d silence %.1f s%s %s gt %s' % (
                r['t_start'], r['t_end'], r['frames'], r['silence_s'], ' (to end)' if r['until_end'] else '',
                r['reasons'], r['gt_ned']))
        print('LONGEST airborne gap:', json.dumps(s['longest']))
    return 0


if __name__ == '__main__':
    sys.exit(main())
