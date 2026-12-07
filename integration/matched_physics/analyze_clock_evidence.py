"""Review existing clock/pause records, without controlling any simulator."""
from pathlib import Path
from analyze_navigation_clocks import load_clock_rows, validate_clock_samples


def progress(rows,lo,hi):
    rows=[r for r in rows if 'source_ns' in r]
    validate_clock_samples(rows, 'source_ns')
    if not rows:return dict(count=0,progress_s=None)
    origin=rows[0]['host_ns']
    window=[r for r in rows if lo<=(r['host_ns']-origin)/1e9<hi]
    return dict(count=len(window),progress_s=(window[-1]['source_ns']-window[0]['source_ns'])/1e9 if len(window)>1 else None,
                time_basis='relative to each independent probe start; approximate control-event window')


def review(directory):
    p=Path(directory)
    base=dict(clock_mapping='HOLD', uncertainty_bound_verified=False,
              pause_resume_scope='Previously recorded pause/resume response; no new pause issued',
              execution_allowed=False, forwarding_enabled=False,
              limit='Separate probe starts, unknown transport delays, no exact common control-event markers; not a bounded acquisition mapping')
    try:
        windows = [(0,6),(6,9),(9,20)]
        for kind in ('gazebo', 'fcu'):
            rows=load_clock_rows(p/f'{kind}_pause_v3.jsonl')
            base[kind]={f'{lo}-{hi}s':progress(rows,lo,hi) for lo,hi in windows}
    except (OSError, ValueError) as error:
        return dict(base, evidence_status='NOT TESTED', reason=str(error))
    return base
