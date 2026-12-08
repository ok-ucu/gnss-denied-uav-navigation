"""Diagnostic clock regression. Unknown Gazebo one-way delay always prevents GO."""
import argparse
import bisect
import json
from pathlib import Path
import statistics
from navigation_clock import ClockMapping, integer


def load_clock_rows(path):
    def unique_fields(pairs):
        row = {}
        for key, value in pairs:
            if key in row:
                raise ValueError('Duplicate JSON field: ' + key)
            row[key] = value
        return row

    rows = []
    for number, line in enumerate(path.read_text().splitlines(), 1):
        if not line.strip():
            continue
        try:
            row = json.loads(line, object_pairs_hook=unique_fields)
            if not isinstance(row, dict):
                raise ValueError('Expected JSON object')
        except ValueError as exc:
            raise ValueError(f'{path.name}:{number}: {exc}') from exc
        rows.append(row)
    return rows


def validate_clock_samples(rows, *fields):
    for row in rows:
        for field in ('host_ns', *fields):
            if not integer(row.get(field)):
                raise ValueError('Expected nonnegative integer field: ' + field)
    if any(b['host_ns'] <= a['host_ns'] for a, b in zip(rows, rows[1:])):
        raise ValueError('Duplicate or nonincreasing host_ns')


def analyze(directory, topology=None, anchors_output=None):
    p=Path(directory)
    base=dict(decision='HOLD', clock_mapping='HOLD', pairs=0, execution_allowed=False,
              forwarding_enabled=False, uncertainty_bound_verified=False, independent_physics=None,
              pause_resume='NOT ASSESSED: requires separate event-window evidence')
    try:
        if topology is None:
            topology = {}
        if not isinstance(topology, dict):
            raise ValueError('Topology must be a JSON object')
        gz=load_clock_rows(p/'gazebo_clock.jsonl')
        fcu_all=load_clock_rows(p/'fcu_clock.jsonl')
        if any(not isinstance(row.get('kind'), str) for row in fcu_all):
            raise ValueError('FCU records require a kind')
        fcu=[r for r in fcu_all if r['kind']=='timesync']
        hb=[r for r in fcu_all if r['kind']=='heartbeat']
        validate_clock_samples(gz, 'source_ns')
        validate_clock_samples(fcu, 'source_ns', 'rtt_ns')
        if any(not integer(row.get('base_mode')) for row in hb):
            raise ValueError('Heartbeat requires an integer base_mode')
    except (OSError, ValueError) as error:
        return dict(base, evidence_status='NOT TESTED', reason=str(error))
    hosts=[r['host_ns'] for r in gz];pairs=[]
    for row in fcu:
        index=bisect.bisect_left(hosts,row['host_ns'])
        if not 0<index<len(gz):continue
        a,b=gz[index-1],gz[index]
        if b['host_ns']-a['host_ns']>50_000_000:continue
        source=a['source_ns']+round((b['source_ns']-a['source_ns'])*(row['host_ns']-a['host_ns'])/(b['host_ns']-a['host_ns']))
        pairs.append(dict(source_ns=source,target_ns=row['source_ns'],host_ns=row['host_ns']))
    base['pairs']=len(pairs)
    if len(pairs)<6:
        return dict(base,reason='Insufficient bracketed pairs for fit and held-out check')
    try:
        model=ClockMapping(pairs,source_epoch='diagnostic-clock-epoch',verified=False)
        training=ClockMapping(pairs[:len(pairs)//2],source_epoch='diagnostic-only')
    except ValueError as error:
        return dict(base,reason=str(error))
    heldout_error=max(abs(row['target_ns']-training.estimate(row['source_ns'])) for row in pairs[len(pairs)//2:])
    differences=[b['source_ns']-a['source_ns'] for a,b in zip(gz,gz[1:])]
    result=dict(decision='HOLD',clock_mapping='HOLD',execution_allowed=False,forwarding_enabled=False,pairs=len(pairs),fit_slope_fcu_per_gazebo=model.slope,
                fit_max_residual_ms=model.residual_ns/1e6,heldout_max_error_ms=heldout_error/1e6,
                first_raw_fcu_minus_gazebo_ns=pairs[0]['target_ns']-pairs[0]['source_ns'],
                last_raw_fcu_minus_gazebo_ns=pairs[-1]['target_ns']-pairs[-1]['source_ns'],
                gazebo_sim_per_host=(gz[-1]['source_ns']-gz[0]['source_ns'])/(gz[-1]['host_ns']-gz[0]['host_ns']),
                fcu_boot_per_host=(fcu[-1]['source_ns']-fcu[0]['source_ns'])/(fcu[-1]['host_ns']-fcu[0]['host_ns']),
                timesync_rtt_ms=dict(maximum=max(r['rtt_ns'] for r in fcu)/1e6,mean=statistics.mean(r['rtt_ns'] for r in fcu)/1e6),
                gazebo_clock_resets=sum(x<=0 for x in differences),
                all_fcu_disarmed=all(not r['base_mode']&128 for r in hb) if hb else None,
                independent_physics=(True if topology.get('fcu_model')=='quad' else False if topology.get('fcu_model')=='JSON' and topology.get('shared_plugin_endpoint') is True else None),
                physics_evidence_scope=topology.get('scope','UNKNOWN: cannot infer physics from a clock regression'),
                uncertainty_bound_verified=False,
                pause_resume=topology.get('pause_resume','NOT ASSESSED: requires separate event-window evidence'),
                proof_limit='Receive-paired fit, not proven acquisition-to-FCU time; transport/scheduling uncertainty unbounded; no fusion inference')
    if anchors_output is not None:
        with Path(anchors_output).open('x') as output:json.dump(pairs,output,indent=2);output.write('\n')
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('directory')
    parser.add_argument('--topology',type=Path)
    parser.add_argument('--anchors-output',type=Path)
    args=parser.parse_args()
    topology=json.loads(args.topology.read_text()) if args.topology else None
    print(json.dumps(analyze(args.directory,topology,args.anchors_output),indent=2,allow_nan=False))
