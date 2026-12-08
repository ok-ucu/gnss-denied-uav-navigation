import collections
import json
from pathlib import Path
from statistics import median

root=Path('<OPERATOR_HOME>/visual')
dirs=[root/f'legacy-vio-{x}-validation-20261205/evidence/source-probe' for x in (
    'ros-bootstrap','cleanup','orphan-reaping')]
def read(p):return json.loads(p.read_text())
def lines(p):return [json.loads(l) for l in p.open()]
def steps(rows, field):
    return [(b[field]-a[field], a[field],b[field]) for a,b in zip(rows,rows[1:])]
def stats(items):
    return (len(items), min(items),median(items),max(items)) if items else None
for d in dirs:
    result=read(d/'SOURCE_RESULT.json')
    meta=read(d/'source/capture_meta.json')
    h=meta['isolated_imu']; m=h['ipc_metrics']
    print('\n',d.parts[-3])
    print('failed checks',[(c['name'],c['detail']) for c in result['checks'] if c['status']=='FAIL'])
    print('health',{k:v for k,v in h.items() if k!='ipc_metrics'})
    print('ipc stats N,min,median,max',{k:stats([a[k] for a in m]) for k in ('pending_batches','ipc_delivery_s','oldest_callback_age_s')})
    print('seq and last batch',m[0]['sequence'],m[-1], 'max batch',max(m,key=lambda x:x['pending_batches']))
    print('max ipc receipt gap',max(steps(m,'received_monotonic_s')))
    print('summary',read(d/'source/summary.json'),'window',read(d/'source/configuration.json')['profile_pid'])
    for key in ('publication_gaps_wall_s','subscriber_gaps_wall_s','imu_stamp_gaps_sim_s'):
        print(key,result['measurements'][key])
    if d!=dirs[-1]:continue
    print('end IPC',*m[-10:],sep='\n')
    print('around failure IPC',*[a for a in m if a['received_monotonic_s']>=m[-1]['received_monotonic_s']-.065],sep='\n')
    watched=('imu','clocks','native_imu','ros_camera','native_camera')
    for label in watched:
        rows=lines(d/f'source/{label}.jsonl')
        print(label,len(rows),'last', {k:v for k,v in rows[-1].items() if k in ('t','arrival_monotonic_s','ipc_received_monotonic_s','ipc_sequence')})
        if label=='native_imu':
            zone=[a for a in rows if 19292.8<=a['arrival_monotonic_s']<=19294.0]
            print('native IMU around failure',len(zone),'max stamp gap',max(steps(zone,'t')),'max wall gap',max(steps(zone,'arrival_monotonic_s')))
    native=lines(d/'native.jsonl')
    for k in sorted({x['kind'] for x in native}):
        zone=[a for a in native if a['kind']==k and 19292.8<=a['host']<=19294.0]
        if zone:
            print('witness near fault',k,len(zone),zone[0]['host'],zone[-1]['host'],max(steps(zone,'host'),default=None))
    for a in read(d/'resources.json'):
        if 19291.5<=a['host']<=19295:
            print('resources',a['host'],[r for r in a['processes'] if r['pid'] in (599,660)], a['cpu_stat'].replace('\n',' '),a['cpu_pressure'].replace('\n',' '))
    st=lines(d/'source/stages.jsonl')
    print('capture marks',[a for a in st if a['stage'] in ('sensor_capture_started','sensor_capture_finished')])
    print('gate transitions',read(d/'source/gate_transitions.json'))
    stream=lines(d/'source/stream.jsonl')
    print('stream fault counts',collections.Counter(a.get('error','') for a in stream))
    for a in stream:
        if 19292.8<=a['wall']<=19293.9:
            print('stream', {k:a.get(k) for k in ('t','wall','published','error','processing_s')})
    for filename in ('source/publications.jsonl','observer/input.jsonl'):
        rows=lines(d/filename)
        field='publish_monotonic_s' if 'publications' in filename else 'arrival_monotonic_s'
        end=result['measurements']['publication_first_outage']['next_host']
        print(filename,'last',[(a['t'],a[field]) for a in rows[-3:]],'last_to_end',end-rows[-1][field])
