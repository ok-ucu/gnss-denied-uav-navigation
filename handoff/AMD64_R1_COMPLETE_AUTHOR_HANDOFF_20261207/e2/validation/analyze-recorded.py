"""Offline V9 evidence cross-check. Pass the published runtime/run directory."""
import csv
import difflib
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile

from dataflash import parse_parm_file, read
from launch_phase1 import install_runtime_world, verified_file
from run_e1_gate import externalnav_text
from vio_source_probe import analyze

r=Path(sys.argv[1])
p=r/'evidence/source-probe'
out=Path(__file__).resolve().parent
base='https://github.com/ok-ucu/gnss-denied-uav-navigation'
v9='08ed82ed1d2b825c66fc4cd2df8a4b2bef9149f8'
source='fb952666de119f9c3a81f1ccecea5ac0a1b64ec0'
source_link=f"{base}/blob/{source}/integration/vio_source_probe.py#L305-L460"
prefix=f'{base}/blob/{v9}/evidence/legacy-v9-runtime-pass-20261206/runtime/run/evidence/source-probe/'
def load(path): return json.loads(path.read_text())
def rows(path): return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]
def sha(data): return hashlib.sha256(data).hexdigest()

old_report=load(p/'SOURCE_RESULT.json')
assert analyze(p)==old_report
print('Complete analyzer result identical:',len(old_report['checks']),'checks')
pub=rows(p/'source/publications.jsonl')
obs=rows(p/'observer/input.jsonl')
flow=rows(p/'source/stream.jsonl')
health=load(p/'source/capture_meta.json')['isolated_imu']
stages=rows(p/'source/stages.jsonl')
start,end=[next(s['host_ns']/1e9 for s in stages if s['stage']==stage) for stage in
           ('sensor_capture_started','sensor_capture_finished')]
def max_gap(times):
    return max([b-a for a,b in zip(times,times[1:])]+[max(0,end-times[-1])])
pt,ot=([x['t'] for x in group] for group in (pub,obs))
assert pt==ot and all(a<b for a,b in zip(pt,pt[1:])) and all(x['valid'] for x in obs)
imu=rows(p/'source/imu.jsonl')
m=old_report['measurements']
values={
    'publication_gaps_wall_s':max_gap([x['publish_monotonic_s'] for x in pub]),
    'subscriber_gaps_wall_s':max_gap([x['arrival_monotonic_s'] for x in obs]),
    'publication_age_sim_s':max(x['publication_clock_check']['simulation_age_s'] for x in flow if x['published']),
    'ipc_delivery_s':max(x['ipc_delivery_s'] for x in health['ipc_metrics']),
    'imu_stamp_gaps_sim_s':max(b['t']-a['t'] for a,b in zip(imu,imu[1:]))}
assert all(m[k]['max']==v for k,v in values.items())
assert (end-start,len(pt),len(ot))==(m['capture_duration_wall_s'],m['counts']['source'],m['counts']['independent'])
print(json.dumps(dict(values,capture_duration_wall_s=end-start,publisher=len(pt),receiver=len(ot),
    clocks=len(rows(p/'source/clocks.jsonl')),ipc_records=len(health['ipc_metrics']),
    worker={k:health[k] for k in ('worker_stopped','worker_fault','failure')},
    observer_output_bytes=(p/'observer/output.jsonl').stat().st_size,
    runtime=load(r/'evidence/SOURCE_RUNTIME_RESULT.json'),
    container_exits={x['Name']:x['State']['ExitCode'] for x in load(r/'evidence/source-owned-final.json')}),indent=2))
manifest=load(Path('integration/e1_gate/AMD64_R1_MANIFEST.json'))
old=(r/'artifacts/camera.parm').read_bytes()
new=externalnav_text().encode()
assert sha(new)==manifest['parameters']['load_order'][-1]['sha256']
oldp,newp=(parse_parm_file(x.decode()) for x in (old,new))
binfile=r/'state/fcu/logs/00000001.BIN'
params={}; reader=read(binfile.read_bytes())
while True:
    try: name,row=next(reader)
    except StopIteration as exc:
        parse_stats=exc.value
        break
    if name=='PARM': params[row['Name']]=row['Value']
assert all(params[k]==v for k,v in oldp.items())
lines=['# Профілі параметрів','',
       f'- V9 camera.parm з runtime evidence {v9}, SHA-256 `{sha(old)}`.',
       f'- R1 externalnav.parm з експортера gate й ekf3_dry_run.parm, SHA-256 `{sha(new)}`, попередній файл, digest збігся з маніфестом.',
       '- V9 порядок copter.parm → gazebo-iris.parm → camera.parm. R1 порядок copter.parm → gazebo-iris.parm → externalnav.parm.',
       f'- V9 BIN SHA-256 `{sha(binfile.read_bytes())}`. Розібрано {len(params)} різних ключів PARM, статистика `{parse_stats}`. Усі три ключі camera.parm підтверджені.',
       '', '| Parameter | V9 overlay | V9 BIN PARM | R1 overlay | Evidence source | Equivalence status |',
       '|---|---|---|---|---|---|']
for k in sorted(oldp.keys()|newp.keys()):
    eq='IDENTICAL overlay' if k in oldp and k in newp and oldp[k]==newp[k] else 'UNPROVEN'
    lines.append(f'| {k} | {oldp.get(k,"—")} | {params.get(k,"—")} | {newp.get(k,"—")} | Overlay bytes + V9 PARM | {eq} |')
lines+=['',f'Додано {len(newp.keys()-oldp.keys())}, видалено {len(oldp.keys()-newp.keys())}, змінено спільних значень {sum(oldp[k]!=newp[k] for k in oldp.keys()&newp.keys())}. R1 applied PARM відсутні.',
        '', '```diff',''.join(difflib.unified_diff(old.decode().splitlines(True),new.decode().splitlines(True),
                                   'V9/camera.parm','R1/externalnav.parm')).rstrip(),'```','']
(out/'E2_PARAMETER_PROFILE_DIFF.md').write_text('\n'.join(lines))
subprocess.run(['git','diff','--quiet','4d12cbb',source,'--','vio','integration',
                ':!integration/e1_gate',':!integration/linux_gpu/check_timesync.sh'],check=True)
images={x['Id'] for x in load(r/'evidence/source-images.json')}
assert {manifest['images'][k] for k in ('physics','fcu')}<=images
pin=load(r/'SOURCE_RUNTIME.json')['vio_commit']
assert pin==manifest['vio']['pin']
deps=list((r/'artifacts/vio').glob('*.py'))
assert len(deps)==4
for f in deps: assert f.read_bytes()==subprocess.check_output(['git','show',f'{pin}:vio/{f.name}'])
with tempfile.TemporaryDirectory() as tmp:
    world=install_runtime_world(verified_file('models/patched_c_world.sdf'),Path(tmp)/'world.sdf')
old_world=sha((r/'models/world.sdf').read_bytes())
items=[
('Source commit/tree','DIFFERENT','V9 4d12cbb / d879d59; R1 fb95266 / 4f19dd6','Whole-tree identities differ'),
('VIO and historical source-only implementation','IDENTICAL','Scoped author git diff','Evidence-branch analyzer fix affects only offline reporting'),
('Physics and FCU images','IDENTICAL',{k:manifest['images'][k] for k in ('physics','fcu')},'Static/archived inspect; no R1 live containers'),
('ArduCopter firmware artifact','IDENTICAL',manifest['firmware']['sha256'],'Static E0 and V9 firmware checksum; live path differs'),
('VIO dependency','IDENTICAL',pin,'Four archived files byte-equal pinned Git blobs'),
('Camera and IMU source configuration','IDENTICAL','Scoped Git diff and shared patched model input','R1 live configuration and timing untested'),
('World source identity','IDENTICAL','Unchanged launch Phase 1 verified historical patched_c_world.sdf input','R1 live world untested'),
('Generated world', 'IDENTICAL' if world==old_world else 'DIFFERENT',dict(V9=old_world,R1_preview=world),'R1 offline-generated only'),
('First two defaults','IDENTICAL',manifest['parameters']['load_order'][:2],'Order and previously inspected hashes; runtime R1 not attested'),
('Third default and complete profile','DIFFERENT',dict(V9=sha(old),R1_preview=sha(new)),'Behavioral equivalence unproven'),
('Compose route definitions','DIFFERENT','camera.compose.yaml vs phase1.compose.yaml + NVIDIA overlay for R1 E1','An admitted R1 E2 source-only route using externalnav.parm is not evidenced'),
('NVIDIA profile','NOT VERIFIED','V9 preparation nvidia and current host-images.log','Effective target renderer/resources untested'),
('Host environment','NOT VERIFIED','V9 historical preflight and current host-images.log','Runtime scheduling equivalence unproven'),
('Applied R1 parameters','NOT AVAILABLE','Historical V9 BIN and PARM decoded','No current R1 BIN or live attestation')]
(out/'E2_CONFIGURATION_COMPARISON.json').write_text(json.dumps(
    [dict(component=a,status=b,evidence=c,limitation=d) for a,b,c,d in items],indent=2)+'\n')
descriptions={
'collection_exits_and_cleanup':('Exit 0','collection.exit'),
'phases_complete':('before/on/after/end present','phases.jsonl'),
'phase_order':('before < on < after < end, monotonic s','phases.jsonl'),
'camera_shape_preserved':('640×480 RGB, 3 bytes/pixel','native.jsonl'),
'witness_health':('no witness failure','witness.json'),
'expected_disarmed_heartbeat_evidence':('v2-crc-source-role-disarmed-sustained and ≥3 verified heartbeats','witness.json'),
'witness_covers_phases':('start ≤ before and end ≥ end, monotonic s','witness.json;phases.jsonl'),
'capture_bounds':('one start/end, span ≥ max(60, configured duration), wall s','source/stages.jsonl;source/configuration.json'),
'isolated_profile_enabled':('isolated IMU + profiling + subscriber minimum ≥1','source/configuration.json'),
'publication_limit_unchanged':('configured maximum exactly 0.157 sim s','source/configuration.json'),
'worker_health':('worker stopped, no failure/fault','source/capture_meta.json'),
'profile_complete':('exactly one profile summary','source/stages.jsonl'),
'no_record_overflow':('zero capture/metric/profile drops/overflows','source/capture_meta.json;source/stages.jsonl'),
'no_recovery_or_imu_gap':('gaps = recoveries = 0','source/summary.json'),
'one_clock_publisher':('nonempty records and exactly one publisher each','source/capture_meta.json'),
'source_and_independent_messages':('both streams nonempty','source/publications.jsonl;observer/input.jsonl'),
'stamp_order_unique':('strictly increasing simulation timestamps in both streams','source/publications.jsonl;observer/input.jsonl'),
'independent_delivery':('identical timestamp sequences','source/publications.jsonl;observer/input.jsonl'),
'independent_data_valid':('nonempty receiver input; all valid flags true','observer/input.jsonl'),
'source_rows_match_publications':('published stream timestamp sequence equals publication records','source/stream.jsonl;source/publications.jsonl'),
'publication_checks':('at least one eligible publication; ready; no error; valid clock; source age [0,0.157] sim s; callback age [0,0.5] wall s; subscribers ≥1','source/stream.jsonl'),
'no_post_ready_clock_errors':('no clock errors after first publication','source/stream.jsonl;source/publications.jsonl'),
'publication_host_order':('finite strictly increasing publication wall monotonic s','source/publications.jsonl'),
'publication_availability':('nonempty; max inter-message and trailing silence ≤0.5 wall s','source/publications.jsonl;source/stages.jsonl'),
'subscriber_host_order':('finite strictly increasing reception wall monotonic s','observer/input.jsonl'),
'subscriber_availability':('nonempty; max inter-message and trailing silence ≤0.5 wall s','observer/input.jsonl;source/stages.jsonl'),
'bounded_readiness_and_observation':('startup ≤10 wall s; post-ready ≥ max(60,configured duration)−10 wall s','source/publications.jsonl;source/stages.jsonl'),
'ipc_trace_present':('nonempty IPC metric trace','source/capture_meta.json'),
'no_publication_while_gate_blocked':('ready at each publication','source/gate_transitions.json;source/publications.jsonl'),
'imu_order_and_max_gap':('>1 record; positive step ≤0.02+1e-9 sim s','source/imu.jsonl'),
'ros_clock_order':('>1 record; nondecreasing simulation labels','source/clocks.jsonl'),
'imu_ipc_receipt_order':('finite 0 ≤ arrival ≤ receipt, wall s; nondecreasing arrival and IPC sequence','source/imu.jsonl'),
'clock_ipc_receipt_order':('finite 0 ≤ arrival ≤ receipt, wall s; nondecreasing arrival and IPC sequence','source/clocks.jsonl')}
for phase in ('before','on','after'):
    for kind in ('camera','clock','imu'):
        descriptions[f'{phase}_{kind}_present']=('>1 native record within phase','native.jsonl;phases.jsonl')
        descriptions[f'{phase}_{kind}_order']=(
            ('nondecreasing' if kind=='clock' else 'strictly increasing')+' simulation labels','native.jsonl;phases.jsonl')
    descriptions[f'{phase}_resources_present']=('>1 resource sample within phase','resources.json;phases.jsonl')
    descriptions[f'{phase}_cpu_stat_available']=('nonempty phase and all samples contain cpu_stat','resources.json;phases.jsonl')
with (out/'E2_VALIDATION_MATRIX.csv').open('w',newline='') as target:
    w=csv.writer(target,lineterminator='\n')
    w.writerow(['Criterion ID','Description','Expected result','Requirement source','Historical V9 result',
                'Historical evidence reference','Current AMD64-R1 evidence','Configuration equivalence status',
                'Current verdict','Remaining limitation'])
    for check in old_report['checks']:
        key=check['name']
        expect,files=('nonempty raw file other than []','source/'+key.removeprefix('evidence_')) if key.startswith('evidence_') else descriptions[key]
        w.writerow([key,key.replace('_',' '),expect,source_link,'HISTORICAL '+check['status'],
                    '; '.join(prefix+f for f in files.split(';')),'No current runtime capture',
                    'UNPROVEN','NOT TESTED','R1 parameter/route difference; E1 runtime prerequisite pending'])
    w.writerow(['E2-series','AMD64-R1 source-only series','Author §4: three 60 s + one ≥200 s, each 62/62 when revalidation required',
                'AMD64_R1_DECISIONS_UK.md §4 and E1_AUTHOR_DECISIONS.md §B','One exact local V9 capture',
                prefix+'SOURCE_RESULT.json','No current runtime capture','DIFFERENT','BLOCKED','Target E1 and approved R1 E2 procedure'])
assert len(old_report['checks'])==62
