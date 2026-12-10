"""Reconcile stored TIMESYNC replay files without starting any processes under test."""
import csv
from collections import Counter
import json
from pathlib import Path
import subprocess
import sys

base = Path(sys.argv[1])
directory = base / 'replay-final'
manifest = json.loads(Path('integration/e1_gate/AMD64_R1_MANIFEST.json').read_text())
def read(path):
    return json.loads(path.read_text())

suite = read(directory / 'suite.json')
names = ('minus','zero','plus','jitter','drift','domain','reset','bad_domain')
assert suite['passed'] == list(names[:-1])
assert suite['negative_domain'] == 'EXPECTED FAIL'
assert suite['overlay_sha256'] == manifest['overlay']['binary_sha256']
container, image, network = (base / 'container-final.txt').read_text().strip().rsplit(' ', 2)
assert image == manifest['images']['transport'] and network == 'none'
assert json.loads(container)['ExitCode'] == 0
assert all(int((base / (name + '.exit')).read_text()) == 0 for name in ('launcher','diagnostic'))
assert int((base / 'cleanup-inspect.exit').read_text()) == 1
print('Suite, image, overlay, network and exit artifacts match')
for name in names:
    folder = directory / name
    result = read(folder / 'result.json')
    shell_log = (directory / (name+'.log')).read_text()
    assert json.loads(shell_log[shell_log.index('{'):]) == {k:v for k,v in result.items() if k != 'timesync_statuses'}
    responses = read(folder / 'responses.json')
    assert len(responses) == result['timesync_responses'] == 54
    response_sources = {}
    for row in responses:
        ts, expected = row['tc1'], row['expected_offset_ns']
        assert type(ts) is int and type(expected) is int
        assert ts not in response_sources or response_sources[ts] == expected
        response_sources[ts] = expected
    offsets = [row['observed_offset_ns']-response_sources.get(row['remote_timestamp_ns'],
               -result['peer_offset_ns']) for row in result['timesync_statuses']]
    assert offsets and offsets == result['offset_errors_ns']
    wire_rows = [json.loads(line)['message'] for line in (folder / 'wire.jsonl').read_text().splitlines()]
    buckets = {}
    for kind, label in [('VISION_POSITION_ESTIMATE','pose'), ('VISION_SPEED_ESTIMATE','speed')]:
        stamps = [row['usec'] for row in wire_rows if row['mavpackettype'] == kind]
        assert len(stamps) == len(set(stamps)) == result['wire_counts'][label] == result['sent_counts'][label]
        buckets[label] = stamps
    assert result['child_exit'] == 0 and result['patched_overlay'] and result['offset_check'] == 'PASS'
    negative = name == 'bad_domain'
    assert result['clock_domain_status'] == ('FAIL' if negative else 'PASS')
    assert max(map(abs, offsets)) <= 20_000_000
    assert 'Plugin sys_time_patched initialized' in (folder / 'mavros.console.txt').read_text()
    print(name, 'expected rejection' if negative else 'historical pass',
          'child_exit', result['child_exit'], 'max_abs_ms', max(map(abs, offsets))/1e6,
          'wire', {k:len(v) for k,v in buckets.items()})
    if name == 'reset':
        events = result['reset_events']
        blocked = [row['stamp_ns'] for row in events if row.get('allowed') is False]
        init = [row['stamp_ns'] for row in events if row['event']=='explicit_new_reference_initialization']
        assert len(blocked) == 6 and len(init) == 1 and max(blocked) < init[0]
        assert all(all(ts//1000 not in stamps for ts in blocked) for stamps in buckets.values())
        print('reset', 'blocked stamps', blocked, 'reference initialized', init, 'wire reset counters', result['reset_counters'])
v9 = '08ed82e:evidence/legacy-v9-runtime-pass-20261206/runtime/run/evidence/'
def blob(suffix):
    return subprocess.check_output(['git','show',v9+suffix],text=True)
applied = list(csv.reader(blob('applied.csv').splitlines()))
assert all(len(r)==9 for r in applied)
flags = Counter((int(r[1]),int(r[2])) for r in applied)
host = [int(r[6]) for r in applied]
assert all(a<b for a,b in zip(host,host[1:]))
clocks = [json.loads(line) for line in blob('source-probe/source/clocks.jsonl').splitlines()]
assert all(type(row['stamp_ns']) is int for row in clocks)
print('V9 historical applied rows',len(applied),'flags',dict(flags),'max host interval ms',max(b-a for a,b in zip(host,host[1:]))/1e6)
print('V9 clock rows',len(clocks),'nondecreasing',all(a['stamp_ns']<=b['stamp_ns'] for a,b in zip(clocks,clocks[1:])))
