import csv,json,sys
from collections import Counter
from pathlib import Path
from physics_clock_mapping import AppliedClockMapping,PATCHED_SHA
p=Path(sys.argv[1])
rows=[(round(float(r[0])*1e9),int(r[4])*1000,int(r[6]),int(r[1]),int(r[2])) for r in csv.reader((p/'applied.csv').open())]
delta=[tuple(y-x for x,y in zip(a[:3],b[:3])) for a,b in zip(rows,rows[1:])]
clocks=[json.loads(s) for s in (p/'source-probe/source/clocks.jsonl').read_text().splitlines()]
r=json.loads((p/'source-probe/SOURCE_RESULT.json').read_text())
print('matched simulation labels',len(set(x[0] for x in rows)&set(x['stamp_ns'] for x in clocks)), 'of',len(clocks),'ROS clock records')
print('applied rows',len(rows),'parser flags',dict(Counter(x[3:] for x in rows)))
print('source/target/host max intervals ms',[max(x[i] for x in delta)/1e6 for i in range(3)])
print('source/target/host nonincreasing intervals',[sum(x[i]<=0 for x in delta) for i in range(3)])
print('source intervals >25ms',sum(x[0]>25_000_000 for x in delta))
print('publication age evidence',r['measurements']['publication_age_sim_s'])
print('historical mapper pin',PATCHED_SHA)
try:
    AppliedClockMapping('offline-identity-check','d8c8aa1126156c7c124fddb0dc0908704e0b9779a5b9fc5e40d24fa39b5f0d36')
except ValueError as e: print('amd64 direct mapper admission:',str(e))
else: raise AssertionError('Expected unreviewed identity refusal')
