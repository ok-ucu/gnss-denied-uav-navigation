import json
from pathlib import Path
import tempfile
from analyze_navigation_clocks import analyze
from matched_physics.analyze_clock_evidence import review
from test_matched_physics import ClockMetadataTests

for name in ('missing', 'null row', 'malformed JSON', 'zero host span', 'pause missing'):
    with tempfile.TemporaryDirectory() as temp:
        root=Path(temp); ClockMetadataTests().fixture(root)
        gz=root/'gazebo_clock.jsonl'
        if name=='missing': gz.unlink()
        if name=='null row': gz.write_text('null\n')
        if name=='malformed JSON': gz.write_text('{\n')
        if name=='zero host span':
            rows=[json.loads(line) for line in gz.read_text().splitlines()]
            rows[-1]['host_ns']=rows[0]['host_ns']
            gz.write_text(''.join(json.dumps(row)+'\n' for row in rows))
        try:
            result=(review if name=='pause missing' else analyze)(root)
            print(name,result.get('evidence_status'),result.get('reason'))
        except (TypeError, OSError, ValueError, ArithmeticError) as exc:
            print(name,type(exc).__name__)
