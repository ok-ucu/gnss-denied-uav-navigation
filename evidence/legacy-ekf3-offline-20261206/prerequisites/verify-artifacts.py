import json,sys
from pathlib import Path
from runtime_candidate import verify_builds,sha,elf_arch
for arg in sys.argv[1:]:
    p=Path(arg)
    q=json.loads(p.read_text())
    print(p,flush=True)
    print({k:q[k] for k in ('architecture','images','firmware_sha256','overlay_sha256','runtime_admitted','execution_allowed','forwarding_enabled')})
    for directory,name,key in [('firmware_dir','arducopter','firmware_sha256'),('overlay_dir','lib/libgnss_mavros_time_patch.so','overlay_sha256')]:
        f=p.parent/q[directory]/name
        if f.is_file():
            print(f.name,elf_arch(f),sha(f),'digest_matches=',sha(f)==q[key])
        else: print('MISSING',f)
    try:
        binary,lib=verify_builds(*(p.parent/q[k] for k in ('firmware_dir','mavros_record_dir','overlay_dir')),q['architecture'])
    except (OSError,ValueError) as e:
        print('verify_builds FAIL',str(e))
    else:
        print('verify_builds PASS; artifact provenance only',sha(binary)==q['firmware_sha256'],sha(lib)==q['overlay_sha256'])
