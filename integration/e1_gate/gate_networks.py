"""Docker networks left by AMD64-R1 gate runs: list, prune, check capacity.

Every gate run creates its own internal network (gnss-gpu-<run-id> for E2,
gnss-p1-integrated-<run-id> for E1/E3/E4/E5) and, by design, never removes it.
After a few dozen runs the daemon runs out of address pools and the next
`docker compose up` fails with "all predefined address pools have been fully
subnetted" (observed 2026-12-11, run 20261211-e2dlong).

  --list (default)        show gate networks and whether each could be removed
  --prune                 remove gate networks that no running container uses;
                          their `docker network inspect` rows are written first to
                          integration/linux_gpu_runs/network-prune/<UTC>.json
  --check-capacity N      create N temporary internal networks
                          (gnss-capacity-probe-<pid>-<i>) and remove them again;
                          exit 0 if all N were created, 2 otherwise

Only names matching PATTERN are ever removed; other projects' networks and
networks with a connected (running) container are left alone. Containers,
images and volumes are never touched. Exit codes: 0 OK, 2 problem.
"""
import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import subprocess
import sys

PATTERN = re.compile(r'^gnss-(gpu|p1-integrated)-[0-9]{8}-[a-z0-9]+$')
PROBE_PREFIX = 'gnss-capacity-probe-'
RUNS = Path(__file__).resolve().parent.parent / 'linux_gpu_runs'


def docker(args, timeout=30):
    """(exit code, stdout, stderr) of one docker CLI call."""
    result = subprocess.run(['docker', *args], capture_output=True, text=True, timeout=timeout)
    return result.returncode, result.stdout, result.stderr


def classify(rows):
    """Split `docker network inspect` rows into (removable, kept) with a reason per kept row.

    A gate network is removable only if no container is connected to it; Docker lists
    running (connected) containers under `Containers`."""
    removable, kept = [], []
    for row in rows:
        name = row.get('Name', '')
        if not PATTERN.fullmatch(name):
            kept.append((name, 'not a gate network'))
        elif row.get('Containers'):
            kept.append((name, 'in use by %d container(s)' % len(row['Containers'])))
        else:
            removable.append(name)
    return sorted(removable), sorted(kept)


def gate_rows(run=docker):
    code, out, err = run(['network', 'ls', '--filter', 'name=gnss-', '--format', '{{.Name}}'])
    if code != 0:
        raise RuntimeError('docker network ls failed: ' + err.strip())
    names = [n for n in out.split() if n]
    if not names:
        return []
    code, out, err = run(['network', 'inspect', *names])
    if code != 0:
        raise RuntimeError('docker network inspect failed: ' + err.strip())
    return json.loads(out)


def prune(rows, run=docker, record_dir=RUNS / 'network-prune', now=None):
    """Remove removable gate networks; write their inspect rows first. Returns the record path."""
    removable, kept = classify(rows)
    stamp = (now or datetime.now(timezone.utc)).strftime('%Y%m%dT%H%M%SZ')
    record_dir.mkdir(parents=True, exist_ok=True)
    path = record_dir / ('%s.json' % stamp)
    record = dict(utc=stamp, removable=removable, kept=[list(k) for k in kept],
                  inspect=[r for r in rows if r.get('Name') in removable], results={})
    with path.open('x') as output:  # evidence before any removal
        json.dump(record, output, indent=2)
    for name in removable:
        code, _, err = run(['network', 'rm', name])
        record['results'][name] = 'removed' if code == 0 else 'failed: ' + err.strip()
    path.write_text(json.dumps(record, indent=2) + '\n')
    return path, record


def check_capacity(count, run=docker, pid=None):
    """Create `count` temporary internal networks, then remove every one created. (ok, detail)."""
    pid = os.getpid() if pid is None else pid
    created, failure = [], None
    try:
        for i in range(count):
            name = '%s%d-%d' % (PROBE_PREFIX, pid, i)
            code, _, err = run(['network', 'create', '--internal', name])
            if code != 0:
                failure = err.strip() or 'docker network create failed'
                break
            created.append(name)
    finally:
        leftovers = [n for n in created if run(['network', 'rm', n])[0] != 0]
    if leftovers:
        return False, 'temporary probe networks not removed: %s' % leftovers
    if failure is not None:
        return False, 'only %d of %d networks could be created: %s' % (len(created), count, failure)
    return True, '%d networks available' % count


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = p.add_mutually_exclusive_group()
    mode.add_argument('--list', action='store_true', help='show gate networks (default)')
    mode.add_argument('--prune', action='store_true', help='remove unused gate networks')
    mode.add_argument('--check-capacity', type=int, metavar='N', help='probe that N new networks can be created')
    args = p.parse_args(argv)
    try:
        if args.check_capacity is not None:
            if not 1 <= args.check_capacity <= 20:
                p.error('--check-capacity must be 1..20')
            ok, detail = check_capacity(args.check_capacity)
            print(('CAPACITY OK: ' if ok else 'CAPACITY PROBLEM: ') + detail)
            return 0 if ok else 2
        rows = gate_rows()
        if args.prune:
            path, record = prune(rows)
            failed = {k: v for k, v in record['results'].items() if v != 'removed'}
            print('removed %d gate network(s), kept %d; record %s'
                  % (len(record['results']) - len(failed), len(record['kept']), path))
            for name, why in failed.items():
                print('  FAILED %s: %s' % (name, why))
            return 2 if failed else 0
        removable, kept = classify(rows)
        for name in removable:
            print('removable  ' + name)
        for name, why in kept:
            print('kept       %s (%s)' % (name, why))
        print('%d removable, %d kept. Remove with: python3 -B integration/e1_gate/gate_networks.py --prune'
              % (len(removable), len(kept)))
        return 0
    except (RuntimeError, OSError, ValueError, subprocess.TimeoutExpired) as exc:
        print('gate_networks: ' + str(exc), file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
