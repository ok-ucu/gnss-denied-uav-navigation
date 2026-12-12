"""Host load during a simulated flight: CPU clock, temperature, power, container throttling.

READ-ONLY observer for the AMD64-R1 stand. Run it in a SECOND terminal before the
flight and stop it with Ctrl+C after landing. It starts, stops and changes nothing:
it reads /proc, /sys and `docker ps`, and writes one JSON line per sample to an
explicit NEW file.

Why (AUDIT 20261212, f1real1/f1real3): VIO frames took 0.08-0.13 s of a 0.1 s budget
and 'consumer behind' skips came every ~0.5 s. Whether the host clock dropped (battery,
power profile, heat) or a container hit its CPU quota was not recorded. Each sample:
  host:  loadavg, mean/min core MHz, hottest thermal zone (degC), AC online, profile
  per gnss-p1-* container: cgroup v2 cpu.stat usage_usec, nr_throttled, throttled_usec
Pair with analyze_vio_gaps.py on the same run (both use host monotonic seconds and
wall time).
"""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import time


def parse_cpu_mhz(text):
    values = [float(line.split(':', 1)[1]) for line in text.splitlines() if line.startswith('cpu MHz')]
    return (round(sum(values) / len(values)), round(min(values))) if values else (None, None)


def parse_cpu_stat(text):
    out = {}
    for line in text.splitlines():
        key, _, value = line.partition(' ')
        if key in ('usage_usec', 'nr_periods', 'nr_throttled', 'throttled_usec'):
            out[key] = int(value)
    return out


def read(path):
    try:
        return Path(path).read_text()
    except OSError:
        return None


def hottest_c(root='/sys/class/thermal'):
    temps = []
    for zone in Path(root).glob('thermal_zone*/temp'):
        text = read(zone)
        if text and text.strip().lstrip('-').isdigit():
            temps.append(int(text) / 1000)
    return max(temps) if temps else None


def ac_online(root='/sys/class/power_supply'):
    states = [read(p) for p in Path(root).glob('A*/online')]
    states = [s.strip() for s in states if s]
    return None if not states else any(s == '1' for s in states)


def power_profile():
    try:
        return subprocess.run(['powerprofilesctl', 'get'], capture_output=True, text=True,
                              timeout=3).stdout.strip() or None
    except (OSError, subprocess.SubprocessError):
        return None


def containers(prefix):
    try:
        out = subprocess.run(['docker', 'ps', '--no-trunc', '--format', '{{.ID}} {{.Names}}',
                              '--filter', 'name=' + prefix], capture_output=True, text=True, timeout=5).stdout
    except (OSError, subprocess.SubprocessError):
        return {}
    return {name: cid for cid, _, name in (line.partition(' ') for line in out.splitlines()) if name}


def cgroup_cpu_stat(cid):
    for path in ('/sys/fs/cgroup/system.slice/docker-%s.scope/cpu.stat' % cid,
                 '/sys/fs/cgroup/docker/%s/cpu.stat' % cid):
        text = read(path)
        if text is not None:
            return parse_cpu_stat(text)
    return None


def sample(prefix, profile):
    mean, low = parse_cpu_mhz(read('/proc/cpuinfo') or '')
    load = (read('/proc/loadavg') or '').split()[:3]
    return dict(wall=round(time.time(), 3), host_monotonic_s=round(time.monotonic(), 3),
                loadavg=[float(v) for v in load] if load else None, mhz_mean=mean, mhz_min=low,
                hottest_c=hottest_c(), ac_online=ac_online(), power_profile=profile,
                containers={name: cgroup_cpu_stat(cid) for name, cid in sorted(containers(prefix).items())})


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--out', type=Path, required=True, help='NEW .jsonl file')
    p.add_argument('--interval', type=float, default=1.0)
    p.add_argument('--duration', type=float, default=900.0, help='stop after this many seconds')
    p.add_argument('--prefix', default='gnss-p1-', help='container name filter')
    a = p.parse_args(argv)
    end = time.monotonic() + a.duration
    with a.out.open('x') as f:
        try:
            while time.monotonic() < end:
                row = sample(a.prefix, power_profile())
                f.write(json.dumps(row) + '\n')
                f.flush()
                print('%s MHz %s/%s %s C ac=%s %s containers=%d' % (
                    time.strftime('%H:%M:%S'), row['mhz_mean'], row['mhz_min'], row['hottest_c'],
                    row['ac_online'], row['power_profile'], len(row['containers'])), flush=True)
                time.sleep(a.interval)
        except KeyboardInterrupt:
            pass
    return 0


if __name__ == '__main__':
    sys.exit(main())
