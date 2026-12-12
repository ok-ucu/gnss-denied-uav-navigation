"""Recorded GPS track (GPX) -> f1track waypoints for a SIMULATED flight. Host-side, offline.

The track keeps its SHAPE, not its place: the first fix becomes the takeoff point A of the
simulation world (the flight origin stays the one of the validated DISARMED baseline). Steps:
  1. every <trkpt> -> metres north/east of the first fix (local equirectangular, < 0.1 % error at 1 km);
  2. moving-average smoothing over `window` fixes: a phone fix is 8-20 m noisy, raw jumps would be
     flown as zig-zags;
  3. one waypoint every `step` metres along the smoothed path, the last fix always kept;
  4. if any waypoint is farther than `max_radius` from A, the whole track is scaled down uniformly
     (the simulated field and the live 12 m fence are small); the factor is reported;
  5. more than `max_points` waypoints: the step grows until they fit.
The result is a demonstration route, not ground truth: a phone GPX is far below the 1-3 m logger
the TZ (section 6) accepts as a reference.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

EARTH_M_PER_DEG = 111319.49


def read_gpx(path):
    """[(lat, lon), ...] of every track point, in file order."""
    root = ET.parse(path).getroot()
    points = []
    for el in root.iter():
        if el.tag.rsplit('}', 1)[-1] == 'trkpt':
            lat, lon = float(el.get('lat')), float(el.get('lon'))
            if not (math.isfinite(lat) and math.isfinite(lon) and -90 <= lat <= 90 and -180 <= lon <= 180):
                raise ValueError('Invalid GPX point %r, %r' % (lat, lon))
            points.append((lat, lon))
    if len(points) < 2:
        raise ValueError('GPX needs at least two track points')
    return points


def to_local(points):
    lat0, lon0 = points[0]
    k = math.cos(math.radians(lat0))
    return [((lat-lat0)*EARTH_M_PER_DEG, (lon-lon0)*EARTH_M_PER_DEG*k) for lat, lon in points]


def smooth(ne, window):
    half = max(0, window//2)
    out = []
    for i in range(len(ne)):
        part = ne[max(0, i-half):i+half+1]
        out.append((sum(p[0] for p in part)/len(part), sum(p[1] for p in part)/len(part)))
    return [(0.0, 0.0)] + out[1:]  # A stays the takeoff point


def resample(ne, step):
    out, last = [], (0.0, 0.0)
    for p in ne[1:]:
        if math.dist(p, last) >= step:
            out.append(p)
            last = p
    if ne[-1] != last and math.dist(ne[-1], last) >= 0.5:
        out.append(ne[-1])
    return out


def waypoints(points, window=5, step=1.5, max_radius=9.0, max_points=20):
    """(waypoints [[n, e], ...], report) for route_wps_m."""
    ne = smooth(to_local(points), window)
    radius = max(math.hypot(*p) for p in ne)
    scale = 1.0 if radius <= max_radius else max_radius/radius
    ne = [(n*scale, e*scale) for n, e in ne]
    wps = resample(ne, step)
    while len(wps) > max_points:
        step *= 1.25
        wps = resample(ne, step)
    if not wps:
        raise ValueError('Track never leaves the takeoff point by %.1f m: nothing to fly' % step)
    report = dict(fixes=len(points), smoothing_window=window, scale=round(scale, 4), step_m=round(step, 3),
                  waypoints=len(wps), raw_radius_m=round(radius, 2),
                  path_m=round(sum(math.dist(a, b) for a, b in zip([(0, 0)]+wps, wps)), 2))
    return [[round(n, 3), round(e, 3)] for n, e in wps], report


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('gpx', type=Path)
    p.add_argument('--window', type=int, default=5)
    p.add_argument('--step', type=float, default=1.5)
    a = p.parse_args()
    wps, report = waypoints(read_gpx(a.gpx), a.window, a.step)
    report['gpx_sha256'] = hashlib.sha256(a.gpx.read_bytes()).hexdigest()
    print(json.dumps(dict(report=report, route_wps_m=wps), indent=1))


if __name__ == '__main__':
    main()
