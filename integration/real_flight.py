"""Real-flight data (Phase 2): DataFlash BIN + downward video -> synchronized VO track.

OFFLINE ONLY. No FCU, no MAVLink, no simulator. Inputs are files recorded on a real
flight; outputs are new files in an explicit, not yet existing directory.

What it does (each step writes its own evidence):
  1. load_bin:   IMU (instance 0), ATT, CTUN from the BIN with the repository reader
                 (e1_gate/dataflash.py), no pymavlink.
  2. video_rotation: per-frame image rotation (rad) from a similarity fit of tracked
                 corners. A downward camera rotates with the body yaw.
  3. sync_offset: log time = video time + offset. The offset maximises |corr| between
                 the image rotation rate and IMU GyrZ; checked separately on both halves.
  4. video_track: the project's own FlowFrontend (vio/vio_frontend.py) on every
                 `step`-th frame, with baro height (CTUN.BAlt), IMU gyro derotation and
                 ATT attitude at the synchronized log time -> north/east path.
  5. write_gpx:  the path as GPX around an explicit origin, for f1track
                 (gpx_route.py keeps only the SHAPE; it rescales to the simulator box).

ASSUMPTIONS, recorded in summary.json, none verified by a calibration:
  * focal length fx in px of the full-resolution video (phone unknown; 900-1200 bracket),
  * camera mount as FlowFrontend expects (frame x = body right, frame y = body back),
  * height above ground = barometric altitude above the take-off point.
The result is a plausible shape of the flown path, NOT a reference trajectory.
"""
import argparse
import bisect
import hashlib
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent
EARTH_M_PER_DEG = 111_320.0


def _interp(ts, vs, t):
    """Linear interpolation in sorted ts; clamps at the ends."""
    i = bisect.bisect_left(ts, t)
    if i <= 0:
        return vs[0]
    if i >= len(ts):
        return vs[-1]
    t0, t1 = ts[i - 1], ts[i]
    w = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
    return vs[i - 1] + w * (vs[i] - vs[i - 1])


def _interp_angle_deg(ts, vs, t):
    i = bisect.bisect_left(ts, t)
    if i <= 0:
        return vs[0]
    if i >= len(ts):
        return vs[-1]
    t0, t1 = ts[i - 1], ts[i]
    w = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
    d = (vs[i] - vs[i - 1] + 180.0) % 360.0 - 180.0
    return vs[i - 1] + w * d


def load_bin(path):
    """dict of sorted series from a DataFlash BIN (seconds since FCU boot)."""
    sys.path.insert(0, str(ROOT))
    from e1_gate import dataflash
    data = Path(path).read_bytes()
    imu, att, ctun = [], [], []
    reader = dataflash.read(data)
    while True:
        try:
            name, row = next(reader)
        except StopIteration as stop:
            stats = stop.value or {}
            break
        if name == 'IMU' and row.get('I', 0) == 0:
            imu.append((row['TimeUS'] / 1e6, row['GyrX'], row['GyrY'], row['GyrZ']))
        elif name == 'ATT':
            att.append((row['TimeUS'] / 1e6, row['Roll'], row['Pitch'], row['Yaw']))
        elif name == 'CTUN':
            ctun.append((row['TimeUS'] / 1e6, row['Alt'], row['BAlt'], row['ThO']))
    for series in (imu, att, ctun):
        series.sort()
    if not imu or not att or not ctun:
        raise ValueError('BIN lacks IMU/ATT/CTUN rows')
    motors = [t for t, _, _, tho in ctun if tho > .05]
    return dict(imu=imu, att=att, ctun=ctun, stats=stats, sha256=hashlib.sha256(data).hexdigest(),
                motors_on_s=[motors[0], motors[-1]] if motors else None)


def video_rotation(path, scale=.5):
    """[(t_mid_s, dtheta_rad, inliers)] for every consecutive frame pair, and fps."""
    import cv2
    import numpy as np
    cap = cv2.VideoCapture(str(path))
    if not cap.isOpened():
        raise ValueError('Cannot open video ' + str(path))
    fps = cap.get(cv2.CAP_PROP_FPS)
    prev, out, i = None, [], 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        g = cv2.cvtColor(cv2.resize(frame, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA),
                         cv2.COLOR_BGR2GRAY)
        if prev is not None:
            row = ((i - .5) / fps, float('nan'), 0)
            p0 = cv2.goodFeaturesToTrack(prev, 300, .01, 8)
            if p0 is not None and len(p0) >= 15:
                p1, st, _ = cv2.calcOpticalFlowPyrLK(prev, g, p0, None, winSize=(21, 21), maxLevel=4)
                good = st.ravel() == 1
                if good.sum() >= 15:
                    M, inl = cv2.estimateAffinePartial2D(p0[good], p1[good], ransacReprojThreshold=1.5)
                    if M is not None and inl is not None and inl.sum() >= 15:
                        row = ((i - .5) / fps, float(np.arctan2(M[1, 0], M[0, 0])), int(inl.sum()))
            out.append(row)
        prev, i = g, i + 1
    cap.release()
    return out, fps


def sync_offset(video_rate, imu, lo, hi, step=.01):
    """Best offset (log_t = video_t + offset) in [lo, hi] by |Pearson corr|.

    video_rate: [(t_s, rate_rad_s)] (NaN rows ignored); imu: [(t_s, gx, gy, gz)].
    Returns dict(offset_s, corr, sign, samples)."""
    import numpy as np
    v = np.array([(t, r) for t, r in video_rate if math.isfinite(r)])
    if len(v) < 50:
        raise ValueError('Too few valid video rotation samples for sync')
    it = np.array([r[0] for r in imu])
    gz = np.array([r[3] for r in imu])

    def corr(off):
        x = np.interp(v[:, 0] + off, it, gz)
        inside = (v[:, 0] + off >= it[0]) & (v[:, 0] + off <= it[-1])
        if inside.sum() < 50:
            return 0.0
        a, b = v[inside, 1], x[inside]
        if a.std() == 0 or b.std() == 0:
            return 0.0
        return float(np.corrcoef(a, b)[0, 1])

    grid = np.arange(lo, hi + step / 2, step)
    scores = [corr(o) for o in grid]
    best = int(np.argmax(np.abs(scores)))
    fine = np.arange(grid[best] - step, grid[best] + step + 1e-9, step / 10)
    fs = [corr(o) for o in fine]
    k = int(np.argmax(np.abs(fs)))
    return dict(offset_s=round(float(fine[k]), 4), corr=round(fs[k], 4),
                sign=1 if fs[k] > 0 else -1, samples=int(len(v)))


def sync_report(rotation, fps, imu, lo, hi):
    """Offset on the whole video and on each half (a stable offset is the check)."""
    rate = [(t, d * fps) for t, d, _ in rotation]
    half = len(rate) // 2
    whole = sync_offset(rate, imu, lo, hi)
    first = sync_offset(rate[:half], imu, lo, hi)
    second = sync_offset(rate[half:], imu, lo, hi)
    whole['halves_s'] = [first['offset_s'], second['offset_s']]
    whole['halves_agree'] = abs(first['offset_s'] - second['offset_s']) <= .1
    return whole


def body_to_ned(roll_deg, pitch_deg, yaw_deg):
    import numpy as np
    r, p, y = (math.radians(a) for a in (roll_deg, pitch_deg, yaw_deg))
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],
                     [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
                     [-sp, sr * cp, cr * cp]])


def video_track(path, offset_s, log, fx_full, step=3, scale=.5, min_height=.2):
    """[(video_t_s, north_m, east_m, height_m, inliers or 0)] with FlowFrontend."""
    import cv2
    sys.path.insert(0, str(ROOT.parent / 'vio'))
    from vio_frontend import FlowFrontend
    it = [r[0] for r in log['imu']]
    gyro = [[r[i] for r in log['imu']] for i in (1, 2, 3)]
    at = [r[0] for r in log['att']]
    roll, pitch, yaw = ([r[i] for r in log['att']] for i in (1, 2, 3))
    ct = [r[0] for r in log['ctun']]
    balt = [r[2] for r in log['ctun']]
    base = _interp(ct, balt, log['motors_on_s'][0]) if log['motors_on_s'] else balt[0]
    cap = cv2.VideoCapture(str(path))
    fps = cap.get(cv2.CAP_PROP_FPS)
    fe = FlowFrontend(fx_full * scale)
    n = e = 0.0
    last_t = None
    out, i = [], 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        if i % step:
            i += 1
            continue
        t = i / fps
        lt = t + offset_s
        h = max(_interp(ct, balt, lt) - base, min_height)
        g = cv2.cvtColor(cv2.resize(frame, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA),
                         cv2.COLOR_BGR2GRAY)
        w = [_interp(it, s, lt) for s in gyro]
        R = body_to_ned(_interp(at, roll, lt), _interp(at, pitch, lt), _interp_angle_deg(at, yaw, lt))
        res = fe.process(g, t, h, w, R)
        if res is not None and last_t is not None:
            n += float(res.v_xy[0]) * (t - last_t)
            e += float(res.v_xy[1]) * (t - last_t)
        out.append((round(t, 4), round(n, 4), round(e, 4), round(h, 3), res.n_inliers if res else 0))
        last_t = t
        i += 1
    cap.release()
    return out


def track_stats(track):
    path = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(track, track[1:]))
    valid = [r for r in track[1:] if r[4]]
    return dict(points=len(track), accepted=len(valid), accepted_share=round(len(valid) / max(1, len(track) - 1), 3),
                path_m=round(path, 2), end_from_start_m=round(math.hypot(track[-1][1], track[-1][2]), 2),
                max_radius_m=round(max(math.hypot(r[1], r[2]) for r in track), 2),
                max_height_m=round(max(r[3] for r in track), 2))


def write_gpx(path, track, origin, name):
    lat0, lon0 = origin
    k = math.cos(math.radians(lat0))
    lines = ['<?xml version="1.0" encoding="UTF-8"?>',
             '<gpx version="1.1" creator="gnss-vio real_flight.py" xmlns="http://www.topografix.com/GPX/1/1">',
             '<trk><name>%s</name><trkseg>' % name]
    for _, n, e, h, _ in track:
        lines.append('<trkpt lat="%.10f" lon="%.10f"><ele>%.2f</ele></trkpt>' % (
            lat0 + n / EARTH_M_PER_DEG, lon0 + e / (EARTH_M_PER_DEG * k), h))
    lines += ['</trkseg></trk>', '</gpx>', '']
    Path(path).write_text('\n'.join(lines))


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--bin', type=Path, required=True)
    p.add_argument('--video', type=Path, required=True)
    p.add_argument('--origin', required=True, help='lat,lon of the take-off point for the GPX')
    p.add_argument('--fx', type=float, default=1050., help='ASSUMED focal length, px of the full video')
    p.add_argument('--offset-range', default='0,40', help='search range lo,hi in s (log_t = video_t + offset)')
    p.add_argument('--offset', type=float, help='skip the search and use this offset')
    p.add_argument('--step', type=int, default=3, help='use every N-th video frame for the track')
    p.add_argument('--out', type=Path, required=True, help='NEW output directory')
    a = p.parse_args(argv)
    a.out.mkdir(parents=True, exist_ok=False)
    origin = tuple(float(v) for v in a.origin.split(','))
    log = load_bin(a.bin)
    rotation, fps = video_rotation(a.video)
    if a.offset is None:
        lo, hi = (float(v) for v in a.offset_range.split(','))
        sync = sync_report(rotation, fps, log['imu'], lo, hi)
    else:
        sync = dict(offset_s=a.offset, given=True)
    (a.out / 'sync.json').write_text(json.dumps(sync, indent=2) + '\n')
    print('SYNC', json.dumps(sync))
    track = video_track(a.video, sync['offset_s'], log, a.fx, step=a.step)
    with (a.out / 'track.csv').open('w') as f:
        f.write('video_t_s,north_m,east_m,height_m,inliers\n')
        for row in track:
            f.write(','.join(str(v) for v in row) + '\n')
    write_gpx(a.out / 'track.gpx', track, origin, 'real flight from video + BIN (fx %.0f px ASSUMED)' % a.fx)
    summary = dict(scope='OFFLINE real-flight shape estimate; not a reference trajectory',
                   bin=str(a.bin), bin_sha256=log['sha256'],
                   video=str(a.video), video_sha256=hashlib.sha256(a.video.read_bytes()).hexdigest(),
                   video_fps=fps, video_pairs=len(rotation), motors_on_log_s=log['motors_on_s'],
                   sync=sync, fx_px_assumed=a.fx, step=a.step, origin=origin,
                   assumptions=['fx not calibrated', 'camera mount as vio_frontend.FlowFrontend expects',
                                'height = baro altitude above take-off'],
                   track=track_stats(track))
    (a.out / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    print('TRACK', json.dumps(summary['track']))
    return 0


if __name__ == '__main__':
    sys.exit(main())
