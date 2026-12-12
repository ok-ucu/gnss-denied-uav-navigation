"""Real-flight consistency checks without a reference trajectory (Phase 2, OFFLINE).

The 2026-12-12 flight has no GPS in the flight-controller log, so no error plot
against Ground Truth is possible. These checks compare what the downward video
measures with INDEPENDENT flight-controller sensors on the same synchronized clock
(log_t = video_t + offset from real_flight.sync_offset):

  1. yaw:    image rotation integrated over the flight  vs  ATT.Yaw change.
  2. climb:  image expansion (similarity scale, fx-free)  vs  baro climb rate.
             For a downward camera d ln(scale)/dt = -h'/h, so h'_video = -h * dln(s)/dt.
  3. accel:  second derivative of the FlowFrontend track (fx ASSUMED)  vs  IMU specific
             force rotated by ATT plus gravity, both low-passed. The least-squares gain k
             (IMU = k * video) is the scale error of the track: fx_estimate = fx_assumed / k.

Not checked: VIO height (it IS the baro height, an input), absolute position.
Inputs are read only; outputs go to a NEW directory: consistency.json, series CSVs and
consistency.png (matplotlib, optional).
"""
import argparse
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
import real_flight as rf  # noqa: E402

G = 9.80665


def load_log(path):
    """real_flight.load_bin plus IMU accelerations (instance 0, FRD, m/s^2)."""
    log = rf.load_bin(path)
    from e1_gate import dataflash
    acc = []
    reader = dataflash.read(Path(path).read_bytes())
    while True:
        try:
            name, row = next(reader)
        except StopIteration:
            break
        if name == 'IMU' and row.get('I', 0) == 0:
            acc.append((row['TimeUS'] / 1e6, row['AccX'], row['AccY'], row['AccZ']))
    acc.sort()
    log['acc'] = acc
    return log


def video_motion(path, scale=.5):
    """[(t_mid_s, dtheta_rad, dlog_scale, inliers)] per consecutive frame pair, and fps."""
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
            row = ((i - .5) / fps, float('nan'), float('nan'), 0)
            p0 = cv2.goodFeaturesToTrack(prev, 300, .01, 8)
            if p0 is not None and len(p0) >= 15:
                p1, st, _ = cv2.calcOpticalFlowPyrLK(prev, g, p0, None, winSize=(21, 21), maxLevel=4)
                good = st.ravel() == 1
                if good.sum() >= 15:
                    M, inl = cv2.estimateAffinePartial2D(p0[good], p1[good], ransacReprojThreshold=1.5)
                    if M is not None and inl is not None and inl.sum() >= 15:
                        row = ((i - .5) / fps, float(np.arctan2(M[1, 0], M[0, 0])),
                               float(np.log(np.hypot(M[0, 0], M[1, 0]))), int(inl.sum()))
            out.append(row)
        prev, i = g, i + 1
    cap.release()
    return out, fps


def _unwrap_deg(values):
    out, prev = [], None
    for v in values:
        if prev is not None:
            v = prev + (v - prev + 180.0) % 360.0 - 180.0
        out.append(v)
        prev = v
    return out


def _smooth(ts, vs, window_s):
    """Centred moving average over +-window_s/2 (ts sorted)."""
    out, lo, hi, acc = [], 0, 0, 0.0
    for t in ts:
        while hi < len(ts) and ts[hi] <= t + window_s / 2:
            acc += vs[hi]
            hi += 1
        while ts[lo] < t - window_s / 2:
            acc -= vs[lo]
            lo += 1
        out.append(acc / (hi - lo))
    return out


def _rms(values):
    return math.sqrt(sum(v * v for v in values) / len(values)) if values else None


def _corr(a, b):
    n = len(a)
    if n < 3:
        return None
    ma, mb = sum(a) / n, sum(b) / n
    sa = math.sqrt(sum((x - ma) ** 2 for x in a))
    sb = math.sqrt(sum((y - mb) ** 2 for y in b))
    return None if sa == 0 or sb == 0 else sum((x - ma) * (y - mb) for x, y in zip(a, b)) / (sa * sb)


def yaw_consistency(motion, sign, offset_s, att, window):
    """Image rotation integrated in [window] (log s) vs ATT.Yaw change; sign from sync."""
    at = [r[0] for r in att]
    yaw = _unwrap_deg([r[3] for r in att])
    rows, video = [], 0.0
    y0 = None
    for t, d, _, _ in motion:
        lt = t + offset_s
        if not window[0] <= lt <= window[1]:
            continue
        if math.isfinite(d):
            video += sign * math.degrees(d)
        ref = rf._interp(at, yaw, lt)
        if y0 is None:
            y0 = ref
        rows.append((round(lt, 4), round(video, 3), round(ref - y0, 3), round(video - (ref - y0), 3)))
    if len(rows) < 10:
        raise ValueError('Too few video rows in the yaw window')
    errors = [r[3] for r in rows]
    span = rows[-1][0] - rows[0][0]
    return rows, dict(samples=len(rows), yaw_change_att_deg=round(max(abs(r[2]) for r in rows), 1),
                      rms_deg=round(_rms(errors), 2), max_abs_deg=round(max(abs(e) for e in errors), 2),
                      end_deg=round(errors[-1], 2), drift_deg_per_min=round(errors[-1] / span * 60, 2))


def climb_consistency(motion, fps, offset_s, ctun, base_alt, window, min_height=1.0, smooth_s=1.0):
    """Video climb rate -h*dln(s)/dt vs baro climb rate, both smoothed over smooth_s."""
    ct = [r[0] for r in ctun]
    balt = [r[2] - base_alt for r in ctun]
    ts, vid = [], []
    for t, _, ls, _ in motion:
        lt = t + offset_s
        h = rf._interp(ct, balt, lt)
        if window[0] <= lt <= window[1] and math.isfinite(ls) and h >= min_height:
            ts.append(lt)
            vid.append(-h * ls * fps)
    if len(ts) < 30:
        raise ValueError('Too few video rows above min_height for the climb check')
    vid = _smooth(ts, vid, smooth_s)
    # Baro climb rate: central difference of the 10 Hz altitude, then the same smoothing.
    bt = [(a + b) / 2 for a, b in zip(ct, ct[1:])]
    br = [(h1 - h0) / (t1 - t0) if t1 > t0 else 0.0 for t0, t1, h0, h1 in zip(ct, ct[1:], balt, balt[1:])]
    br = _smooth(bt, br, smooth_s)
    ref = [rf._interp(bt, br, t) for t in ts]
    rows = [(round(t, 4), round(v, 4), round(r, 4), round(v - r, 4)) for t, v, r in zip(ts, vid, ref)]
    errors = [r[3] for r in rows]
    return rows, dict(samples=len(rows), min_height_m=min_height, smooth_s=smooth_s,
                      corr=round(_corr(vid, ref), 3), rms_m_s=round(_rms(errors), 3),
                      baro_rate_rms_m_s=round(_rms(ref), 3))


def accel_consistency(track, offset_s, acc, att, window, fx_assumed, smooth_s=1.0, highpass_s=4.0):
    """Horizontal acceleration, band smooth_s..highpass_s: d2/dt2 of the video track vs
    IMU R*f (gravity is vertical, so it drops out of the horizontal part). Rows hold the
    video term already multiplied by the fitted complex gain."""
    pts = [(t + offset_s, n, e) for t, n, e, h, inl in track if window[0] <= t + offset_s <= window[1]]
    if len(pts) < 30:
        raise ValueError('Too few track points in the window')
    ts = [p[0] for p in pts]
    sn = _smooth(ts, [p[1] for p in pts], smooth_s)
    se = _smooth(ts, [p[2] for p in pts], smooth_s)
    vt = [(a + b) / 2 for a, b in zip(ts, ts[1:])]
    vn = [(b - a) / (t1 - t0) for a, b, t0, t1 in zip(sn, sn[1:], ts, ts[1:])]
    ve = [(b - a) / (t1 - t0) for a, b, t0, t1 in zip(se, se[1:], ts, ts[1:])]
    vn, ve = _smooth(vt, vn, smooth_s), _smooth(vt, ve, smooth_s)
    atv = [(a + b) / 2 for a, b in zip(vt, vt[1:])]
    an = [(b - a) / (t1 - t0) for a, b, t0, t1 in zip(vn, vn[1:], vt, vt[1:])]
    ae = [(b - a) / (t1 - t0) for a, b, t0, t1 in zip(ve, ve[1:], vt, vt[1:])]
    # IMU specific force -> NED acceleration, horizontal part.
    att_t = [r[0] for r in att]
    roll, pitch = [r[1] for r in att], [r[2] for r in att]
    yaw = _unwrap_deg([r[3] for r in att])
    it, imu_n, imu_e = [], [], []
    for t, fx, fy, fz in acc:
        if not window[0] - smooth_s <= t <= window[1] + smooth_s:
            continue
        R = rf.body_to_ned(rf._interp(att_t, roll, t), rf._interp(att_t, pitch, t), rf._interp(att_t, yaw, t))
        a = R.dot([fx, fy, fz])
        it.append(t)
        imu_n.append(float(a[0]))
        imu_e.append(float(a[1]))
    imu_n, imu_e = _smooth(it, imu_n, smooth_s), _smooth(it, imu_e, smooth_s)
    ref_n = [rf._interp(it, imu_n, t) for t in atv]
    ref_e = [rf._interp(it, imu_e, t) for t in atv]
    # High-pass both: without GPS the attitude tilt error puts tenths of m/s^2 of slowly
    # varying false horizontal acceleration into the IMU term (and a bias); a real
    # sustained acceleration of that size would mean metres per second within seconds.
    def highpass(ts_, v):
        slow = _smooth(ts_, v, highpass_s)
        return [x - s for x, s in zip(v, slow)]
    an, ae = highpass(atv, an), highpass(atv, ae)
    ref_n, ref_e = highpass(atv, ref_n), highpass(atv, ref_e)
    # Complex least squares ref = c * video: |c| = scale gain, arg c = camera mount yaw error.
    # A mirrored camera axis is not a rotation: try the conjugate as well, keep the better.
    zr = [complex(n, e) for n, e in zip(ref_n, ref_e)]
    corr_fixed = _corr(an + ae, ref_n + ref_e)
    best = None
    for mirrored in (False, True):
        zv = [complex(n, -e if mirrored else e) for n, e in zip(an, ae)]
        den = sum(abs(v) ** 2 for v in zv)
        c = sum(v.conjugate() * r for v, r in zip(zv, zr)) / den if den else complex('nan')
        fitted = [c * v for v in zv]
        corr_rot = _corr([f.real for f in fitted] + [f.imag for f in fitted], ref_n + ref_e)
        if best is None or (corr_rot or -1) > (best[3] or -1):
            best = (mirrored, c, fitted, corr_rot)
    mirrored, c, fitted, corr_rot = best
    k, theta = abs(c), math.degrees(math.atan2(c.imag, c.real))
    rows = [(round(t, 4), round(f.real, 4), round(r1, 4), round(f.imag, 4), round(r2, 4))
            for t, f, r1, r2 in zip(atv, fitted, ref_n, ref_e)]
    residual = [abs(r - f) for f, r in zip(fitted, zr)]
    return rows, dict(samples=len(atv), smooth_s=smooth_s, highpass_s=highpass_s,
                      corr_fixed_axes=round(corr_fixed, 3), corr=round(corr_rot, 3),
                      gain_imu_over_video=round(k, 3), mount_yaw_deg=round(theta, 1), mirrored=mirrored,
                      residual_rms_m_s2=round(_rms(residual), 3), fx_assumed_px=fx_assumed,
                      fx_estimate_px=round(fx_assumed / k) if k and math.isfinite(k) else None)


def _csv(path, header, rows):
    with Path(path).open('x') as f:
        f.write(header + '\n')
        for r in rows:
            f.write(','.join(str(v) for v in r) + '\n')


def plot(out, yaw_rows, climb_rows, accel_rows, summary):
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        return False
    fig, ax = plt.subplots(3, 1, figsize=(10, 11), constrained_layout=True)
    t = [r[0] for r in yaw_rows]
    ax[0].plot(t, [r[2] for r in yaw_rows], label='ATT.Yaw change')
    ax[0].plot(t, [r[1] for r in yaw_rows], label='video rotation, integrated')
    ax[0].plot(t, [r[3] for r in yaw_rows], label='difference', color='0.4', lw=.8)
    ax[0].set(ylabel='deg', title='Yaw: video vs flight controller (RMS %.1f deg)' % summary['yaw']['rms_deg'])
    t = [r[0] for r in climb_rows]
    ax[1].plot(t, [r[2] for r in climb_rows], label='baro climb rate')
    ax[1].plot(t, [r[1] for r in climb_rows], label='video expansion x baro height (fx-free)')
    ax[1].set(ylabel='m/s', title='Climb rate (corr %.2f, RMS %.2f m/s)' % (
        summary['climb']['corr'], summary['climb']['rms_m_s']))
    t = [r[0] for r in accel_rows]
    s = summary['accel']
    ax[2].plot(t, [r[2] for r in accel_rows], label='IMU north')
    ax[2].plot(t, [r[1] for r in accel_rows], label='video north (fitted gain, rotation)')
    ax[2].plot(t, [r[4] for r in accel_rows], label='IMU east')
    ax[2].plot(t, [r[3] for r in accel_rows], label='video east (fitted gain, rotation)')
    ax[2].set(xlabel='flight-controller log time, s', ylabel='m/s^2',
              title='Horizontal acceleration %.0f-%.0f s band (corr %.2f, k %.2f -> fx ~%s px, mount %+.0f deg)' % (
                  s['smooth_s'], s['highpass_s'], s['corr'], s['gain_imu_over_video'], s['fx_estimate_px'],
                  s['mount_yaw_deg']))
    for a in ax:
        a.grid(alpha=.3)
        a.legend(fontsize=8)
    fig.savefig(out / 'consistency.png', dpi=110)
    plt.close(fig)
    return True


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--bin', type=Path, required=True)
    p.add_argument('--video', type=Path, required=True)
    p.add_argument('--offset', type=float, required=True, help='log_t = video_t + offset (real_flight sync.json)')
    p.add_argument('--sign', type=int, choices=(-1, 1), default=-1, help='sync sign (image vs body rotation)')
    p.add_argument('--fx', type=float, default=1050., help='ASSUMED focal length for the track, px of the full video')
    p.add_argument('--min-height', type=float, default=1.0, help='climb check only above this baro height, m')
    p.add_argument('--out', type=Path, required=True, help='NEW output directory')
    a = p.parse_args(argv)
    a.out.mkdir(parents=True, exist_ok=False)
    log = load_log(a.bin)
    if not log['motors_on_s']:
        raise ValueError('No motors-on interval in CTUN')
    motion, fps = video_motion(a.video)
    video_end = motion[-1][0] + a.offset
    window = (max(log['motors_on_s'][0], motion[0][0] + a.offset), min(log['motors_on_s'][1], video_end))
    base = rf._interp([r[0] for r in log['ctun']], [r[2] for r in log['ctun']], log['motors_on_s'][0])
    yaw_rows, yaw = yaw_consistency(motion, a.sign, a.offset, log['att'], window)
    climb_rows, climb = climb_consistency(motion, fps, a.offset, log['ctun'], base, window, a.min_height)
    track = rf.video_track(a.video, a.offset, log, a.fx)
    accel_rows, accel = accel_consistency(track, a.offset, log['acc'], log['att'], window, a.fx)
    summary = dict(scope='OFFLINE consistency of video vs flight-controller sensors; NOT an error against '
                         'Ground Truth (no GPS in this log)',
                   bin_sha256=log['sha256'], offset_s=a.offset, sign=a.sign, window_log_s=window,
                   imu_rate_hz=round(len(log['acc']) / (log['acc'][-1][0] - log['acc'][0][0]), 1),
                   yaw=yaw, climb=climb, accel=accel)
    _csv(a.out / 'yaw.csv', 'log_t_s,video_deg,att_deg,diff_deg', yaw_rows)
    _csv(a.out / 'climb.csv', 'log_t_s,video_m_s,baro_m_s,diff_m_s', climb_rows)
    _csv(a.out / 'accel.csv', 'log_t_s,video_n,imu_n,video_e,imu_e', accel_rows)
    summary['plot'] = plot(a.out, yaw_rows, climb_rows, accel_rows, summary)
    (a.out / 'consistency.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == '__main__':
    sys.exit(main())
