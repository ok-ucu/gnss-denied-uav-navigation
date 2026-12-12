#!/usr/bin/env python3
"""Best offline estimate from ONE real flight without GPS or range finder: scale, height check, track, spread.

    python3 vio_offline/real_flight_estimate.py REC30 --bin flight.BIN --offset 17.239 --out OUT

REC30: convert_real_flight.py --step 1 (every video frame, baro height). The estimator in vio/ is unmodified.

  1. FOCAL LENGTH from the accelerometer. Horizontal velocity integrated from the IMU in a band (0.2-0.8 Hz, where
     neither drift nor motor vibration dominates) must equal the velocity from image motion; fx is the only unknown.
     Interval: bootstrap over 4 s blocks. It does not cover errors of height or attitude.
  2. HEIGHT SOURCE. The image zoom gives ln(h1/h0) without fx; it is compared with the barometer and the EKF height.
  3. TRACK. The VIO runs on --step interleaved subsets of frames (no frame is shared). Output = their mean,
     spread = their disagreement. The gyro is smoothed by --eis-sigma first, because a stabilised video contains only
     the slow rotation (see video_motion_check.py).

The spread shows REPEATABILITY, not accuracy: fx, height and attitude errors are common to all subsets.
Writes OUT/estimate.json and OUT/track.csv.
"""
import argparse
import contextlib
import csv
import io
import json
import math
import os
import tempfile
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np

import recording as rec_io
import replay_vio
from calib_check import GyroIntegral
from convert_real_flight import read_log, vertical
from rotations import euler_to_R
from video_motion_check import smooth

FS = 30.0
MIN_H = 0.2


def image_motion(rec):
    """Rows (t_prev, t, flow_x, flow_y [px/s at the centre], zoom rate [1/s], >0 = the image expands)."""
    lk = dict(winSize=(21, 21), maxLevel=4)
    prev, prev_t, rows = None, None, []
    for t, path in zip(rec.frame_t, rec.frame_files):
        gray = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        p0 = cv2.goodFeaturesToTrack(prev, 300, 0.01, 8) if prev is not None else None
        if p0 is not None and len(p0) >= 20:
            p1, s1, _ = cv2.calcOpticalFlowPyrLK(prev, gray, p0, None, **lk)
            back, s2, _ = cv2.calcOpticalFlowPyrLK(gray, prev, p1, None, **lk)
            ok = (s1.ravel() == 1) & (s2.ravel() == 1) & (np.linalg.norm(p0 - back, axis=2).ravel() < 1.0)
            M = cv2.estimateAffinePartial2D(p0[ok], p1[ok], ransacReprojThreshold=1.5)[0] if ok.sum() >= 20 else None
            if M is not None:
                c, dt = np.array([gray.shape[1] / 2, gray.shape[0] / 2]), t - prev_t
                rows.append((prev_t, t, *((M[:, :2] @ c + M[:, 2] - c) / dt), math.log(math.hypot(M[0, 0], M[1, 0])) / dt))
        prev, prev_t = gray, t
    return np.array(rows)


def band(x, lo, hi, integrate=False):
    """Complex band-pass; optional integration in the frequency domain, so a bias cannot become a ramp."""
    X, q = np.fft.fft(x - x.mean()), np.fft.fftfreq(len(x), 1 / FS)
    keep = (np.abs(q) >= lo) & (np.abs(q) < hi)
    out = np.zeros_like(X)
    out[keep] = X[keep] / (2j * np.pi * q[keep]) if integrate else X[keep]
    return np.fft.ifft(out)


def focal_length(t, acc_h, flow_vel, rot_vel, lo, hi, blocks_s=4.0, n_boot=500, seed=0):
    """fx (px of the frames) with which flow_vel/fx - rot_vel equals the integrated acceleration.

    Complex horizontal vectors (north + i east). flow_vel = height * image motion [m px/s]."""
    a, F, G = band(acc_h, lo, hi, True), band(flow_vel, lo, hi), band(rot_vel, lo, hi)

    def solve(sel):
        return np.vdot(a[sel], F[sel]).real / (np.vdot(a[sel], a[sel]).real + np.vdot(a[sel], G[sel]).real)

    everything, size = np.arange(len(t)), int(blocks_s * FS)
    blocks = [everything[i:i + size] for i in range(0, len(t), size)]
    rng = np.random.default_rng(seed)
    boot = [solve(np.concatenate([blocks[i] for i in rng.integers(0, len(blocks), len(blocks))])) for _ in range(n_boot)]
    fx = solve(everything)
    v = F / fx - G
    corr = abs(np.vdot(a, v)) / (np.linalg.norm(a) * np.linalg.norm(v))
    return fx, np.percentile(boot, [2.5, 16, 84, 97.5]), corr


def height_check(motion, sources, start, end, window_s=10.0):
    """ln(h1/h0) per window from the image and from every height source; RMS difference per source."""
    mid, grid = motion[:, :2].mean(axis=1), np.arange(start, end, 1 / FS)
    total = np.concatenate([[0], np.cumsum(np.interp(grid, mid, motion[:, 4])) / FS])
    rows = []
    for a in np.arange(start, end - window_s + 1e-6, window_s):
        i, j = (int(round((x - start) * FS)) for x in (a, a + window_s))
        rows.append(dict(t0=float(a), t1=float(a + window_s), video=round(float(total[i] - total[j]), 3),
                         **{n: round(float(np.log(h(a + window_s) / h(a))), 3) for n, h in sources.items()}))
    rms = {n: round(float(np.sqrt(np.mean([(r["video"] - r[n]) ** 2 for r in rows]))), 3) for n in sources}
    return rows, rms


def subset(rec_dir, rec, gyro, phase, step, scale_fx, out):
    """A recording with every step-th frame and the given gyro; frames are linked, not copied."""
    (out / "mav0" / "cam0").mkdir(parents=True)
    (out / "mav0" / "imu0").mkdir()
    os.symlink((rec_dir / "mav0" / "cam0" / "data").resolve(), out / "mav0" / "cam0" / "data")
    names = [p.name for p in rec.frame_files][phase::step]
    (out / "mav0" / "cam0" / "data.csv").write_text("#t,file\n" + "".join(f"{n[:-4]},{n}\n" for n in names))
    with open(out / "mav0" / "imu0" / "data.csv", "w") as f:
        for t, g, a in zip(rec.imu_t, gyro, rec.acc):
            f.write(",".join([str(int(round(t * 1e9)) + rec.t0_ns), *(f"{v:.9g}" for v in (*g, *a))]) + "\n")
    for name in ("attitude.csv", "local_position.csv"):
        os.symlink((rec_dir / name).resolve(), out / name)
    cam = json.loads((rec_dir / "camera_params.json").read_text())
    cam["fx"], cam["fy"] = cam["fx"] * scale_fx, cam["fy"] * scale_fx
    (out / "camera_params.json").write_text(json.dumps(cam))
    return (int(names[0][:-4]) - rec.t0_ns) * 1e-9


def run_vio(folder, out):
    args = SimpleNamespace(recording=folder, out=out, camera_params=None, attitude="auto", yaw0_deg=0.0, vertical="auto",
                           gyro="mean", timeshift=None, scale=1.0, rate=30.0, start=0.0, end=None, only_sent=False,
                           ekf=[], frontend=[], vio_dir=None)
    with contextlib.redirect_stdout(io.StringIO()):
        s = replay_vio.run(args)
    rows = list(csv.DictReader(open(Path(out) / "states.csv")))
    states = np.array([[float(r[k]) for k in ("t", "n", "e", "d", "quality")] for r in rows])
    return states, s["accepted"] / s["counters"]["frames"]


def ensemble(rec_dir, rec, gyro, step, scale_fx, t):
    tracks, accepted, degraded = [], [], []
    with tempfile.TemporaryDirectory() as tmp:
        for phase in range(step):
            t0 = subset(rec_dir, rec, gyro, phase, step, scale_fx, Path(tmp) / f"rec{phase}")
            states, share = run_vio(Path(tmp) / f"rec{phase}", Path(tmp) / f"out{phase}")
            tracks.append(np.column_stack([np.interp(t, states[:, 0] + t0, states[:, k]) for k in (1, 2, 3)]))
            accepted.append(share)
            degraded.append(float(np.mean(states[:, 4] < 0.5)))
    return np.array(tracks), accepted, degraded


def track_numbers(track):
    xy = track[:, :2]
    return dict(path_m=round(float(np.linalg.norm(np.diff(xy[::10], axis=0), axis=1).sum()), 1),
                end_from_start_m=round(float(np.linalg.norm(xy[-1] - xy[0])), 1),
                max_radius_m=round(float(np.linalg.norm(xy - xy[0], axis=1).max()), 1))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recording", type=Path)
    ap.add_argument("--bin", type=Path, required=True)
    ap.add_argument("--offset", type=float, required=True, help="log time = video time + offset, s")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--eis-sigma", type=float, default=0.3, help="video_motion_check.py result; 0 = not stabilised")
    ap.add_argument("--step", type=int, default=6, help="frame subsets; 6 = 0.2 s between frames of one subset")
    ap.add_argument("--airborne", default="8,72", help="video seconds used for scale and height")
    a = ap.parse_args(argv)
    start, end = (float(v) for v in a.airborne.split(","))
    rec = rec_io.load(a.recording)
    motion = image_motion(rec)
    gyro = smooth(rec.imu_t, rec.gyro, a.eis_sigma)
    ekf_t, ekf_z, _ = vertical(read_log(a.bin), "ekf")
    sources = dict(baro=lambda t: np.maximum(-np.interp(t, rec.local_t, rec.local[:, 2]), MIN_H),
                   ekf=lambda t: np.maximum(-np.interp(t, ekf_t / 1e6 - a.offset, ekf_z), MIN_H))

    # 1. focal length
    t = np.arange(start, end, 1 / FS)
    att = [np.interp(rec.imu_t, rec.att_t, np.unwrap(rec.att[:, k])) for k in range(3)]
    acc = np.array([euler_to_R(*rpy) @ f for *rpy, f in zip(*att, rec.acc)])
    h, mid = sources["baro"](motion[:, 1]), motion[:, :2].mean(axis=1)
    rate = GyroIntegral(rec.imu_t, gyro).mean_rate(motion[:, 0], motion[:, 1])
    heading = np.exp(1j * np.interp(t, rec.att_t, np.unwrap(rec.att[:, 2])))
    on_grid = lambda x: np.interp(t, mid, x)
    body = lambda x, y: (on_grid(h * y) - 1j * on_grid(h * x)) * heading          # axes of vio_frontend.py
    acc_h = np.interp(t, rec.imu_t, acc[:, 0]) + 1j * np.interp(t, rec.imu_t, acc[:, 1])
    full = json.loads((a.recording / "meta.json").read_text())["image_scale"]
    fits = {}
    for lo, hi in ((0.15, 0.5), (0.2, 0.6), (0.2, 0.8), (0.3, 1.0)):
        fx, ci, corr = focal_length(t, acc_h, body(motion[:, 2], motion[:, 3]), body(rate[:, 0], rate[:, 1]), lo, hi)
        fits[f"{lo}-{hi} Hz"] = dict(fx_px=round(fx / full), ci68=[round(v / full) for v in ci[1:3]],
                                     ci95=[round(ci[0] / full), round(ci[3] / full)], corr=round(float(corr), 2))
    main_fit, used = fits["0.2-0.8 Hz"], rec.calib.fx / full

    # 2. height, 3. track
    windows, rms = height_check(motion, sources, start, end)
    grid = np.arange(0.5, rec.frame_t[-1] - 0.5, 0.1)
    tracks, accepted, degraded = ensemble(a.recording, rec, gyro, a.step, 1.0, grid)
    mean = tracks.mean(axis=0)
    off = np.linalg.norm(tracks[:, :, :2] - mean[None, :, :2], axis=2)
    spread = np.sqrt((off ** 2).sum(axis=0) / (a.step - 1))
    ends = {}
    for fx in main_fit["ci68"]:
        tr, _, _ = ensemble(a.recording, rec, gyro, a.step, fx / used, grid)
        ends[str(fx)] = track_numbers(tr.mean(axis=0))
    result = dict(scope="OFFLINE estimate, no reference trajectory exists", recording=str(a.recording),
                  eis_sigma_s=a.eis_sigma, fx_used_px=used, fx_from_accelerometer=fits,
                  height_vs_video=dict(rms_ln_ratio=rms, windows=windows),
                  vio=dict(subsets=a.step, frame_interval_s=round(a.step / 29.97, 3),
                           accepted_share=[round(v, 3) for v in accepted], degraded_share=[round(v, 3) for v in degraded]),
                  track=track_numbers(mean), track_for_fx68=ends,
                  repeatability_m=dict(at_end=round(float(spread[-1]), 2), median=round(float(np.median(spread)), 2),
                                       max=round(float(spread.max()), 2)))
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "estimate.json").write_text(json.dumps(result, indent=2) + "\n")
    with open(a.out / "track.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["video_t_s", "north_m", "east_m", "height_m", "spread_m"])
        for ti, p, s in zip(grid, mean, spread):
            w.writerow([f"{ti:.1f}", f"{p[0]:.3f}", f"{p[1]:.3f}", f"{-p[2]:.3f}", f"{s:.3f}"])
    print(json.dumps({k: v for k, v in result.items() if k != "height_vs_video"}, indent=2))
    print("height, RMS of ln ratio against the video:", rms)
    return result


if __name__ == "__main__":
    main()
