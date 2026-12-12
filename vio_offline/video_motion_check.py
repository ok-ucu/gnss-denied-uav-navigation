#!/usr/bin/env python3
"""Is the video fit for VIO? Electronic stabilisation and camera shake, from the flight itself.

    python3 vio_offline/video_motion_check.py RECORDING --out OUT

Use a recording with every video frame (convert_real_flight.py --step 1). Two questions:

  1. STABILISATION. Image rotation about the optical axis must equal GyrZ at every frequency; this needs
     neither the focal length nor the camera heading. A stabilised video follows only the slow part.
     The script smooths the gyro (Gaussian, sigma s) and reports the sigma that fits the video best.
     sigma near 0 and slope near 1 = no stabilisation. The frontend subtracts the FULL gyro rate,
     so on a stabilised video it adds an error instead of removing one.
  2. SHAKE. Image motion in --band Hz at the centre, in rad/s, against the gyro on the same axis. Much more
     than the gyro = the camera shakes in a way the IMU does not see: motor vibration aliased by the frame rate
     (85-90 Hz at 30 fps looks like 0-5 Hz; a soft-mounted IMU filters it out), a loose mount, or video processing.

Reads only; writes OUT/video_motion.json. It does not tell these causes apart; compare with ESC.RPM / 60 in the log.
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

import recording as rec_io
from calib_check import GyroIntegral

SIGMAS = (0.0, 0.05, 0.1, 0.15, 0.2, 0.25, 0.3, 0.35, 0.4, 0.5, 0.6, 0.8)


def image_motion(rec):
    """Rows (t_prev, t, flow_x, flow_y [px/s at the centre], rotation [rad/s]); no gyro involved."""
    lk = dict(winSize=(21, 21), maxLevel=4)
    prev, prev_t, rows = None, None, []
    for t, path in zip(rec.frame_t, rec.frame_files):
        gray = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        p0 = cv2.goodFeaturesToTrack(prev, 300, 0.01, 8) if prev is not None else None
        if p0 is not None and len(p0) >= 20:
            p1, s1, _ = cv2.calcOpticalFlowPyrLK(prev, gray, p0, None, **lk)
            back, s2, _ = cv2.calcOpticalFlowPyrLK(gray, prev, p1, None, **lk)
            ok = (s1.ravel() == 1) & (s2.ravel() == 1) & (np.linalg.norm(p0 - back, axis=2).ravel() < 1.0)
            if ok.sum() >= 20:
                M, _ = cv2.estimateAffinePartial2D(p0[ok], p1[ok], ransacReprojThreshold=1.5)
                if M is not None:
                    c, dt = np.array([gray.shape[1] / 2, gray.shape[0] / 2]), t - prev_t
                    rows.append((prev_t, t, *((M[:, :2] @ c + M[:, 2] - c) / dt), np.arctan2(M[1, 0], M[0, 0]) / dt))
        prev, prev_t = gray, t
    return np.array(rows).reshape(-1, 5)


def smooth(t, x, sigma):
    if sigma <= 0:
        return x
    w = np.exp(-0.5 * ((t[:, None] - t[None]) / sigma) ** 2)
    return (w / w.sum(axis=1, keepdims=True)) @ x


def stabilisation(motion, imu_t, gyro):
    """A nadir image turns against the body, so -rotation is compared with GyrZ."""
    t0, t1, rot = motion[:, 0], motion[:, 1], -motion[:, 4]
    table = []
    for s in SIGMAS:
        g = GyroIntegral(imu_t, smooth(imu_t, gyro, s)).mean_rate(t0, t1)[:, 2]
        table.append(dict(sigma_s=s, slope=round(float(rot @ g / (g @ g)), 3),
                          corr=round(float(np.corrcoef(rot, g)[0, 1]), 3),
                          rms_error_rad_s=round(float(np.sqrt(np.mean((rot - g) ** 2))), 4)))
    best = min(table, key=lambda r: r["rms_error_rad_s"])
    return dict(best=best, unsmoothed=table[0], stabilised=best["sigma_s"] >= 0.1, table=table)


def band_rms(t, x, lo, hi, fs=30.0):
    """(RMS in the band, frequency of the strongest line in it)."""
    grid = np.arange(t[0], t[-1], 1 / fs)
    y = np.interp(grid, t, x)
    spec, freq = np.fft.rfft(y - y.mean()), np.fft.rfftfreq(len(y), 1 / fs)
    inside = (freq >= lo) & (freq < hi)
    power = np.convolve(np.abs(spec) ** 2 * inside, np.ones(9), "same")
    return float(np.fft.irfft(np.where(inside, spec, 0), len(y)).std()), float(freq[np.argmax(power)])


def shake(motion, imu_t, gyro_cam, fx, lo, hi):
    mid, out = motion[:, :2].mean(axis=1), {}
    inside = (imu_t >= mid[0]) & (imu_t <= mid[-1])
    for k, axis in enumerate("xy"):
        rms, peak = band_rms(mid, motion[:, 2 + k] / fx, lo, hi)
        body, _ = band_rms(imu_t[inside], gyro_cam[inside, k], lo, hi)
        out[axis] = dict(image_rms_rad_s=round(rms, 4), gyro_rms_rad_s=round(body, 4),
                         ratio=round(rms / body, 2) if body > 0 else None, peak_hz=round(peak, 2))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recording")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--camera-params", default=None)
    ap.add_argument("--band", default="2,5", help="shake band LO,HI in Hz")
    a = ap.parse_args(argv)
    rec = rec_io.load(a.recording, a.camera_params)
    motion = image_motion(rec)
    if len(motion) < 100:
        raise SystemExit("fewer than 100 usable frame pairs")
    lo, hi = (float(v) for v in a.band.split(","))
    gyro = rec.gyro @ rec.calib.R_viobody_imu.T
    result = dict(recording=str(rec.root), frame_pairs=len(motion), stabilisation=stabilisation(motion, rec.imu_t, gyro),
                  shake_band_hz=[lo, hi], shake=shake(motion, rec.imu_t, gyro, rec.calib.fx, lo, hi))
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "video_motion.json").write_text(json.dumps(result, indent=2) + "\n")
    s = result["stabilisation"]
    print(f"STABILISED VIDEO: {'YES' if s['stabilised'] else 'no'}; image follows the gyro smoothed with sigma "
          f"{s['best']['sigma_s']} s (slope {s['best']['slope']}); unsmoothed slope {s['unsmoothed']['slope']}")
    for axis, r in result["shake"].items():
        print(f"SHAKE {lo}-{hi} Hz, image {axis}: {r['image_rms_rad_s']} rad/s vs gyro {r['gyro_rms_rad_s']} "
              f"(x{r['ratio']}), peak {r['peak_hz']} Hz")
    return result


if __name__ == "__main__":
    main()
