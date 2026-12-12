#!/usr/bin/env python3
"""Check a VIO track against DIRECT matches between distant frames (no GPS needed).

    python3 vio_offline/direct_match_check.py REC30 --track OUT/track.csv --out OUT

Two frames that show the same ground give the displacement and the turn between them in one step (SIFT + similarity
fit), without frame-to-frame tracking, integration or gyro. The VIO must agree. Pairs are 1-10 s apart, so this
measures SHORT-RANGE drift, including turns on the spot.

Shared with the VIO, therefore NOT checked: fx, height (a common scale error cancels) and the absolute heading.
Writes OUT/direct_match.json and OUT/direct_match.csv.
"""
import argparse
import csv
import json
from pathlib import Path

import cv2
import numpy as np

import recording as rec_io
from rotations import euler_to_R
from video_motion_check import smooth

GAPS_S = (1, 1.5, 2, 3, 4, 5, 6, 8, 10)
MIN_INLIERS = 20
MAX_TURN_DIFF_DEG = 25.0


def match(a, b, centre):
    """(inliers, turn of the camera [deg, + clockwise from above], centre of b seen in a [px from a's centre]) or None."""
    (ka, da), (kb, db) = a, b
    if da is None or db is None or len(da) < 2 or len(db) < 2:
        return None
    pairs = [p for p in cv2.BFMatcher().knnMatch(da, db, k=2) if len(p) == 2]
    good = [m for m, n in pairs if m.distance < 0.75 * n.distance]
    if len(good) < MIN_INLIERS:
        return None
    M, inl = cv2.estimateAffinePartial2D(np.float32([ka[m.queryIdx].pt for m in good]), np.float32([kb[m.trainIdx].pt for m in good]),
                                         ransacReprojThreshold=4.0, maxIters=20000, confidence=0.999)
    if M is None or inl.sum() < MIN_INLIERS or not 0.5 < np.hypot(M[0, 0], M[1, 0]) < 2.0:
        return None
    return int(inl.sum()), -float(np.degrees(np.arctan2(M[1, 0], M[0, 0]))), np.linalg.solve(M[:, :2], centre - M[:, 2]) - centre


def compare(rec, track, start, end, eis_sigma, every_s=0.5):
    """Rows: t0, t1, gap, inliers, direct north/east, VIO north/east, direct turn, attitude turn."""
    sift, clahe, cache = cv2.SIFT_create(3000, contrastThreshold=0.01), cv2.createCLAHE(3, (8, 8)), {}
    centre = np.array([rec.calib.width / 2, rec.calib.height / 2])
    att = smooth(rec.att_t, np.column_stack([rec.att[:, 0], rec.att[:, 1], np.unwrap(rec.att[:, 2])]), eis_sigma)
    t_tr = track["video_t_s"]
    height = lambda t: np.interp(t, t_tr, track["height_m"])
    angles = lambda t: [np.interp(t, rec.att_t, att[:, k]) for k in range(3)]

    def features(t):
        i = int(np.argmin(np.abs(rec.frame_t - t)))
        near = {j: cv2.imread(str(rec.frame_files[j]), cv2.IMREAD_GRAYSCALE) for j in range(max(0, i - 3), min(len(rec.frame_t), i + 4))}
        j = max(near, key=lambda k: cv2.Laplacian(near[k], cv2.CV_64F).var())          # the sharpest neighbour
        if j not in cache:
            cache[j] = sift.detectAndCompute(clahe.apply(near[j]), None)
        return rec.frame_t[j], cache[j]

    def seen(t):
        """Ground point in the image centre: position plus the shift caused by tilt."""
        axis = euler_to_R(*angles(t))[:, 2]
        return np.array([np.interp(t, t_tr, track["north_m"]), np.interp(t, t_tr, track["east_m"])]) + height(t) * axis[:2] / axis[2]

    rows, tried = [], 0
    for a in np.arange(start, end, every_s):
        for gap in GAPS_S:
            if a + gap > end:
                continue
            tried += 1
            (ta, fa), (tb, fb) = features(a), features(a + gap)
            m = match(fa, fb, centre)
            if m is None:
                continue
            yaw = angles(ta)[2]
            fwd, right = -m[2][1] / rec.calib.fx * height(ta), m[2][0] / rec.calib.fx * height(ta)
            direct = (fwd * np.cos(yaw) - right * np.sin(yaw), fwd * np.sin(yaw) + right * np.cos(yaw))
            rows.append((ta, tb, gap, m[0], *direct, *(seen(tb) - seen(ta)), m[1], np.degrees(angles(tb)[2] - yaw)))
    return np.array(rows).reshape(-1, 10), tried


def statistics(rows):
    err, dist = np.linalg.norm(rows[:, 4:6] - rows[:, 6:8], axis=1), np.linalg.norm(rows[:, 4:6], axis=1)
    return dict(pairs=len(rows), distance_median_m=round(float(np.median(dist)), 2), error_median_m=round(float(np.median(err)), 2),
                error_p90_m=round(float(np.percentile(err, 90)), 2))


def summarise(rows, tried):
    diff = np.abs((rows[:, 8] - rows[:, 9] + 180) % 360 - 180)
    ok, turn = diff < MAX_TURN_DIFF_DEG, np.abs(rows[:, 9])
    groups = {f"gap {g:g} s": ok & (rows[:, 2] == g) for g in GAPS_S}
    groups.update({"turn > 20 deg": ok & (turn > 20), "turn < 8 deg": ok & (turn < 8)})
    return dict(pairs_tried=tried, pairs_matched=len(rows), turn_inconsistent=int((~ok).sum()),
                groups={k: statistics(rows[m]) for k, m in groups.items() if m.any()})


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recording", type=Path)
    ap.add_argument("--track", type=Path, required=True, help="track.csv of real_flight_estimate.py")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--airborne", default="6,72.9", help="video seconds")
    ap.add_argument("--eis-sigma", type=float, default=0.3)
    a = ap.parse_args(argv)
    start, end = (float(v) for v in a.airborne.split(","))
    track = np.genfromtxt(a.track, delimiter=",", names=True)
    rows, tried = compare(rec_io.load(a.recording), track, start, end, a.eis_sigma)
    if not len(rows):
        raise SystemExit("no frame pair matched")
    result = summarise(rows, tried)
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "direct_match.json").write_text(json.dumps(result, indent=2) + "\n")
    with open(a.out / "direct_match.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t0_s", "t1_s", "gap_s", "inliers", "direct_n", "direct_e", "vio_n", "vio_e", "direct_turn_deg", "attitude_turn_deg"])
        w.writerows([[f"{v:.3f}" for v in r] for r in rows])
    print(json.dumps(result, indent=2))
    return result


if __name__ == "__main__":
    main()
