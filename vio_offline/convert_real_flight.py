#!/usr/bin/env python3
"""Convert a real flight (ArduPilot DataFlash .BIN + downward phone video) into the team's recording format.

    python3 vio_offline/convert_real_flight.py --bin recordings/real_flight_20261212/flight.BIN \
        --video recordings/real_flight_20261212/video.mp4 --offset 17.239 --fx 1050 --out OUT

OFFLINE ONLY. Then: python3 vio_offline/pipeline.py OUT --out RESULTS --no-baseline

Nothing is resampled or invented: each row is one logged message or one video frame.
Time: the flight controller's log clock (TimeUS) in ns; a frame at video time t gets t + --offset
(integration/real_flight.py estimates the offset from image rotation vs GyrZ).

Output (see dataset/README.md for the format):
    mav0/cam0      gray frames, every --step-th, stamped with the container time (dropped frames stay gaps)
    mav0/imu0      IMU messages of instance 0 as logged (FRD). 25 Hz in the 20261212 log: enough for our VIO
                   (it predicts for steps < 0.2 s), NOT enough for OpenVINS (>= 100 Hz).
    attitude.csv   ATT (the autopilot's attitude), radians; rates are empty
    local_position.csv   only z and vz carry information (the VIO reads no others); x, y, vx, vy are nan
                   --height baro: CTUN.BAlt above its value at motor start, vz = its smoothed slope
                   --height ekf:  XKF1 PD/VD, what LOCAL_POSITION_NED would give the live VIO
    camera_params.json   ASSUMED pinhole: fx given by hand, centre = image centre, no distortion, nadir mount
    meta.json      provenance, hashes, counts, assumptions
No ground truth is written: the log has no GPS. The ISBH/ISBD batch sampler (2 kHz) is not used: its 0.5 s
batches alternate between gyro/accel and two IMUs, so each sensor is covered only about 20 % of the time.
"""
import argparse
import csv
import hashlib
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "integration"))
from e1_gate import dataflash                             # noqa: E402

VZ_WINDOW_S = 1.0       # baro slope window


def read_log(path):
    """Sorted float arrays from the BIN, time in integer microseconds in column 0."""
    want = dict(IMU=("GyrX", "GyrY", "GyrZ", "AccX", "AccY", "AccZ"), ATT=("Roll", "Pitch", "Yaw"),
                CTUN=("BAlt", "ThO"), XKF1=("PD", "VD"))
    rows = {name: [] for name in want}
    for name, d in dataflash.read(Path(path).read_bytes()):
        if name in want and d.get("I", 0) == 0 and d.get("C", 0) == 0:
            rows[name].append((d["TimeUS"], *(d[k] for k in want[name])))
    missing = [n for n in ("IMU", "ATT", "CTUN") if not rows[n]]
    if missing:
        raise SystemExit(f"BIN lacks {', '.join(missing)} messages")
    return {n: np.array(sorted(r), dtype=float).reshape(len(r), len(want[n]) + 1) for n, r in rows.items()}


def smoothed_slope(t, x, window_s):
    """Least-squares slope of x over a centred window; exact for a straight line."""
    out = np.zeros(len(t))
    for i, ti in enumerate(t):
        near = np.abs(t - ti) <= window_s / 2
        if near.sum() >= 2:
            dt = t[near] - t[near].mean()
            out[i] = float(dt @ (x[near] - x[near].mean()) / (dt @ dt))
    return out


def vertical(log, source):
    """(t_us, z_down, vz_down) above the take-off point."""
    ctun = log["CTUN"]
    running = np.nonzero(ctun[:, 2] > 0.05)[0]
    start_us = ctun[running[0], 0] if len(running) else ctun[0, 0]
    if source == "ekf":
        x = log["XKF1"]
        if not len(x):
            raise SystemExit("--height ekf: the BIN has no XKF1 messages")
        return x[:, 0], x[:, 1] - np.interp(start_us, x[:, 0], x[:, 1]), x[:, 2]
    z = -(ctun[:, 1] - np.interp(start_us, ctun[:, 0], ctun[:, 1]))
    return ctun[:, 0], z, smoothed_slope(ctun[:, 0] / 1e6, z, VZ_WINDOW_S)


def write_csv(path, header, t_us, columns):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        for t, row in zip(t_us, columns):
            w.writerow([int(t) * 1000, *(f"{v:.9g}" for v in row)])


def write_frames(video, out, offset_s, scale, step):
    """Returns (written, (width, height) of the output, longest gap in s)."""
    cap = cv2.VideoCapture(str(video))
    if not cap.isOpened():
        raise SystemExit(f"cannot open {video}")
    data = out / "mav0" / "cam0" / "data"
    data.mkdir(parents=True)
    stamps, size, i = [], None, 0
    with open(out / "mav0" / "cam0" / "data.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["#timestamp [ns]", "filename"])
        while cap.grab():
            t_ms = cap.get(cv2.CAP_PROP_POS_MSEC)
            if i % step == 0:
                ok, frame = cap.retrieve()
                if not ok:
                    raise SystemExit(f"frame {i} cannot be decoded")
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                if scale != 1.0:
                    gray = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
                t_ns = int(round((t_ms / 1000.0 + offset_s) * 1e9))
                if stamps and t_ns <= stamps[-1]:
                    raise SystemExit(f"video time does not increase at frame {i}")
                cv2.imwrite(str(data / f"{t_ns}.png"), gray, [cv2.IMWRITE_PNG_COMPRESSION, 3])
                w.writerow([t_ns, f"{t_ns}.png"])
                stamps.append(t_ns)
                size = (gray.shape[1], gray.shape[0])
            i += 1
    cap.release()
    if len(stamps) < 2:
        raise SystemExit("fewer than 2 frames in the video")
    return len(stamps), size, float(np.diff(stamps).max()) * 1e-9


def convert(args):
    out = args.out
    if out.exists():
        raise SystemExit(f"{out} already exists")
    log = read_log(args.bin)
    z_t, z, vz = vertical(log, args.height)
    out.mkdir(parents=True)
    write_csv(out / "mav0" / "imu0" / "data.csv",
              ["#timestamp [ns]", "gx [rad/s]", "gy", "gz", "ax [m/s^2]", "ay", "az"], log["IMU"][:, 0], log["IMU"][:, 1:])
    write_csv(out / "attitude.csv", ["t_ns", "roll [rad]", "pitch", "yaw"], log["ATT"][:, 0], np.radians(log["ATT"][:, 1:]))
    nan = np.full(len(z), math.nan)
    write_csv(out / "local_position.csv", ["t_ns", "x", "y", "z [m, down]", "vx", "vy", "vz [m/s, down]"],
              z_t, np.column_stack([nan, nan, z, nan, nan, vz]))
    frames, (width, height), gap = write_frames(args.video, out, args.offset, args.scale, args.step)
    (out / "camera_params.json").write_text(json.dumps(dict(
        camera_model="pinhole", distortion_model="radtan", fx=args.fx * args.scale, fy=args.fx * args.scale,
        cx=width / 2, cy=height / 2, dist=[0.0] * 4, width=width, height=height, timeshift_cam_imu_s=0.0,
        note="ASSUMED, not a calibration: fx chosen by hand, nadir mount of vio_frontend.py"), indent=2) + "\n")
    imu_dt = np.diff(log["IMU"][:, 0]) / 1e6
    meta = dict(format="euroc-like, see dataset/README.md", source="ArduPilot DataFlash + phone video",
                bin=str(args.bin), bin_sha256=hashlib.sha256(args.bin.read_bytes()).hexdigest(),
                video=str(args.video), video_sha256=hashlib.sha256(args.video.read_bytes()).hexdigest(),
                clock="flight controller TimeUS, ns", video_offset_s=args.offset, height_source=args.height,
                imu_rows=len(log["IMU"]), imu_rate_hz=round(1 / float(np.median(imu_dt)), 2),
                imu_max_gap_s=round(float(imu_dt.max()), 4), attitude_rows=len(log["ATT"]),
                frames_written=frames, frame_step=args.step, frame_max_gap_s=round(gap, 4), image_scale=args.scale,
                frame_shape=[height, width], ground_truth=None,
                assumptions=["fx not calibrated", "no distortion", "camera mounted as vio_frontend.py expects",
                             "height above ground = height above take-off (flat ground)"])
    (out / "meta.json").write_text(json.dumps(meta, indent=2) + "\n")
    return meta


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bin", type=Path, required=True)
    ap.add_argument("--video", type=Path, required=True)
    ap.add_argument("--offset", type=float, required=True, help="log time = video time + offset, s")
    ap.add_argument("--fx", type=float, required=True, help="ASSUMED focal length, px of the full-resolution video")
    ap.add_argument("--scale", type=float, default=0.5, help="frame downscale factor")
    ap.add_argument("--step", type=int, default=3, help="keep every N-th frame (3 = 10 Hz, as in the live VIO)")
    ap.add_argument("--height", choices=["baro", "ekf"], default="baro")
    ap.add_argument("--out", type=Path, required=True, help="NEW recording folder")
    print(json.dumps(convert(ap.parse_args(argv)), indent=2))


if __name__ == "__main__":
    main()
