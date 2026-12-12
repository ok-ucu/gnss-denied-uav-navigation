"""convert_real_flight.py and video_motion_check.py on synthetic data (no flight files needed)."""
import json
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import convert_real_flight as conv       # noqa: E402
import direct_match_check as dmc         # noqa: E402
import real_flight_estimate as est       # noqa: E402
import recording as rec_io               # noqa: E402
import video_motion_check as vmc         # noqa: E402


def fake_log():
    us = np.arange(10_000_000, 14_000_000, 100_000, dtype=float)
    n = len(us)
    height = np.where(us < 11e6, 0.0, (us - 11e6) / 1e6)          # climbs 1 m/s from t = 11 s
    return dict(IMU=np.column_stack([us, np.full((n, 3), 0.1), np.zeros((n, 2)), np.full(n, -9.81)]),
                ATT=np.column_stack([us, np.full(n, 90.0), np.zeros(n), np.full(n, 180.0)]),
                CTUN=np.column_stack([us, height + 5.0, np.where(us < 11e6, 0.0, 0.3)]),
                XKF1=np.column_stack([us, np.full(n, -2.0), np.zeros(n)]))


class Convert(unittest.TestCase):
    def test_baro_height_is_zero_at_motor_start_and_down_positive(self):
        t, z, vz = conv.vertical(fake_log(), "baro")
        at = lambda s: int(np.argmin(abs(t / 1e6 - s)))
        self.assertAlmostEqual(z[at(11)], 0.0)
        self.assertAlmostEqual(z[at(13)], -2.0)
        self.assertAlmostEqual(vz[at(13)], -1.0)

    def test_round_trip_through_the_loader(self):
        with tempfile.TemporaryDirectory() as d:
            video = Path(d) / "v.avi"
            w = cv2.VideoWriter(str(video), cv2.VideoWriter_fourcc(*"MJPG"), 10.0, (64, 96))
            for _ in range(12):
                w.write(np.full((96, 64, 3), 120, np.uint8))
            w.release()
            fake_bin = Path(d) / "f.BIN"
            fake_bin.write_bytes(b"x")
            args = SimpleNamespace(bin=fake_bin, video=video, offset=10.5, fx=100.0, scale=0.5, step=2, height="baro",
                                   out=Path(d) / "rec")
            with patch.object(conv, "read_log", return_value=fake_log()):
                meta = conv.convert(args)
                self.assertRaises(SystemExit, conv.convert, args)      # never overwrites a recording
            rec = rec_io.load(args.out)
            self.assertEqual((meta["frames_written"], rec.calib.width, rec.calib.height), (6, 32, 48))
            self.assertEqual(rec.calib.fx, 50.0)
            self.assertEqual(rec.t0_ns, 10_500_000_000)                # frame time = video time + offset
            self.assertAlmostEqual(rec.imu_t[0], -0.5)
            self.assertAlmostEqual(rec.att[0, 0], np.pi / 2)           # degrees -> radians
            self.assertIsNone(rec.gt)
            self.assertIsNone(json.loads((args.out / "meta.json").read_text())["ground_truth"])


class VideoMotion(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(1)
        self.imu_t = np.arange(0, 60, 0.04)
        noise = vmc.smooth(self.imu_t, rng.normal(size=(len(self.imu_t), 3)), 0.06)
        self.gyro = 0.3 * noise / noise.std()
        self.edges = np.arange(1, 59, 1 / 30)

    def motion(self, sigma):
        t0, t1 = self.edges[:-1], self.edges[1:]
        seen = vmc.GyroIntegral(self.imu_t, vmc.smooth(self.imu_t, self.gyro, sigma)).mean_rate(t0, t1)
        return np.column_stack([t0, t1, np.zeros((len(t0), 2)), -seen[:, 2]])

    def test_raw_video_is_not_flagged(self):
        r = vmc.stabilisation(self.motion(0.0), self.imu_t, self.gyro)
        self.assertFalse(r["stabilised"])
        self.assertAlmostEqual(r["unsmoothed"]["slope"], 1.0, places=2)

    def test_stabilised_video_is_flagged_with_its_smoothing(self):
        r = vmc.stabilisation(self.motion(0.3), self.imu_t, self.gyro)
        self.assertTrue(r["stabilised"])
        self.assertEqual(r["best"]["sigma_s"], 0.3)

    def test_shake_frequency_and_axis(self):
        m = self.motion(0.0)
        m[:, 3] = 100.0 * 0.2 * np.sin(2 * np.pi * 3.5 * m[:, :2].mean(axis=1))
        s = vmc.shake(m, self.imu_t, self.gyro * 0.01, 100.0, 2.0, 5.0)
        self.assertAlmostEqual(s["y"]["peak_hz"], 3.5, delta=0.15)
        self.assertGreater(s["y"]["ratio"], 5)
        self.assertLess(s["x"]["image_rms_rad_s"], 1e-6)


class Estimate(unittest.TestCase):
    def test_focal_length_is_recovered_despite_accelerometer_bias(self):
        rng = np.random.default_rng(2)
        t = np.arange(0, 64, 1 / est.FS)
        noise = rng.normal(size=len(t)) + 1j * rng.normal(size=len(t))
        acc = est.band(noise, 0.05, 2.0)
        vel = est.band(acc, 0.05, 2.0, integrate=True)
        rot = 0.3 * est.band(noise[::-1], 0.05, 2.0)
        fx, ci, corr = est.focal_length(t, acc + 0.5 - 0.2j, 500.0 * (vel + rot), rot, 0.2, 0.8)
        self.assertAlmostEqual(fx, 500.0, delta=1.0)
        self.assertLess(ci[0], 501.0)
        self.assertGreater(corr, 0.99)

    def test_height_check_prefers_the_true_height(self):
        edges = np.arange(0, 40, 1 / 30)
        true = lambda t: 2.0 + 0.05 * np.asarray(t)                       # climbing: the image shrinks
        zoom = -np.diff(np.log(true(edges))) * 30
        motion = np.column_stack([edges[:-1], edges[1:], np.zeros((len(zoom), 2)), zoom])
        rows, rms = est.height_check(motion, dict(good=true, bad=lambda t: 4.0 - 0.05 * t), 2.0, 38.0)
        self.assertEqual(len(rows), 3)
        self.assertGreater(rows[0]["video"], 0)
        self.assertLess(rms["good"], 0.01)
        self.assertGreater(rms["bad"], 0.2)


class DirectMatch(unittest.TestCase):
    def test_turn_and_shift_between_two_views_of_the_same_ground(self):
        rng = np.random.default_rng(4)
        ground = cv2.resize(rng.integers(0, 255, (150, 150), dtype=np.uint8), (900, 900), interpolation=cv2.INTER_CUBIC)

        def view(x, y, yaw_deg):              # a camera at (x, y) looking down, image up = heading
            M = cv2.getRotationMatrix2D((x, y), yaw_deg, 1.0)
            M[:, 2] += np.array([150, 200]) - (x, y)
            return cv2.SIFT_create(2000).detectAndCompute(cv2.warpAffine(ground, M, (300, 400)), None)

        centre = np.array([150.0, 200.0])
        n, turn, shift = dmc.match(view(450, 450, 0), view(480, 430, 60), centre)
        self.assertGreater(n, 50)
        self.assertAlmostEqual(turn, 60, delta=1)                # clockwise heading change
        np.testing.assert_allclose(shift, [30, -20], atol=1.5)   # right and forward
        self.assertIsNone(dmc.match(view(200, 250, 0), view(700, 650, 0), centre))


if __name__ == "__main__":
    unittest.main()
