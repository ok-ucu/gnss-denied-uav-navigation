"""Real-flight consistency checks on synthetic signals: offline, no simulator."""
import importlib.util
import math
from pathlib import Path
import unittest

import real_flight_consistency as rc

HAS_NUMPY = importlib.util.find_spec('numpy') is not None
PARM = Path(rc.__file__).resolve().parent / 'phase2_imu_logging.parm'


class YawTests(unittest.TestCase):
    def test_matching_rotation_has_no_error_and_drift_is_reported(self):
        fps, sign = 30., -1
        att = [(t / 10, 0, 0, (20 * math.sin(t / 50)) % 360) for t in range(0, 1000)]
        motion = []
        for i in range(1, 30 * 90):
            t0, t1 = (i - 1) / fps, i / fps
            d = math.radians(20 * (math.sin(t1 / 5) - math.sin(t0 / 5)))   # video = -body yaw
            motion.append(((i - .5) / fps, sign * d, 0., 50))
        rows, s = rc.yaw_consistency(motion, sign, 0., att, (1., 80.))
        self.assertLess(s['rms_deg'], .5)
        drifted = [(t, d + math.radians(.01), ls, n) for t, d, ls, n in motion]
        _, s = rc.yaw_consistency(drifted, sign, 0., att, (1., 80.))
        self.assertGreater(abs(s['drift_deg_per_min']), 10)

    def test_too_short_window_is_refused(self):
        with self.assertRaises(ValueError):
            rc.yaw_consistency([(0., 0., 0., 50)], -1, 0., [(0, 0, 0, 0), (1, 0, 0, 0)], (0., 1.))


class ClimbTests(unittest.TestCase):
    def test_expansion_times_height_recovers_the_climb_rate(self):
        fps = 30.
        def h(t):
            return 2 + math.sin(t / 3)
        ctun = [(t / 10, 0, h(t / 10), .3) for t in range(0, 600)]
        motion = [((i - .5) / fps, 0., math.log(h((i - 1) / fps) / h(i / fps)), 50) for i in range(1, int(55 * fps))]
        rows, s = rc.climb_consistency(motion, fps, 0., ctun, 0., (2., 50.))
        self.assertGreater(s['corr'], .99)
        self.assertLess(s['rms_m_s'], .02)

    def test_low_flight_is_refused(self):
        ctun = [(t / 10, 0, .3, .3) for t in range(0, 600)]
        motion = [(i / 30, 0., 0., 50) for i in range(1, 1500)]
        with self.assertRaises(ValueError):
            rc.climb_consistency(motion, 30., 0., ctun, 0., (2., 50.), min_height=1.)


@unittest.skipUnless(HAS_NUMPY, 'numpy not installed')
class AccelTests(unittest.TestCase):
    def test_gain_and_mount_rotation_are_recovered(self):
        k_true, mount = .5, math.radians(30)
        def pos(t):    # metres, true NED
            return math.sin(t / 1.2) * 2, math.cos(t / .9) * 1.5
        def acc(t):
            return -math.sin(t / 1.2) * 2 / 1.44, -math.cos(t / .9) * 1.5 / .81
        track = []
        for i in range(0, 600):     # video track at 10 Hz: scaled by 1/k and rotated by -mount
            t = i / 10
            n, e = pos(t)
            c, s = math.cos(-mount), math.sin(-mount)
            track.append((t, (c * n - s * e) / k_true, (s * n + c * e) / k_true, 3., 50))
        acc_rows = [(t / 25, *acc(t / 25), -9.8) for t in range(0, 1500)]
        att = [(t / 10, 0., 0., 0.) for t in range(0, 600)]
        _, s = rc.accel_consistency(track, 0., acc_rows, att, (5., 55.), 1000., smooth_s=.3, highpass_s=6.)
        self.assertGreater(s['corr'], .95)
        self.assertAlmostEqual(s['gain_imu_over_video'], k_true, delta=.05)
        self.assertAlmostEqual(s['mount_yaw_deg'], 30, delta=3)
        self.assertFalse(s['mirrored'])
        self.assertAlmostEqual(s['fx_estimate_px'], 2000, delta=200)


class LoggingParametersTests(unittest.TestCase):
    def test_parameter_file_enables_fast_imu_and_attitude(self):
        values = {}
        for line in PARM.read_text().splitlines():
            line = line.split('#', 1)[0].strip()
            if line:
                name, value = line.split()
                values[name] = float(value)
        bitmask = int(values['LOG_BITMASK'])
        self.assertTrue(bitmask & 1 << 18, 'IMU_FAST')
        self.assertTrue(bitmask & 1 << 0, 'ATTITUDE_FAST')
        self.assertTrue(bitmask & 1 << 2, 'GPS')
        self.assertEqual(bitmask & 176126, 176126, 'keeps every bit of the 2026-12-12 flight')
        self.assertEqual(values['INS_LOG_BAT_MASK'], 0)
        self.assertEqual(values['LOG_DISARMED'], 0)


if __name__ == '__main__':
    unittest.main()
