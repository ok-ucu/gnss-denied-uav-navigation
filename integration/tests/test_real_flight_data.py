"""Real-flight tools (Phase 2) and flight diagnostics: offline, no simulator."""
import importlib.util
import json
import math
from pathlib import Path
import tempfile
import unittest

import analyze_vio_gaps as gaps
import flight_host_monitor as mon
import gpx_route
import real_flight as rf

HAS_NUMPY = importlib.util.find_spec('numpy') is not None
ROOT = Path(rf.__file__).resolve().parent
DATA = ROOT.parent / 'recordings/real_flight_20261212'


@unittest.skipUnless(HAS_NUMPY, 'numpy not installed')
class SyncTests(unittest.TestCase):
    def signals(self, offset, sign):
        imu = [(t / 25, 0, 0, math.sin(.7 * t / 25) + .5 * math.sin(2.3 * t / 25 + 1)) for t in range(0, 25 * 120)]
        video = [(t / 30, sign * (math.sin(.7 * (t / 30 + offset)) + .5 * math.sin(2.3 * (t / 30 + offset) + 1)))
                 for t in range(0, 30 * 70)]
        return video, imu

    def test_recovers_a_known_offset_and_sign(self):
        for offset, sign in ((17.22, -1), (3.5, 1)):
            with self.subTest(offset=offset):
                video, imu = self.signals(offset, sign)
                got = rf.sync_offset(video, imu, 0, 40)
                self.assertAlmostEqual(got['offset_s'], offset, delta=.02)
                self.assertEqual(got['sign'], sign)
                self.assertGreater(abs(got['corr']), .99)

    def test_too_few_samples_is_refused(self):
        with self.assertRaises(ValueError):
            rf.sync_offset([(0, float('nan'))] * 100, [(0, 0, 0, 0), (1, 0, 0, 1)], 0, 1)

    def test_body_to_ned_is_a_rotation(self):
        R = rf.body_to_ned(0, 0, 90)
        self.assertAlmostEqual(R[0, 1], -1, places=9)   # facing east, body right points south
        self.assertAlmostEqual(R[1, 0], 1, places=9)    # body forward -> east at yaw 90
        R = rf.body_to_ned(5, -3, 211)
        self.assertTrue(abs((R @ R.T)[0, 0] - 1) < 1e-12 and abs((R @ R.T)[0, 1]) < 1e-12)


class TrackFileTests(unittest.TestCase):
    def test_gpx_round_trip_keeps_the_shape(self):
        track = [(i * .1, 2 * math.sin(i / 10), 3 * math.cos(i / 10) - 3, 4.0, 50) for i in range(100)]
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 't.gpx'
            rf.write_gpx(path, track, (49.82, 24.02), 'test')
            ne = gpx_route.to_local(gpx_route.read_gpx(path))
        for (_, n, e, _, _), (n2, e2) in zip(track, ne):
            self.assertAlmostEqual(n - track[0][1], n2, delta=.01)
            self.assertAlmostEqual(e - track[0][2], e2, delta=.01)

    def test_stats(self):
        s = rf.track_stats([(0, 0, 0, 1, 0), (.1, 3, 4, 2, 30), (.2, 3, 4, 2, 0)])
        self.assertEqual((s['path_m'], s['end_from_start_m'], s['accepted'], s['max_height_m']), (5.0, 5.0, 1, 2))

    def test_interpolation_wraps_yaw(self):
        self.assertAlmostEqual(rf._interp_angle_deg([0, 1], [350, 10], .5) % 360, 0, places=9)
        self.assertEqual(rf._interp([0, 1], [0, 10], 2), 10)


@unittest.skipUnless((DATA / 'flight.BIN').exists(), 'real-flight data not in this checkout')
class RecordedDataTests(unittest.TestCase):
    def test_files_match_their_checksums(self):
        import hashlib
        for line in (DATA / 'SHA256SUMS').read_text().splitlines():
            digest, name = line.split(None, 1)
            self.assertEqual(hashlib.sha256((DATA / name.strip()).read_bytes()).hexdigest(), digest, name)

    def test_bin_has_the_series_the_tools_need(self):
        log = rf.load_bin(DATA / 'flight.BIN')
        self.assertGreater(len(log['imu']), 1000)
        self.assertTrue(log['att'] and log['ctun'])
        on, off = log['motors_on_s']
        self.assertAlmostEqual(on, 21.1, delta=.5)
        self.assertAlmostEqual(off, 94.0, delta=.5)

    def test_flown_track_gives_the_documented_route(self):
        wps, report = gpx_route.waypoints(gpx_route.read_gpx(DATA / 'track_flown_f1real.gpx'))
        self.assertEqual((len(wps), report['fixes']), (11, 733))


class GapTests(unittest.TestCase):
    def rows(self):
        rows = [dict(t=round(1 + i / 10, 1), published=False, skip_reason='readiness hysteresis') for i in range(3)]
        rows += [dict(t=round(1.3 + i / 10, 1), published=True, processing_s=.08) for i in range(5)]
        rows += [dict(t=1.8, published=False, skip_reason='stale at publication', processing_s=.134,
                      gt_ned=[1.0, -4.5, -5.1]),
                 dict(t=1.9, published=False, skip_reason='skipped: predicted to exceed publication age (consumer behind)'),
                 dict(t=2.0, published=False, skip_reason='readiness hysteresis 1/3'),
                 dict(t=2.1, published=True, processing_s=.09),
                 dict(t=2.2, published=False, skip_reason='inliers')]
        return rows

    def test_runs_after_first_publication_and_longest_airborne(self):
        s = gaps.gaps(self.rows())
        self.assertEqual(s['first_published_t'], 1.3)
        self.assertEqual([r['frames'] for r in s['runs']], [3, 1])
        self.assertEqual(s['longest']['t_start'], 1.8)
        self.assertEqual(s['longest']['gt_ned'], [1.0, -4.5, -5.1])
        self.assertTrue(s['runs'][-1]['until_end'])
        self.assertEqual((s['consumer_behind'], s['stale']), (1, 1))

    def test_reads_a_run_directory(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'evidence/flight-source'
            path.mkdir(parents=True)
            (path / 'stream.jsonl').write_text(''.join(json.dumps(r) + '\n' for r in self.rows()))
            self.assertEqual(len(gaps.load(tmp)), 13)
            self.assertEqual(gaps.main([tmp, '--json']), 0)

    def test_no_publication_at_all(self):
        self.assertIsNone(gaps.gaps([dict(t=1, published=False)])['first_published_t'])


class HostMonitorTests(unittest.TestCase):
    def test_parsers(self):
        self.assertEqual(mon.parse_cpu_mhz('cpu MHz\t\t: 800.0\ncpu MHz\t\t: 4000.0\nmodel name: x\n'), (2400, 800))
        self.assertEqual(mon.parse_cpu_mhz(''), (None, None))
        self.assertEqual(mon.parse_cpu_stat('usage_usec 10\nuser_usec 7\nnr_periods 5\nnr_throttled 2\nthrottled_usec 900\n'),
                         dict(usage_usec=10, nr_periods=5, nr_throttled=2, throttled_usec=900))

    def test_observer_only_reads(self):
        source = Path(mon.__file__).read_text()
        for verb in ("'stop'", "'kill'", "'rm'", "'update'", "'exec'", 'write_text'):
            self.assertNotIn(verb, source)
        self.assertIn("open('x')", source)


if __name__ == '__main__':
    unittest.main()
