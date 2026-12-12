"""Recorded-track flight (profile f1track, gpx_route.py). Synthetic fixtures ONLY; never opens an FCU."""
import math
from pathlib import Path
import tempfile
import unittest

import analyze_f1 as a
import gpx_route as g
import phase1_transport
import simulation_flight as f
from tests.test_flight_route import RouteFlightTests

WPS = [[0., 3.], [-3., 5.], [-1., 1.]]


def plan(**kw):
    p = dict(profile='f1track', scenario='nominal', gt_abort_m=2.0, vision_dropout=None,
             vio_loss_after_hover_s=None, route_wps_m=[list(w) for w in WPS])
    p.update(kw)
    return p


def gpx(points):
    body = ''.join('<trkpt lat="%.10f" lon="%.10f"><ele>300</ele></trkpt>' % p for p in points)
    return ('<?xml version="1.0"?><gpx version="1.1" xmlns="http://www.topografix.com/GPX/1/1">'
            '<trk><trkseg>%s</trkseg></trk></gpx>' % body)


class TrackPlanTests(unittest.TestCase):
    def test_valid_track(self):
        limits, dropout = f.scenario_parameters(plan())
        self.assertIsNone(dropout)
        self.assertEqual(f.route_points(plan()), [tuple(w) for w in WPS])
        self.assertEqual(limits['target_alt_m'], 5.0)
        self.assertLessEqual(limits['max_xy_m'], 20.0)
        self.assertEqual(f.route_points(dict(profile='f1route', scenario='nominal', route_ne_m=[8.0, 0.0])), [(8.0, 0.0)])
        self.assertIsNone(f.route_points(dict(profile='f1h5', scenario='nominal')))

    def test_invalid_tracks(self):
        for bad in (plan(route_wps_m=None), plan(route_wps_m=[]), plan(route_wps_m=[[11., 0.]]),
                    plan(route_wps_m=[[0., 3.], [0., 3.2]]), plan(route_wps_m=[[0.2, 0.]]),
                    plan(route_wps_m=[[1., float('nan')]]), plan(route_wps_m=[[1., 2., 3.]]),
                    plan(route_wps_m=[[0., 1.+i] for i in range(21)]), plan(route_ne_m=[8., 0.]),
                    plan(scenario='loss', vio_loss_after_hover_s=20.),
                    dict(profile='f1route', scenario='nominal', route_ne_m=[8., 0.], route_wps_m=[[1., 1.]])):
            with self.assertRaises(ValueError, msg=bad):
                f.scenario_parameters(bad)

    def test_polyline_distance(self):
        path = [(0., 0.)]+[tuple(w) for w in WPS]
        self.assertAlmostEqual(f.polyline_distance((0., 1.5), path), 0.)
        self.assertAlmostEqual(f.polyline_distance((1., 1.5), path), 1.)
        self.assertGreater(f.polyline_distance((4., 4.), path), 2.)


class TrackFlightTests(RouteFlightTests):
    """Runs every f1route test again (a one-point track is the old route) plus the waypoint ones."""

    def test_track_flies_every_waypoint_in_order(self):
        c, targets, commands, events = self.track_controller()
        t = self.hover_on(c, 0)
        for i, (n, e) in enumerate(WPS):
            self.assertEqual(targets[-1], (n, e, -5.0)); self.assertEqual(commands[-1][0], 178)
            self.ack_on(c, 178, t)
            x, y = (0., 0.) if i == 0 else WPS[i-1]
            for k in range(1, 11):  # straight to the waypoint, 0.5 m/s
                self.feed_on(c, t, x=x+(n-x)*k/10, y=y+(e-y)*k/10, vx=f.ROUTE_SPEED_MS); t += .1
            self.feed_on(c, t, x=n, y=e); t += .1
        self.assertEqual(len(targets), len(WPS))
        self.assertEqual(c.state, 'HOVER_B')
        self.assertEqual([ev['index'] for ev in events if ev.get('event') == 'route_waypoint'], [0, 1])
        while c.state == 'HOVER_B':
            self.feed_on(c, t, x=WPS[-1][0], y=WPS[-1][1]); t += .1
        self.assertEqual(c.state, 'LAND')

    def test_leaving_the_track_corridor_lands(self):
        c, targets, commands, events = self.track_controller()
        t = self.hover_on(c, 0)
        self.ack_on(c, 178, t)
        self.feed_on(c, t, x=3.0, y=1.5)  # 3 m north of the A -> P1 leg (P1 is east)
        self.assertEqual(c.failure, 'Route corridor envelope')

    def test_each_leg_has_its_own_timeout(self):
        c, targets, commands, events = self.track_controller()
        t = self.hover_on(c, 0)
        self.ack_on(c, 178, t)
        start = t
        while c.state == 'TRANSIT' and t < start+40:
            self.feed_on(c, t, x=0., y=1.); t += .1
        self.assertEqual(c.failure, 'Route transit timeout')

    # helpers on a separate controller so the inherited f1route fixtures stay untouched
    def track_controller(self):
        targets, commands, events = [], [], []
        limits = f.scenario_parameters(plan())[0]
        c = f.FlightController(self.w, 0, lambda cmd, args: commands.append((cmd, args)), lambda **r: events.append(r),
                               global_origin=self.origin, limits=limits, route=f.route_points(plan()),
                               send_target=lambda *t: targets.append(t))
        return c, targets, commands, events

    def feed_on(self, c, t, *, x=0., y=0., vx=0., armed=True, alt=5., landed=2, mode=4):
        saved = self.c
        self.c = c
        try:
            self.feed(t, armed=armed, alt=alt, landed=landed, x=x, y=y, vx=vx, mode=mode)
        finally:
            self.c = saved

    def ack_on(self, c, cmd, t, result=0):
        c.observe(self.message('COMMAND_ACK', command=cmd, result=result), round(t*1e9))

    def hover_on(self, c, _):
        saved = self.c
        self.c = c
        try:
            self.hover_at_a()
            t = 6.3
            while c.state == 'HOVER':
                self.feed(t, armed=True, alt=5., landed=2); t += .1
        finally:
            self.c = saved
        self.assertEqual(c.state, 'TRANSIT')
        return t


class GpxRouteTests(unittest.TestCase):
    def write(self, points):
        d = tempfile.TemporaryDirectory(); self.addCleanup(d.cleanup)
        path = Path(d.name)/'t.gpx'; path.write_text(gpx(points))
        return path

    def test_shape_scale_and_limits(self):
        lat0, lon0 = 49.82, 24.03
        k = 111319.49*math.cos(math.radians(lat0))
        # 20 m east and back, with 3 m phone noise every other fix
        pts = [(lat0+(3 if i % 2 else 0)/111319.49, lon0+min(i, 40-i)/k) for i in range(41)]
        wps, report = g.waypoints(g.read_gpx(self.write(pts)))
        self.assertLess(report['scale'], 1.0)
        self.assertLessEqual(max(math.hypot(*w) for w in wps), 9.0+1e-9)
        self.assertLessEqual(len(wps), 20)
        self.assertTrue(all(math.dist(a, b) >= f.TRACK_MIN_STEP_M for a, b in zip([[0, 0]]+wps, wps)))
        self.assertEqual(f.route_points(plan(route_wps_m=wps)), [tuple(w) for w in wps])

    def test_standing_still_is_refused(self):
        with self.assertRaises(ValueError):
            g.waypoints(g.read_gpx(self.write([(49.82, 24.03)]*10)))

    def test_bad_files(self):
        with self.assertRaises(ValueError):
            g.read_gpx(self.write([(49.82, 24.03)]))


class TrackAnalysisTests(unittest.TestCase):
    def test_path_offset_is_checked(self):
        track = [(1_000_000+i*100_000, 0., i*.05) for i in range(61)]  # GT 3 m east, i.e. along A -> P1
        on = a.route_status(track, 1_000_000, 7_000_000, [(0., 3.)], [dict(event='route_arrived')])
        self.assertEqual(on[0], 'PASS'); self.assertLess(on[2]['gt_path_offset_max_m'], 1e-9)
        off = [(t, 0. if i < 20 else 2.5, e) for i, (t, n, e) in enumerate(track)]  # drifts 2.5 m north mid-leg
        res = a.route_status(off, 1_000_000, 7_000_000, [(0., 3.)], [dict(event='route_arrived')])
        self.assertEqual(res[0], 'FAIL'); self.assertTrue(any('off the planned path' in p for p in res[1]))

    def test_transport_accepts_targets_only_in_plan_order(self):
        source = Path(phase1_transport.__file__).read_text()
        self.assertIn("k=stats.get('simulation_flight_targets_sent',0)", source)
        self.assertIn("if k>=len(route):raise ValueError('Position target outside the fixed route allowlist')", source)
        self.assertIn('route=route_points(flight_plan)', source)


if __name__ == '__main__':
    unittest.main()
