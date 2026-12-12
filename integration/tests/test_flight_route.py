"""Point A -> point B route (profile f1route). Synthetic fixtures ONLY; never opens an FCU."""
import ast
import math
from pathlib import Path
from types import SimpleNamespace as S
import unittest

import analyze_f1 as a
import flight_monitor as m
import phase1_transport
import simulation_flight as f
from linux_gpu.verified_disarmed import load_codec

ROUTE = (8.0, 0.0)


def plan(**kw):
    p = dict(profile='f1route', scenario='nominal', gt_abort_m=2.0, vision_dropout=None,
             vio_loss_after_hover_s=None, route_ne_m=list(ROUTE))
    p.update(kw)
    return p


class RoutePlanTests(unittest.TestCase):
    def test_valid_route_and_limits(self):
        limits, dropout = f.scenario_parameters(plan())
        self.assertIsNone(dropout)
        self.assertEqual(f.route_parameters(plan()), ROUTE)
        self.assertEqual((limits['target_alt_m'], limits['max_alt_m']), (5.0, 10.0))
        self.assertLessEqual(limits['max_xy_m'], 20.0)  # inside the rev.2 r20 fence
        budget = sum(limits[k] for k in ('preflight_s', 'climb_s', 'hover_s', 'transit_s', 'hover_b_s', 'land_s'))
        self.assertLessEqual(budget, limits['total_s'])
        self.assertGreater(limits['max_xy_m'], f.ROUTE_MAX_M + f.ROUTE_HOLD_M)

    def test_invalid_routes(self):
        for bad in (plan(route_ne_m=None), plan(route_ne_m=[1.0, 0.0]), plan(route_ne_m=[11.0, 0.0]),
                    plan(route_ne_m=[8.0]), plan(route_ne_m=[8.0, float('nan')]), plan(route_ne_m='8,0'),
                    plan(scenario='dropout', vision_dropout=dict(after_hover_s=5.0, duration_s=2.0)),
                    plan(profile='f1h5'), plan(profile='f1'), plan(profile='baseline')):
            with self.assertRaises(ValueError, msg=bad):
                f.scenario_parameters(bad)

    def test_existing_profiles_unchanged(self):
        self.assertEqual(f.F1_LIMITS['target_alt_m'], 1.0)
        self.assertEqual(f.F1_LIMITS['max_xy_m'], 2.0)
        self.assertIsNone(f.route_parameters(dict(profile='f1', scenario='nominal')))

    def test_corridor_distance(self):
        self.assertAlmostEqual(f.corridor_distance((4, 1.5), (0, 0), (8, 0)), 1.5)
        self.assertAlmostEqual(f.corridor_distance((-1, 0), (0, 0), (8, 0)), 1.0)
        self.assertAlmostEqual(f.corridor_distance((9, 0), (0, 0), (8, 0)), 1.0)


class RouteFlightTests(unittest.TestCase):
    def setUp(self):
        self.w = load_codec(); self.commands = []; self.targets = []; self.now = 0; self.events = []
        self.origin = [-353632620, 1491652370, 584000]
        self.limits = f.scenario_parameters(plan())[0]
        self.c = f.FlightController(self.w, 0, lambda cmd, args: self.commands.append((cmd, args)),
                                    lambda **r: self.events.append(r), global_origin=self.origin,
                                    limits=self.limits, route=ROUTE, send_target=lambda *t: self.targets.append(t))
        self.params = dict(f.EXPECTED, ARMING_CHECK=1)

    def message(self, kind, **fields):
        return S(get_type=lambda: kind, get_srcSystem=lambda: 1, get_srcComponent=lambda: 1, **fields)

    def feed(self, t, *, armed=False, mode=4, alt=0., landed=1, x=0., y=0., vx=0., vision=True):
        self.now = round(t*1e9)
        messages = {
            'HEARTBEAT': dict(base_mode=128 if armed else 0, custom_mode=mode),
            'EKF_STATUS_REPORT': dict(flags=43, velocity_variance=.1, pos_horiz_variance=.1, pos_vert_variance=.1, compass_variance=.1),
            'GLOBAL_POSITION_INT': dict(relative_alt=round(alt*1000)),
            'LOCAL_POSITION_NED': dict(x=x, y=y, z=-alt, vx=vx, vy=0., vz=0.),
            'HOME_POSITION': dict(latitude=self.origin[0], longitude=self.origin[1], altitude=self.origin[2]),
            'SYS_STATUS': dict(onboard_control_sensors_present=268435456, onboard_control_sensors_enabled=268435456,
                               onboard_control_sensors_health=268435456),
            'EXTENDED_SYS_STATE': dict(landed_state=landed)}
        for k, v in messages.items():
            self.c.observe(self.message(k, **v), self.now)
        self.c.tick(self.now, self.params, True, vision, parameters_fresh=True)

    def ack(self, cmd, result=0):
        self.c.observe(self.message('COMMAND_ACK', command=cmd, result=result), self.now)

    def hover_at_a(self):
        for i in range(51):
            self.feed(i*.1)
        self.ack(176); self.feed(5.1); self.ack(400); self.feed(5.2, armed=True); self.ack(22)
        for i in range(53, 63):
            self.feed(i*.1, armed=True, alt=5., landed=2)
        self.assertEqual(self.c.state, 'HOVER')

    def fly_to_b(self):
        self.hover_at_a()
        t = 6.3
        while self.c.state == 'HOVER':
            self.feed(t, armed=True, alt=5., landed=2); t += .1
        self.assertEqual(self.c.state, 'TRANSIT')
        self.assertEqual(self.targets, [(8.0, 0.0, -5.0)])  # one fixed target: A + route at 5 m
        self.assertEqual(self.commands[-1], (178, [1, f.ROUTE_SPEED_MS, -1, 0., 0., 0., 0.]))
        self.ack(178)
        for i in range(1, 9):
            self.feed(t, armed=True, alt=5., landed=2, x=float(i), vx=f.ROUTE_SPEED_MS); t += .1
        self.feed(t, armed=True, alt=5., landed=2, x=8.0); t += .1
        self.assertEqual(self.c.state, 'HOVER_B')
        return t

    def test_route_a_to_b_then_land_at_b(self):
        t = self.fly_to_b()
        while self.c.state == 'HOVER_B':
            self.feed(t, armed=True, alt=5., landed=2, x=8.0); t += .1
        self.assertEqual(self.c.state, 'LAND'); self.ack(21)
        self.feed(t, mode=9, alt=0., landed=1, x=8.0)
        self.assertEqual((self.c.result, self.c.state), ('PASS', 'DONE'))
        self.assertEqual([cmd for cmd, _ in self.commands], [401, 179, 176, 400, 22, 178, 21])
        self.assertEqual(len(self.targets), 1)
        self.assertIn('route_arrived', [e.get('event') for e in self.events])

    def test_corridor_violation_lands(self):
        self.hover_at_a()
        t = 6.3
        while self.c.state == 'HOVER':
            self.feed(t, armed=True, alt=5., landed=2); t += .1
        self.feed(t, armed=True, alt=5., landed=2, x=4.0, y=2.5)
        self.assertEqual(self.c.state, 'EMERGENCY_LAND'); self.assertEqual(self.c.failure, 'Route corridor envelope')

    def test_transit_timeout_lands(self):
        self.hover_at_a()
        t = 6.3
        while self.c.state == 'HOVER':
            self.feed(t, armed=True, alt=5., landed=2); t += .1
        self.ack(178)
        start = t
        while self.c.state == 'TRANSIT' and t < start + 40:
            self.feed(t, armed=True, alt=5., landed=2, x=2.0); t += .1
        self.assertEqual(self.c.failure, 'Route transit timeout')

    def to_transit(self):
        self.hover_at_a()
        t = 6.3
        while self.c.state == 'HOVER':
            self.feed(t, armed=True, alt=5., landed=2); t += .1
        return t

    def test_speed_limit_not_in_effect_lands(self):
        t = self.to_transit(); self.ack(178)
        self.feed(t, armed=True, alt=5., landed=2, x=.5, vx=f.ROUTE_MAX_SPEED_MS+.3)
        self.assertEqual(self.c.failure, 'Route speed envelope')

    def test_speed_command_rejected_or_unacknowledged_lands(self):
        t = self.to_transit(); self.ack(178, 4)
        self.assertEqual(self.c.state, 'EMERGENCY_LAND')
        self.setUp(); t = self.to_transit(); start = t
        while self.c.state == 'TRANSIT' and t < start + 7:
            self.feed(t, armed=True, alt=5., landed=2, x=.5, vx=.3); t += .1
        self.assertEqual(self.c.failure, 'Route speed ACK timeout')

    def test_drift_from_b_lands(self):
        t = self.fly_to_b()
        self.feed(t, armed=True, alt=5., landed=2, x=6.5)
        self.assertEqual(self.c.failure, 'Point B hold envelope')

    def test_vision_loss_in_transit_lands(self):
        self.hover_at_a()
        t = 6.3
        while self.c.state == 'HOVER':
            self.feed(t, armed=True, alt=5., landed=2); t += .1
        self.feed(t, armed=True, alt=5., landed=2, x=3.0, vision=False)
        self.assertEqual(self.c.state, 'EMERGENCY_LAND')

    def test_target_send_failure_lands(self):
        def boom(*t):
            raise OSError('socket')
        self.c.send_target = boom
        self.hover_at_a()
        t = 6.3
        while self.c.state == 'HOVER':
            self.feed(t, armed=True, alt=5., landed=2); t += .1
        self.assertEqual(self.c.state, 'EMERGENCY_LAND')

    def test_route_requires_sender(self):
        with self.assertRaises(ValueError):
            f.FlightController(self.w, 0, lambda *a: None, global_origin=self.origin, limits=self.limits, route=ROUTE)

    def test_no_route_keeps_old_behaviour(self):
        c = f.FlightController(self.w, 0, lambda *a: None, global_origin=self.origin, limits=f.F1H5_LIMITS)
        self.assertIsNone(c.route)


class RouteTransportTests(unittest.TestCase):
    def test_transport_sends_only_the_fixed_target(self):
        source = Path(phase1_transport.__file__).read_text()
        self.assertIn('MAVLink_set_position_target_local_ned_message', source)
        self.assertIn("stats.get('simulation_flight_targets_sent',0)", source)
        # MAVROS-originated position targets stay blocked: only TIMESYNC is forwarded.
        self.assertTrue(phase1_transport.fcu_allowed('TIMESYNC'))
        self.assertFalse(phase1_transport.fcu_allowed('SET_POSITION_TARGET_LOCAL_NED'))
        ast.parse(source)

    def test_type_mask_is_position_only_with_zero_yaw_rate(self):
        mask = f.ROUTE_TYPE_MASK
        self.assertEqual(mask & 0b111, 0)                 # x, y, z used
        self.assertEqual(mask & 0b111111000, 0b111111000)  # velocity and acceleration ignored
        self.assertTrue(mask & (1 << 10))                  # yaw ignored
        self.assertFalse(mask & (1 << 11))                 # yaw rate used (= 0: hold heading)

    def test_monitor_watches_route_states(self):
        for state in ('TRANSIT', 'HOVER_B'):
            self.assertIn(state, m.AIRBORNE); self.assertIn(state, m.GT_ABORT_STATES)


class ViewerTests(unittest.TestCase):
    root = Path(phase1_transport.__file__).resolve().parent

    def test_light_viewer_is_default_and_never_pulls_full_state(self):
        import xml.dom.minidom
        script = (self.root/'watch_flight.sh').read_text()
        self.assertIn('MODE=${VIEWER_MODE:-lite}', script)
        self.assertIn('gz gui -v 2 -c /opt/integration/linux_gpu/flight_viewer.config', script)
        self.assertIn('--cpus 2', script)
        config = (self.root/'linux_gpu/flight_viewer.config').read_text()
        xml.dom.minidom.parseString('<r>'+config.split('?>', 1)[1]+'</r>')
        self.assertIn('<pose_topic>/world/iris_runway/dynamic_pose/info</pose_topic>', config)
        self.assertNotIn('/state<', config)
        self.assertIn('integration/linux_gpu/flight_viewer.config', (self.root/'SOURCE_FILES.txt').read_text())


class ReplayTests(unittest.TestCase):
    def test_track_window_and_resample(self):
        import json, tempfile
        import replay_flight as r
        rows = []
        for i in range(400):  # 40 s at 10 Hz: 10 s ground, 20 s A->B at 5 m, 10 s ground at B
            t = i*.1
            north = 0. if t < 10 else min(8., (t-10)*.5) if t < 30 else 8.
            z = 0. if t < 10 or t >= 30 else 5.
            rows.append(dict(t=t, poses=[dict(name='gimbal', p=[0, 0, 0], q=[0, 0, 0, 1]),
                                         dict(name='iris_with_gimbal', p=[0., north, z], q=[0, 0, 0, 1])]))
        rows.append(dict(rows[-1]))  # duplicate time is dropped
        with tempfile.TemporaryDirectory() as d:
            path = Path(d)/'poses.jsonl'
            path.write_text(''.join(json.dumps(x)+'\n' for x in rows))
            track = r.track(path)
        self.assertEqual(len(track), 400)
        start, end = r.flight_window(track)
        self.assertAlmostEqual(start, 5.0, places=6); self.assertAlmostEqual(end, 34.9, places=6)
        frames = r.resample(track, start, end, 30.)
        self.assertEqual(frames[0][1], (0., 0., 0.))
        self.assertTrue(any(f[1][2] == 5. for f in frames))
        self.assertEqual(frames[-1][1][1], 8.)
        self.assertTrue(all(b[0] > a[0] for a, b in zip(frames, frames[1:])))

    def test_chase_camera_looks_at_the_drone(self):
        import replay_flight as r

        def forward(q):  # rotate the camera's +x axis by quaternion (x, y, z, w)
            x, y, z, w = q
            return (1-2*(y*y+z*z), 2*(x*y+w*z), 2*(x*z-w*y))
        for drone, offset in (((0., 0., .2), (-2.5, -2.5, 1.2)), ((0., 8., 5.), (-1., -1., .6)), ((3., -2., 1.), (2., 0., -.5))):
            camera, q = r.chase_camera(drone, offset)
            self.assertEqual(camera, tuple(d+o for d, o in zip(drone, offset)))
            self.assertAlmostEqual(sum(v*v for v in q), 1.0)
            want = [d-c for d, c in zip(drone, camera)]
            norm = math.sqrt(sum(v*v for v in want))
            for got, w in zip(forward(q), want):
                self.assertAlmostEqual(got, w/norm, places=9)

    def test_replay_is_offline_and_read_only(self):
        script = (Path(phase1_transport.__file__).resolve().parent/'replay_flight.sh').read_text()
        self.assertIn('--network none', script)
        self.assertIn('"$RUNDIR":/run/integration:ro', script)
        self.assertNotIn('--execute', script)
        # A negative default offset (-2.5,...) must be passed as --camera=VALUE,
        # otherwise argparse reads it as an option ("expected one argument").
        self.assertIn('--camera=$CAMERA', script)
        self.assertNotIn('--camera $CAMERA', script)


class RouteAnalysisTests(unittest.TestCase):
    track = [(1_000_000 + i*100_000, i*.08, 0.0) for i in range(101)]  # GT 0 -> 8 m north

    def test_pass_when_landing_at_b(self):
        status = a.route_status(self.track, 1_000_000, 12_000_000, ROUTE, [dict(event='route_arrived')])
        self.assertEqual(status[0], 'PASS'); self.assertAlmostEqual(status[2]['landing_from_b_m'], 0.0)

    def test_fail_when_short_or_no_arrival(self):
        short = [(t, n*.5, e) for t, n, e in self.track]
        self.assertEqual(a.route_status(short, 1_000_000, 12_000_000, ROUTE, [dict(event='route_arrived')])[0], 'FAIL')
        self.assertEqual(a.route_status(self.track, 1_000_000, 12_000_000, ROUTE, [])[0], 'FAIL')

    def test_not_applicable_without_route(self):
        self.assertEqual(a.route_status(self.track, 1, 2, None, [])[0], 'NOT APPLICABLE')


if __name__ == '__main__':
    unittest.main()
