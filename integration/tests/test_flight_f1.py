"""AMD64-R1 F1: planned dropout, one vision-gap rule, host GT monitor, offline criteria.

Synthetic fixtures ONLY. Never sends a command or opens an FCU.
"""
import json
from pathlib import Path
import struct
import tempfile
import unittest

import analyze_f1 as a
import flight_monitor as m
import simulation_flight as f
from e1_gate.dataflash import FORMAT_CHARS
import test_simulation_flight as base

S = 1_000_000_000  # host ns per second


def plan(**kw):
    base = dict(profile='f1', scenario='dropout', gt_abort_m=2.0,
                vision_dropout=dict(after_hover_s=20.0, duration_s=2.0), vio_loss_after_hover_s=None)
    base.update(kw)
    return base


class ScenarioPlanTests(unittest.TestCase):
    def test_valid_scenarios(self):
        limits, dropout = f.scenario_parameters(plan())
        self.assertEqual(limits, f.F1_LIMITS); self.assertEqual(dropout['duration_s'], 2.0)
        self.assertEqual(f.scenario_parameters({})[0], f.LIMITS)  # legacy plan = baseline nominal
        loss = plan(scenario='loss', vision_dropout=None, vio_loss_after_hover_s=20.0)
        self.assertIsNone(f.scenario_parameters(loss)[1])

    def test_hover_5m_profile(self):
        # Decision rev.2 height: 5 m AGL, max 10 m; fence and timings identical to F1.
        limits, dropout = f.scenario_parameters(plan(profile='f1h5'))
        self.assertEqual((limits['target_alt_m'], limits['max_alt_m']), (5.0, 10.0))
        self.assertEqual({k: v for k, v in limits.items() if k not in ('target_alt_m', 'max_alt_m')},
                         {k: v for k, v in f.F1_LIMITS.items() if k not in ('target_alt_m', 'max_alt_m')})
        self.assertEqual(f.F1_LIMITS['target_alt_m'], 1.0)  # the 1 m F1 profile is unchanged
        loss = plan(profile='f1h5', scenario='loss', vision_dropout=None, vio_loss_after_hover_s=20.0)
        self.assertIsNone(f.scenario_parameters(loss)[1])

    def test_invalid_scenarios(self):
        for bad in (plan(vision_dropout=dict(after_hover_s=20.0, duration_s=5.0)),   # reaches the 5 s rule
                    plan(vision_dropout=dict(after_hover_s=55.0, duration_s=2.0)),   # no recovery time in HOVER
                    plan(vision_dropout=dict(after_hover_s=20.0, duration_s=2.0, extra=1)),
                    plan(profile='baseline'),                                          # F1 scenarios need F1 limits
                    plan(scenario='nominal'),                                          # dropout outside its scenario
                    plan(scenario='loss', vision_dropout=None, vio_loss_after_hover_s=58.0),
                    plan(gt_abort_m=2.5), plan(gt_abort_m=0), plan(gt_abort_m=float('nan')),
                    plan(profile='unknown'), plan(scenario='replay')):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                f.scenario_parameters(bad)


class DropoutControllerTests(unittest.TestCase):
    """The policy fixture of test_simulation_flight with the F1 profile and a planned dropout."""
    message = base.FlightPolicyTests.message; feed = base.FlightPolicyTests.feed; ack = base.FlightPolicyTests.ack
    preflight = base.FlightPolicyTests.preflight; climb = base.FlightPolicyTests.climb

    def setUp(self):
        base.FlightPolicyTests.setUp(self); self.events = []
        self.c = f.FlightController(self.w, 0, lambda cmd, args: self.commands.append((cmd, args)),
                                    lambda **row: self.events.append(row), global_origin=self.origin,
                                    limits=f.F1_LIMITS, dropout=dict(after_hover_s=20.0, duration_s=2.0))

    def hover(self):
        self.climb(); self.c.last_delivered = self.now; return self.c.since

    def test_withhold_only_inside_the_hover_window(self):
        self.assertFalse(self.c.withhold(0))
        hover = self.hover()
        self.assertFalse(self.c.withhold(hover + 19 * S))
        self.assertTrue(self.c.withhold(hover + 20 * S))
        self.assertTrue(self.c.withhold(hover + 21 * S))
        self.assertFalse(self.c.withhold(hover + 22 * S))
        marks = [e['event'] for e in self.events if e.get('event', '').startswith('vision_dropout')]
        self.assertEqual(marks, ['vision_dropout_start', 'vision_dropout_end'])

    def test_two_second_fcu_gap_keeps_hover(self):
        self.hover(); last = self.now
        for i in range(1, 21):  # interlock healthy, nothing delivered for 2 s
            self.feed(last / S + i * .1, armed=True, alt=1., landed=2)
        self.assertEqual(self.c.state, 'HOVER')

    def test_fcu_gap_over_five_seconds_lands_and_fails(self):
        self.hover(); last = self.now
        for i in range(1, 52):
            self.feed(last / S + i * .1, armed=True, alt=1., landed=2)
        self.assertEqual(self.c.state, 'EMERGENCY_LAND'); self.assertIn('FCU vision gap', self.c.failure)

    def test_closed_interlock_still_lands_at_once(self):
        self.hover(); self.feed(self.now / S + .1, armed=True, alt=1., landed=2, vision=False)
        self.assertEqual(self.c.state, 'EMERGENCY_LAND'); self.assertEqual(self.c.failure, 'VIO/clock/permission lost')

    def test_f1_geofence_is_two_metres(self):
        self.hover()
        def drift(x):
            def mutate(msgs):
                msgs['LOCAL_POSITION_NED'] = dict(msgs['LOCAL_POSITION_NED'], x=x)
            return mutate
        self.feed(self.now / S + .1, armed=True, alt=1., landed=2, mutate=drift(1.5))
        self.assertEqual(self.c.state, 'HOVER')
        self.feed(self.now / S + .1, armed=True, alt=1., landed=2, mutate=drift(2.1))
        self.assertEqual(self.c.state, 'EMERGENCY_LAND')


class NearGroundLandTests(unittest.TestCase):
    """Interlock closure during an already started PLANNED LAND (baseline limits, hover 5 s)."""
    message = base.FlightPolicyTests.message; feed = base.FlightPolicyTests.feed; ack = base.FlightPolicyTests.ack
    preflight = base.FlightPolicyTests.preflight; climb = base.FlightPolicyTests.climb

    def setUp(self):
        base.FlightPolicyTests.setUp(self); self.events = []; self.c.record = lambda **row: self.events.append(row)

    def land(self, alt):
        self.climb()
        for i in range(63, 104):
            self.feed(i * .1, armed=True, alt=1., landed=2)
        self.assertEqual(self.c.state, 'LAND'); self.ack(21)
        self.feed(10.4, armed=True, mode=9, alt=alt, landed=2)

    def test_low_closure_continues_land_and_passes(self):
        self.land(.3); self.c.interlock_closed('VIO availability watchdog', self.now)
        self.c.interlock_closed('VIO availability watchdog', self.now + 1)   # repeated every loop
        self.assertEqual(self.c.state, 'LAND'); self.assertIsNone(self.c.failure)
        self.assertEqual(self.c.land_vision_loss['relative_alt_m'], .3)
        self.assertEqual(sum(e.get('event') == 'vision_lost_near_ground_during_land' for e in self.events), 1)
        self.feed(10.6, mode=9, landed=1)
        self.assertEqual((self.c.state, self.c.result), ('DONE', 'PASS'))

    def test_high_closure_still_fails(self):
        self.land(.8); self.c.interlock_closed('VIO availability watchdog', self.now)
        self.assertEqual(self.c.state, 'EMERGENCY_LAND'); self.assertEqual(self.c.failure, 'VIO availability watchdog')

    def test_non_vio_reason_near_ground_still_fails_and_accepted_loss_is_latched(self):
        self.land(.3); self.c.interlock_closed('Partial simulation socket write', self.now)
        self.assertEqual(self.c.state, 'EMERGENCY_LAND')
        other = base.FlightPolicyTests('test_vio_loss_lands_without_disarm_or_recovery'); other.setUp()
        NearGroundLandTests.land(other, .3); other.c.interlock_closed('VIO availability watchdog', other.now)
        other.c.interlock_closed('VIO availability watchdog', other.now + 2 * S)   # telemetry now stale
        self.assertEqual(other.c.state, 'LAND'); self.assertIsNone(other.c.failure)
        other.c.interlock_closed('FCU heartbeat missing/stale', other.now + 3 * S)   # not latched for other reasons
        self.assertEqual(other.c.state, 'EMERGENCY_LAND'); self.assertEqual(other.c.failure, 'FCU heartbeat missing/stale')

    def test_stale_altitude_or_not_planned_land_still_fails(self):
        self.land(.3); self.c.interlock_closed('VIO availability watchdog', self.now + 600_000_000)
        self.assertEqual(self.c.state, 'EMERGENCY_LAND')
        other = base.FlightPolicyTests('test_vio_loss_lands_without_disarm_or_recovery'); other.setUp()
        other.climb(); other.c.interlock_closed('VIO availability watchdog', other.now)   # HOVER, any altitude
        self.assertEqual(other.c.state, 'EMERGENCY_LAND')


class FakeRun:
    def __init__(self):
        self.temp = tempfile.TemporaryDirectory(); self.run = Path(self.temp.name)
        for d in ('evidence/flight-transport', 'evidence/flight-source'):
            (self.run / d).mkdir(parents=True)
        self.now = 0; self.stops = []; self.monitors = []

    def append(self, rel, *rows):
        with (self.run / rel).open('a') as fh:
            for r in rows:
                fh.write(json.dumps(r) + '\n')

    def transition(self, state):
        self.append('evidence/flight-transport/flight.jsonl',
                    dict(event='flight_transition', state=state, host_ns=self.now))

    def vio(self, t, xy, gt, ready=True):
        self.append('evidence/flight-source/stream.jsonl', dict(t=t, state=[*xy, 0] + [0] * 6, gt_ned=[*gt, 0], ready=ready))

    def monitor(self, **scenario):
        sc = dict(gt_abort_m=2.0, vio_loss_after_hover_s=None); sc.update(scenario)
        mon = m.FlightMonitor(self.run, sc, self.stops.append, clock=lambda: self.now)
        self.monitors.append(mon); return mon


class MonitorTests(unittest.TestCase):
    def setUp(self):
        self.r = FakeRun(); self.addCleanup(self.r.temp.cleanup)
        self.addCleanup(lambda: [mon.stop() for mon in self.r.monitors])

    def test_gt_breach_on_the_ground_is_ignored_airborne_stops_vio_once(self):
        mon = self.r.monitor()
        self.r.vio(0, (0, 0), (5, 5)); mon.step()             # PREFLIGHT: no reference yet
        self.r.transition('ARM'); self.r.vio(1, (0, 0), (5, 5)); mon.step()   # reference at ARM
        self.r.transition('HOVER'); self.r.vio(2, (1, 0), (6, 5.5)); mon.step()
        self.assertEqual(self.r.stops, [])                    # 0.5 m relative error
        self.r.vio(3, (1, 0), (6, 7.6)); mon.step(); self.r.vio(4, (1, 0), (6, 8)); mon.step()
        self.assertEqual(self.r.stops, ['GT deviation']); self.assertGreater(mon.max_error, 2)
        mon.stop(); rows = [json.loads(x) for x in (self.r.run / 'evidence/flight-monitor.jsonl').read_text().splitlines()]
        self.assertEqual([x['event'] for x in rows if x['event'].startswith('vio_stop')], ['vio_stop_requested', 'vio_stop_sent'])

    def test_breach_in_land_or_from_unready_rows_is_ignored_nan_aborts(self):
        mon = self.r.monitor()
        self.r.transition('ARM'); self.r.vio(1, (0, 0), (5, 5)); mon.step()
        self.r.transition('HOVER'); self.r.vio(2, (9, 9), (5, 5), ready=False); mon.step()
        self.assertEqual(self.r.stops, [])
        self.r.transition('LAND'); self.r.vio(3, (9, 9), (5, 5)); mon.step()
        self.assertEqual(self.r.stops, [])
        mon2 = FakeRun(); self.addCleanup(mon2.temp.cleanup); m2 = mon2.monitor(); self.addCleanup(m2.stop)
        mon2.transition('ARM'); mon2.vio(1, (0, 0), (5, 5)); m2.step()
        mon2.append('evidence/flight-source/stream.jsonl', dict(t=2, state=[float('nan'), 0, 0] + [0] * 6, gt_ned=[5, 5, 0], ready=True))
        m2.step(); self.assertEqual(mon2.stops, ['GT deviation'])

    def test_failed_stop_and_failed_log_are_reported_vio_stop_still_attempted(self):
        def boom(reason):
            raise OSError('docker exec failed')
        mon = m.FlightMonitor(self.r.run, dict(gt_abort_m=2.0), boom, clock=lambda: self.r.now); self.r.monitors.append(mon)
        mon.stop('planned VIO loss'); self.assertTrue(any('VIO stop failed' in e for e in mon.errors))
        calls = []
        other = FakeRun(); self.addCleanup(other.temp.cleanup)
        mon2 = other.monitor(); mon2.stop_vio = calls.append; mon2.log.close()   # every write now fails
        mon2.stop('GT deviation', error_m=float('inf'))
        self.assertEqual(calls, ['GT deviation']); self.assertTrue(any('monitor log' in e for e in mon2.errors))
        self.assertEqual(m.finite(dict(stopped=dict(error_m=float('nan')), xs=[float('inf'), 1.0])),
                         dict(stopped=dict(error_m=None), xs=[None, 1.0]))

    def test_planned_loss_after_hover(self):
        mon = self.r.monitor(vio_loss_after_hover_s=20.0)
        self.r.transition('ARM'); self.r.transition('HOVER'); mon.step()
        self.r.now = 19 * S; mon.step(); self.assertEqual(self.r.stops, [])
        self.r.now = 20 * S; mon.step(); self.assertEqual(self.r.stops, ['planned VIO loss'])

    def test_monitor_failure_stops_vio(self):
        mon = self.r.monitor()
        (self.r.run / 'evidence/flight-source/stream.jsonl').write_text('{broken\n')
        mon._halt.clear(); mon.run()
        self.assertEqual(self.r.stops, ['monitor failure']); self.assertTrue(mon.errors)

    def test_partial_line_waits(self):
        tail = m.Tail(self.r.run / 'evidence/x.jsonl')
        (self.r.run / 'evidence/x.jsonl').write_text('{"a": 1}\n{"b"')
        self.assertEqual(tail.rows(), [{'a': 1}])
        with (self.r.run / 'evidence/x.jsonl').open('a') as fh:
            fh.write(': 2}\n')
        self.assertEqual(tail.rows(), [{'b': 2}])


US = 1_000_000


class AnalysisTests(unittest.TestCase):
    def test_dropout_gap_rules(self):
        visp = [t for t in range(0, 60 * US, 100_000) if not 30 * US < t < 32 * US]
        self.assertEqual(a.dropout_status(visp, 0, 60 * US, 2.0, 40)[0], 'PASS')
        self.assertEqual(a.dropout_status(visp, 0, 60 * US, 2.0, 0)[0], 'FAIL')        # nothing withheld
        long = [t for t in visp if not 30 * US < t < 36 * US]
        self.assertEqual(a.dropout_status(long, 0, 60 * US, 2.0, 40)[0], 'FAIL')       # > 5 s
        two = [t for t in visp if not 40 * US < t < 41 * US]
        self.assertEqual(a.dropout_status(two, 0, 60 * US, 2.0, 40)[0], 'FAIL')        # second gap
        self.assertEqual(a.dropout_status(visp, None, 60 * US, 2.0, 40)[0], 'NOT TESTED')

    def test_land_reaction(self):
        trans = [('HOVER', 0), ('EMERGENCY_LAND', 10 * S + S // 2)]
        self.assertEqual(a.land_reaction_status(trans, dict(stopped=dict(host_ns=10 * S)))[0], 'PASS')
        self.assertEqual(a.land_reaction_status([('HOVER', 0), ('EMERGENCY_LAND', 16 * S)],
                                                dict(stopped=dict(host_ns=10 * S)))[0], 'FAIL')
        self.assertEqual(a.land_reaction_status([('HOVER', 0)], dict(stopped=dict(host_ns=1)))[0], 'FAIL')
        self.assertEqual(a.land_reaction_status(trans, dict(stopped=None))[0], 'NOT TESTED')

    def test_outcome(self):
        ok = dict(status='PASS', landed_disarmed_confirmed=True)
        self.assertEqual(a.outcome_status('dropout', ok, dict(stopped=None))[0], 'PASS')
        self.assertEqual(a.outcome_status('dropout', ok, dict(stopped=dict(reason='GT deviation')))[0], 'FAIL')
        lost = dict(status='FAIL', reason='VIO/clock/permission lost', landed_disarmed_confirmed=True)
        self.assertEqual(a.outcome_status('loss', lost, dict(stopped=dict(reason='planned VIO loss')))[0], 'PASS')
        self.assertEqual(a.outcome_status('loss', dict(lost, landed_disarmed_confirmed=False),
                                          dict(stopped=dict(reason='planned VIO loss')))[0], 'FAIL')

    def test_outcome_needs_clean_monitor_and_a_reaction(self):
        ok = dict(status='PASS', landed_disarmed_confirmed=True)
        self.assertEqual(a.outcome_status('nominal', ok, dict(stopped=None, errors=['VIO stop failed']))[0], 'FAIL')
        planned = dict(stopped=dict(reason='planned VIO loss'), errors=[])
        self.assertEqual(a.outcome_status('loss', ok, planned)[0], 'FAIL')        # kill had no effect
        self.assertEqual(a.outcome_status('nominal', ok, None)[0], 'FAIL')         # monitor record lost

    def test_dataflash_coverage(self):
        rows = a.parse_bin(b'')
        self.assertEqual((rows['last_us'], rows['stats']['skipped_bytes']), (None, 0))

    def test_ekf_failsafe_and_recovery(self):
        rows = dict(VISP=list(range(0, 60 * US, 100_000)), ERR=[], MSG=[])
        self.assertEqual(a.ekf_status(rows, 0, 60 * US, 'dropout', None)[0], 'PASS')
        self.assertEqual(a.ekf_status(dict(rows, ERR=[(10 * US, 17, 1)]), 0, 60 * US, 'dropout', None)[0], 'FAIL')
        self.assertEqual(a.ekf_status(dict(rows, ERR=[(10 * US, 17, 0)]), 0, 60 * US, 'dropout', None)[0], 'PASS')
        lost = dict(rows, MSG=[(31 * US, 'EKF3 IMU0 stopped aiding')])
        self.assertEqual(a.ekf_status(lost, 0, 60 * US, 'dropout', (30 * US, 32 * US))[0], 'FAIL')
        back = dict(rows, MSG=lost['MSG'] + [(33 * US, 'EKF3 IMU0 is using external nav data')])
        self.assertEqual(a.ekf_status(back, 0, 60 * US, 'dropout', (30 * US, 32 * US))[0], 'PASS')
        self.assertEqual(a.ekf_status(dict(rows, MSG=[(9 * US, 'PrecLand: Failsafe Measures')]), 0, 60 * US, 'dropout', None)[0], 'PASS')
        near_ground = dict(rows, MSG=[(58 * US, 'EKF3 IMU0 stopped aiding')])
        self.assertEqual(a.ekf_status(near_ground, 0, 60 * US, 'nominal', None, 57 * US)[0], 'PASS')
        self.assertEqual(a.ekf_status(near_ground, 0, 60 * US, 'nominal', None)[0], 'FAIL')
        variance = dict(rows, MSG=[(40 * US, 'EKF variance')])
        self.assertEqual(a.ekf_status(variance, 0, 60 * US, 'loss', None)[0], 'FAIL')
        self.assertEqual(a.ekf_status(variance, 0, 39 * US, 'loss', None)[0], 'PASS')  # after landed

    def test_gt_error_and_geofence(self):
        track = [(t * US, 10.0, 20.0 + .01 * t) for t in range(0, 100)]       # GT east moves 1 cm/s
        follows = [(t * US, 1.0, 2.0 + .01 * t) for t in range(10, 90)]       # EKF in its own frame
        err, fence = a.gt_status(follows, track, 10 * US, 90 * US, 2.0)
        self.assertEqual((err[0], fence[0]), ('PASS', 'PASS')); self.assertLess(err[2]['max_m'], 1e-9)
        drift = [(t * US, 1.0, 2.0 + .04 * t) for t in range(10, 90)]         # 3 cm/s extra -> 2.4 m
        err, fence = a.gt_status(drift, track, 10 * US, 90 * US, 2.0)
        self.assertEqual(err[0], 'FAIL'); self.assertEqual(fence[0], 'FAIL')
        self.assertEqual(a.gt_status(follows, [], 10 * US, 90 * US, 2.0)[0][0], 'NOT TESTED')

    def test_clock_never_extrapolates(self):
        clock = a.Clock([(0.0, 1000, 5000), (1.0, 2000, 6000)])
        self.assertEqual(clock.from_host(5500), 1500); self.assertIsNone(clock.from_host(7000))
        self.assertEqual(clock.from_sim(.25), 1250); self.assertIsNone(clock.from_sim(-1))


class DecoderTests(unittest.TestCase):
    """decode_dataflash uses the repository reader: no host pymavlink."""
    def bin(self, data):
        temp = tempfile.TemporaryDirectory(); self.addCleanup(temp.cleanup)
        path = Path(temp.name) / '00000001.BIN'; path.write_bytes(data); return path

    def fmt(self, mtype, name, fmt, cols):
        length = 3 + struct.calcsize('<' + ''.join(FORMAT_CHARS[c] for c in fmt))
        return b'\xa3\x95\x80' + struct.pack('<BB4s16s64s', mtype, length, name.encode(), fmt.encode(), cols.encode())

    def test_records_match_the_previous_dict_shape(self):
        data = (self.fmt(64, 'PARM', 'QNff', 'TimeUS,Name,Value,Default') + self.fmt(68, 'MSG', 'QZ', 'TimeUS,Message') +
                b'\xa3\x95\x40' + struct.pack('<Q16sff', 5, b'EK3_SRC1_POSXY', 6.0, 0.0) +
                b'\xa3\x95\x44' + struct.pack('<Q64s', 7, b'EKF3 IMU0 is using external nav data'))
        records = f.decode_dataflash(self.bin(data + data[-75:-40]))  # truncated live tail is allowed
        self.assertEqual(records, [dict(TimeUS=5, Name='EK3_SRC1_POSXY', Value=6.0, Default=0.0, mavpackettype='PARM'),
                                   dict(TimeUS=7, Message='EKF3 IMU0 is using external nav data', mavpackettype='MSG')])

    def test_skipped_bytes_are_corruption(self):
        data = self.fmt(68, 'MSG', 'QZ', 'TimeUS,Message') + b'junk' + b'\xa3\x95\x44' + struct.pack('<Q64s', 7, b'x')
        with self.assertRaisesRegex(ValueError, 'Corrupt'):
            f.decode_dataflash(self.bin(data))


if __name__ == '__main__':
    unittest.main()
