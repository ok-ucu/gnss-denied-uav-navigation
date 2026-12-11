"""Offline tests of the E5 DISARMED vision ingress / fusion criteria."""
from pathlib import Path
import sys
import unittest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))

import run_e5_r1 as e5  # noqa: E402

S = 1_000_000  # one FCU second in TimeUS


def fused_log(first=30 * S, steady_end_extra=20 * S, gap=20 * S, recovered_after=2 * S):
    """10 Hz VISP/VISV, both cores using external nav, a dropout with loss and recovery."""
    end = first + (e5.SETTLE_S + e5.STEADY_S) * S + steady_end_extra
    before = list(range(first, end, 100_000))
    resume = before[-1] + gap
    after = list(range(resume, resume + 30 * S, 100_000))
    visp = before + after
    msgs = [(first - 200_000, 'EKF3 IMU0 is using external nav data'),
            (first - 190_000, 'EKF3 IMU1 is using external nav data'),
            (before[-1] + 15 * S, 'EKF3 IMU0 stopped aiding'),
            (resume + recovered_after, 'EKF3 IMU0 is using external nav data')]
    xkf4 = [(t, c, 0.1, 0.2, 48) for t in range(first, resume + 30 * S, 250_000) for c in (0, 1)]
    xkf1 = [(t, c, 0.001, -0.002, ) for t in range(first, resume, 250_000) for c in (0, 1)]
    return dict(VISP=visp, VISV=list(visp), XKF4=xkf4, XKF1=[(t, c, pn, pe) for t, c, pn, pe in xkf1],
                MSG=msgs, ERR=[], PARM=dict(EK3_SRC1_POSXY=6, EK3_SRC1_VELXY=6))


MAIN = dict(failure='VIO availability watchdog', vision_socket_writes=1500)
EVENTS = [(2000, 'clock lost/stalled'), (9000, 'owner shutdown')]
DROP = 1000
RECOVERY = dict(failure=None, vision_socket_writes=300)


class WindowTests(unittest.TestCase):
    def test_steady_and_dropout(self):
        log = fused_log()
        w = e5.windows(log['VISP'])
        self.assertEqual(w['steady'], (40 * S, 160 * S))
        self.assertEqual(w['dropout'][1] - w['dropout'][0], 20 * S)
        self.assertIsNone(e5.windows([1]))

    def test_no_dropout_after_steady(self):
        visp = list(range(30 * S, 100 * S, 100_000))
        self.assertIsNone(e5.windows(visp)['dropout'])


class FusionTests(unittest.TestCase):
    def setUp(self):
        self.log = fused_log()
        self.w = e5.windows(self.log['VISP'])

    def test_clean_run_passes(self):
        self.assertEqual(e5.vision_status(self.log, self.w), ('PASS', []))
        self.assertEqual(e5.external_nav_status(self.log, self.w), ('PASS', []))
        self.assertEqual(e5.innovation_status(self.log, self.w)[:2], ('PASS', []))
        status, problems, stats = e5.dropout_status(self.log, self.w, MAIN, EVENTS, RECOVERY, DROP)
        self.assertEqual((status, problems), ('PASS', []))
        self.assertEqual(stats['recovered_after_s'], 2)

    def test_no_vision_and_steady_gap(self):
        self.assertEqual(e5.vision_status(dict(self.log, VISP=[]), self.w)[0], 'FAIL')
        holey = [t for t in self.log['VISP'] if not 60 * S < t < 61 * S]
        self.assertEqual(e5.vision_status(dict(self.log, VISP=holey), e5.windows(holey))[0], 'FAIL')
        short = fused_log(steady_end_extra=-60 * S)
        self.assertEqual(e5.vision_status(short, e5.windows(short['VISP']))[0], 'NOT TESTED')

    def test_external_nav_needs_both_cores_and_sources(self):
        one_core = dict(self.log, MSG=[m for m in self.log['MSG'] if 'IMU1' not in m[1]])
        self.assertEqual(e5.external_nav_status(one_core, self.w)[0], 'FAIL')
        gps = dict(self.log, PARM=dict(EK3_SRC1_POSXY=3, EK3_SRC1_VELXY=6))
        self.assertEqual(e5.external_nav_status(gps, self.w)[0], 'FAIL')

    def test_innovations_and_failsafe(self):
        bad = dict(self.log, XKF4=[(t, c, 1.5 if c == 0 else sp, sv, ts) for t, c, sp, sv, ts in self.log['XKF4']])
        self.assertEqual(e5.innovation_status(bad, self.w)[0], 'FAIL')
        failsafe = dict(self.log, ERR=[(80 * S, 17, 1)])
        self.assertEqual(e5.innovation_status(failsafe, self.w)[0], 'FAIL')
        variance = dict(self.log, MSG=self.log['MSG'] + [(90 * S, 'EKF variance')])
        self.assertEqual(e5.innovation_status(variance, self.w)[0], 'FAIL')
        cleared = dict(self.log, ERR=[(80 * S, 17, 0)])
        self.assertEqual(e5.innovation_status(cleared, self.w)[0], 'PASS')

    def test_dropout_requires_latch_loss_and_recovery(self):
        shutdown = [(3000, 'owner shutdown')]
        self.assertEqual(e5.dropout_status(self.log, self.w, MAIN, shutdown, RECOVERY, DROP)[0], 'FAIL')
        early = [(500, 'VIO availability watchdog'), (2000, 'clock lost/stalled')]
        self.assertEqual(e5.dropout_status(self.log, self.w, MAIN, early, RECOVERY, DROP)[0], 'FAIL')
        no_loss = dict(self.log, MSG=[m for m in self.log['MSG'] if 'stopped aiding' not in m[1]])
        self.assertEqual(e5.dropout_status(no_loss, self.w, MAIN, EVENTS, RECOVERY, DROP)[0], 'FAIL')
        err_loss = dict(no_loss, ERR=[(self.w['dropout'][0] + 8 * S, 17, 1)])
        self.assertEqual(e5.dropout_status(err_loss, self.w, MAIN, EVENTS, RECOVERY, DROP)[0], 'PASS')
        slow = fused_log(recovered_after=6 * S)
        self.assertEqual(e5.dropout_status(slow, e5.windows(slow['VISP']), MAIN, EVENTS, RECOVERY, DROP)[0], 'FAIL')
        self.assertEqual(e5.dropout_status(self.log, self.w, MAIN, EVENTS, dict(failure='x'), DROP)[0], 'FAIL')
        self.assertEqual(e5.dropout_status(self.log, self.w, None, EVENTS, RECOVERY, DROP)[0], 'NOT TESTED')
        short = fused_log(gap=1 * S)
        self.assertEqual(e5.dropout_status(short, e5.windows(short['VISP']), MAIN, EVENTS, RECOVERY, DROP)[0], 'FAIL')


class GroundTruthTests(unittest.TestCase):
    W = dict(steady=(40 * S, 160 * S), dropout=None)
    # applied trace: sim seconds = FCU seconds - 2
    APPLIED = [(t / 10 - 2, int(t / 10 * S), 0) for t in range(0, 2000)]

    def poses(self, drift_m_per_s=0.0):
        """VIO stream rows: sim time and the Gazebo pose in NED (east moves with the drift)."""
        rows = [dict(t=0.05, gt_ned=None)]
        for i in range(0, 1900):
            t = i / 10
            rows.append(dict(t=t, gt_ned=[7, 5 + drift_m_per_s * t, -0.2]))
        return rows

    def xkf1(self, offset=(0.0, 0.0), drift=0.0):
        return [(t, c, 100 + offset[0], 50 + offset[1] + drift * (t / S)) for t in range(30 * S, 170 * S, 250_000)
                for c in (0, 1)]

    def test_static_truth_and_estimate(self):
        status, problems, stats = e5.ground_truth_status(self.xkf1(), self.poses(), self.APPLIED, self.W)
        self.assertEqual((status, problems), ('PASS', []))
        self.assertLess(stats['max_m'], 1e-9)

    def test_drift_above_limit_fails(self):
        status, _, stats = e5.ground_truth_status(self.xkf1(drift=0.01), self.poses(), self.APPLIED, self.W)
        self.assertEqual(status, 'FAIL')
        self.assertGreater(stats['max_m'], 0.5)

    def test_matching_motion_passes(self):
        # GT east moves 0.01 m/s; the EKF east follows it.
        status, _, stats = e5.ground_truth_status(self.xkf1(drift=0.01), self.poses(0.01), self.APPLIED, self.W)
        self.assertEqual(status, 'PASS', stats)

    def test_no_extrapolation(self):
        short = self.poses()[:900]  # GT ends at sim 90 s, before the window end
        self.assertEqual(e5.ground_truth_status(self.xkf1(), short, self.APPLIED, self.W)[0], 'NOT TESTED')
        self.assertEqual(e5.ground_truth_status(self.xkf1(), [], self.APPLIED, self.W)[0], 'NOT TESTED')

    def test_interpolate(self):
        self.assertEqual(e5.interpolate([0, 10], [0, 100], 5), 50)
        self.assertEqual(e5.interpolate([0, 10], [0, 100], 10), 100)
        self.assertIsNone(e5.interpolate([0, 10], [0, 100], 11))
        self.assertIsNone(e5.interpolate([0, 10], [0, 100], -1))


class EgressTests(unittest.TestCase):
    def test_simulation_egress(self):
        summary = dict(heartbeat=5, armed_samples=0, fcu_egress=dict(MAVROS_TIMESYNC=4, SIM_SET_GPS_GLOBAL_ORIGIN=1,
                                                                    SIM_REQUEST_GPS_GLOBAL_ORIGIN=1))
        socket = {5760: 1, 5762: 0, 5763: 0}
        self.assertEqual(e5.egress_status(dict(main=summary, recovery=summary), [socket]), ('PASS', []))
        flight = dict(summary, fcu_egress=dict(summary['fcu_egress'], FLIGHT_REQUEST_HOME=1))
        self.assertEqual(e5.egress_status(dict(main=flight), [socket])[0], 'FAIL')
        armed = dict(summary, armed_samples=1)
        self.assertEqual(e5.egress_status(dict(main=armed), [socket])[0], 'FAIL')
        self.assertEqual(e5.egress_status(dict(main=None), [socket])[0], 'NOT TESTED')

    def test_run_id(self):
        self.assertEqual(e5.validate_run_id('20261212-e5a'), '20261212-e5a')
        with self.assertRaises(ValueError):
            e5.validate_run_id('20261212-e4a')


if __name__ == '__main__':
    unittest.main()
