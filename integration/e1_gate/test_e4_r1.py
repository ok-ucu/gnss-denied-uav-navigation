"""Offline tests of the E4 capture-only criteria and the shared VIO session checks."""
from pathlib import Path
import sys
import tempfile
import unittest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))

import run_e4_r1 as e4  # noqa: E402
import vio_session  # noqa: E402

MS = 1_000_000


def capture(pairs=200, period_ns=100 * MS, start=10**12):
    """A clean main window: VIO publications, interlock odometry, mapping and both wire kinds."""
    odom, mapping, wire, publications, stream = [], [], [], [], []
    for i in range(pairs):
        acq = 30 * 10**9 + i * period_ns
        host = start + i * period_ns
        publications.append(dict(t=acq / 1e9))
        stream.append(dict(published=True, post_enqueue_age_sim_s=0.05))
        odom.append(dict(acquisition_ns=acq, callback_entry_host_ns=host))
        fcu = acq - 8 * MS
        mapping.append(dict(fcu_ns=fcu, acquisition_ns=acq, source_clock_ns=acq + 20 * MS, uncertainty_ns=1000,
                            approved_host_ns=host + 5 * MS, allowed_host_deadline_ns=host + 185 * MS))
        for kind in ('VISION_POSITION_ESTIMATE', 'VISION_SPEED_ESTIMATE'):
            wire.append(dict(message=dict(mavpackettype=kind, usec=fcu // 1000), valid_capture=True,
                             forwarded_to_fcu=False, arrival_host_ns=host + 7 * MS,
                             checked_host_ns=host + 8 * MS, deadline_host_ns=host + 185 * MS))
    summary = dict(mapped_pairs=pairs, vision_sent_to_fcu=0, armed_samples=0, heartbeat=40,
                   fcu_egress=dict(TIMESYNC_PROBE=5, PARAM_REQUEST_READ=3, REQUEST_MESSAGE_SYSTEM_TIME=4,
                                   MAVROS_TIMESYNC=6))
    return summary, odom, mapping, wire, publications, stream


SOCKET = {5760: 1, 5762: 0, 5763: 0}


class ChannelTests(unittest.TestCase):
    def test_clean_capture_passes(self):
        summary, odom, mapping, wire, publications, _ = capture()
        self.assertEqual(e4.channels_status(summary, odom, mapping, wire, publications, 60), ('PASS', []))

    def test_missing_publication_unordered_and_short_wire_fail(self):
        summary, odom, mapping, wire, publications, _ = capture()
        status, problems = e4.channels_status(summary, odom[:50] + odom[51:], mapping, wire, publications, 60)
        self.assertEqual(status, 'FAIL')
        self.assertIn('1 VIO publications never reached the interlock', problems)
        mapping[5]['fcu_ns'] = mapping[4]['fcu_ns']
        self.assertEqual(e4.channels_status(summary, odom, mapping, wire, publications, 60)[0], 'FAIL')
        summary, odom, mapping, wire, publications, _ = capture()
        speed_dropped = [w for w in wire if w['message']['mavpackettype'] == 'VISION_POSITION_ESTIMATE']
        self.assertEqual(e4.channels_status(summary, odom, mapping, speed_dropped, publications, 60)[0], 'FAIL')

    def test_too_few_pairs_and_missing_evidence(self):
        summary, odom, mapping, wire, publications, _ = capture(pairs=50)
        self.assertEqual(e4.channels_status(summary, odom, mapping, wire, publications, 60)[0], 'FAIL')
        self.assertEqual(e4.channels_status(None, odom, mapping, wire, publications, 60)[0], 'NOT TESTED')
        self.assertEqual(e4.channels_status(summary, None, mapping, wire, publications, 60)[0], 'NOT TESTED')


class FreshnessTests(unittest.TestCase):
    def test_limits(self):
        _, odom, mapping, _, _, stream = capture()
        status, problems, stats = e4.freshness_status(stream, mapping, odom)
        self.assertEqual((status, problems), ('PASS', []))
        self.assertEqual(stats['max_odom_gap_ns'], 100 * MS)
        stale = [dict(r, post_enqueue_age_sim_s=0.158) for r in stream]
        self.assertEqual(e4.freshness_status(stale, mapping, odom)[0], 'FAIL')
        late = [dict(r, source_clock_ns=r['acquisition_ns'] + 201 * MS) for r in mapping]
        self.assertEqual(e4.freshness_status(stream, late, odom)[0], 'FAIL')
        gap = odom[:100] + [dict(r, callback_entry_host_ns=r['callback_entry_host_ns'] + 501 * MS) for r in odom[100:]]
        self.assertEqual(e4.freshness_status(stream, mapping, gap)[0], 'FAIL')
        self.assertEqual(e4.freshness_status(None, mapping, odom)[0], 'NOT TESTED')


class DeadlineTests(unittest.TestCase):
    def test_original_permission_and_no_early_latch(self):
        _, _, mapping, wire, _, _ = capture()
        events = [(9, 'owner shutdown')]
        self.assertEqual(e4.deadline_status(mapping, wire, events), ('PASS', []))
        late = [dict(w) for w in wire]
        late[3]['checked_host_ns'] = late[3]['deadline_host_ns'] + 1
        self.assertEqual(e4.deadline_status(mapping, late, events)[0], 'FAIL')
        extended = [dict(w) for w in wire]
        extended[0]['deadline_host_ns'] += 1
        self.assertEqual(e4.deadline_status(mapping, extended, events)[0], 'FAIL')
        invalid = [dict(w) for w in wire]
        invalid[0]['valid_capture'] = False
        self.assertEqual(e4.deadline_status(mapping, invalid, events)[0], 'FAIL')
        early = [(5, 'clock lost/stalled'), (9, 'owner shutdown')]  # a silent lifecycle closure counts
        self.assertEqual(e4.deadline_status(mapping, wire, early)[0], 'FAIL')


class ResetTests(unittest.TestCase):
    RECORD = dict(start_host_ns=5000, end_host_ns=6000)
    MAPPING = [dict(approved_host_ns=4000)]
    # valid while the request is in flight (pre-reset data), invalid after the latch
    WIRE = [dict(valid_capture=True, arrival_host_ns=4000), dict(valid_capture=True, arrival_host_ns=5100),
            dict(valid_capture=False, arrival_host_ns=5600)]
    EVENTS = [(5500, 'ROS simulation clock reset'), (9000, 'owner shutdown')]

    def test_reset_latches_and_nothing_valid_after(self):
        self.assertEqual(e4.reset_status(self.MAPPING, self.EVENTS, self.WIRE, self.RECORD), ('PASS', []))
        late = self.WIRE + [dict(valid_capture=True, arrival_host_ns=5501)]
        self.assertEqual(e4.reset_status(self.MAPPING, self.EVENTS, late, self.RECORD)[0], 'FAIL')
        late_latch = [(7000, 'ROS simulation clock reset')]  # the completed reset bounds it as well
        after_end = self.WIRE + [dict(valid_capture=True, arrival_host_ns=6001)]
        self.assertEqual(e4.reset_status(self.MAPPING, late_latch, after_end, self.RECORD)[0], 'FAIL')
        shutdown = [(9000, 'owner shutdown')]
        self.assertEqual(e4.reset_status(self.MAPPING, shutdown, self.WIRE, self.RECORD)[0], 'FAIL')

    def test_precondition_missing_is_not_tested(self):
        early = [(3000, 'VIO availability watchdog')]
        self.assertEqual(e4.reset_status(self.MAPPING, early, self.WIRE, self.RECORD)[0], 'NOT TESTED')
        self.assertEqual(e4.reset_status([dict(approved_host_ns=5001)], self.EVENTS, self.WIRE, self.RECORD)[0],
                         'NOT TESTED')
        self.assertEqual(e4.reset_status(self.MAPPING, self.EVENTS, self.WIRE, dict(start_host_ns=1))[0], 'NOT TESTED')
        self.assertEqual(e4.reset_status(None, self.EVENTS, self.WIRE, self.RECORD)[0], 'NOT TESTED')

    def test_before_cutoff(self):
        rows = [dict(h=1), dict(h=5), dict(h=9)]
        self.assertEqual(e4.before(rows, 'h', 5), [dict(h=1)])
        self.assertEqual(e4.before(rows, 'h', None), rows)
        self.assertIsNone(e4.before(None, 'h', 5))


class EgressTests(unittest.TestCase):
    def test_zero_vision_egress(self):
        summary = capture()[0]
        summaries = dict(main=summary, reset=dict(summary))
        self.assertEqual(e4.egress_status(summaries, [[]], [SOCKET, SOCKET]), ('PASS', []))
        sent = dict(summaries, reset=dict(summary, vision_sent_to_fcu=1))
        self.assertEqual(e4.egress_status(sent, [[]], [SOCKET])[0], 'FAIL')
        extra = dict(summaries, main=dict(summary, fcu_egress=dict(summary['fcu_egress'], SIM_SET_GPS_GLOBAL_ORIGIN=1)))
        self.assertEqual(e4.egress_status(extra, [[]], [SOCKET])[0], 'FAIL')
        self.assertEqual(e4.egress_status(summaries, [[dict(forwarded_to_fcu=True)]], [SOCKET])[0], 'FAIL')
        self.assertEqual(e4.egress_status(summaries, [[]], [{5760: 1, 5762: 1, 5763: 0}])[0], 'FAIL')
        self.assertEqual(e4.egress_status(summaries, [[]], [None])[0], 'NOT TESTED')

    def test_disarmed(self):
        self.assertEqual(e4.disarmed_status(dict(main=dict(heartbeat=3), reset=dict(heartbeat=1))), 'PASS')
        self.assertEqual(e4.disarmed_status(dict(main=dict(heartbeat=3, armed_samples=1))), 'FAIL')
        self.assertEqual(e4.disarmed_status(dict(main=None)), 'NOT TESTED')


class SessionCheckTests(unittest.TestCase):
    PLAN = dict(volumes={vio_session.CONTROL: 'gnss-p1-control-x'})
    MANIFEST = dict(images=dict(physics='sha256:p'))

    def vio_row(self, run):
        return dict(Image='sha256:p', State=dict(Running=True),
                    HostConfig=dict(NetworkMode='container:phys'),
                    Mounts=[dict(Destination='/opt/integration', Type='bind', Source=str(vio_session.gate.INTEGRATION),
                                 RW=False),
                            dict(Destination='/run/integration', Type='bind', Source=str(run), RW=True),
                            dict(Destination='/opt/vio', Type='bind', Source=str(run / 'artifacts/vio'), RW=False),
                            dict(Destination=vio_session.CONTROL, Type='volume', Name='gnss-p1-control-x')])

    def test_vio_container(self):
        run = Path('/runs/r')
        row = self.vio_row(run)
        self.assertEqual(vio_session.check_vio(row, 'phys', self.PLAN, self.MANIFEST, run), [])
        bad = dict(row, HostConfig=dict(NetworkMode='bridge', DeviceRequests=[dict(Count=-1)]))
        self.assertEqual(len(vio_session.check_vio(bad, 'phys', self.PLAN, self.MANIFEST, run)), 2)
        extra = dict(row, Mounts=row['Mounts'] + [dict(Destination='/var/lib/phase1-guard', Type='volume')])
        self.assertTrue(vio_session.check_vio(extra, 'phys', self.PLAN, self.MANIFEST, run))
        writable = dict(row, Mounts=[dict(m, RW=True) if m['Destination'] == '/opt/vio' else m for m in row['Mounts']])
        self.assertTrue(vio_session.check_vio(writable, 'phys', self.PLAN, self.MANIFEST, run))

    def test_mount_errors(self):
        good = dict(mount_status='PASS', settled_snapshots=3, max_angles_deg=[0.2, 0.1], unexpected_commands=[])
        self.assertEqual(vio_session.mount_errors(good), [])
        self.assertTrue(vio_session.mount_errors(dict(good, max_angles_deg=[1.5])))
        self.assertTrue(vio_session.mount_errors(dict(good, mount_status='FAIL')))
        self.assertTrue(vio_session.mount_errors(None))

    def test_owned_manifest_maps_vio_to_physics(self):
        manifest = dict(images=dict(physics='a', fcu='b', transport='c'))
        self.assertEqual(vio_session.with_vio_image(manifest)['images']['vio'], 'a')
        self.assertNotIn('vio', manifest['images'])

    def test_applied_rows_ignore_incomplete_tail(self):
        text = '1.000000000,1,0,0.001,1000,0,77,833,1200\n2.0,1,0,0.001,2000,0,88,833,1200\n3.0,1,0'
        self.assertEqual(vio_session.applied_rows(text), [(1.0, 1000, 77), (2.0, 2000, 88)])

    def test_read_rows_missing_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertIsNone(vio_session.read_rows(Path(tmp) / 'none.jsonl'))
            (Path(tmp) / 'a.jsonl').write_text('{"a": 1}\n\n{"a": 2}\n')
            self.assertEqual(vio_session.read_rows(Path(tmp) / 'a.jsonl'), [dict(a=1), dict(a=2)])

    def test_latches_merge_transport_and_lifecycle_closures(self):
        with tempfile.TemporaryDirectory() as tmp:
            window = Path(tmp)
            self.assertIsNone(vio_session.latches(window))
            (window / 'events.jsonl').write_text('{"event": "latched_closed", "reason": "owner shutdown", '
                                                 '"host_ns": 900}\n{"event": "other", "host_ns": 1}\n')
            (window / 'stages.jsonl').write_text('{"stage": "lifecycle_block", "reason": "clock lost/stalled", '
                                                 '"host_ns": 500}\n{"stage": "lifecycle_block"}\nnot json lifecycle_block\n')
            self.assertEqual(vio_session.latches(window), [(500, 'clock lost/stalled'), (900, 'owner shutdown')])

    def test_run_id(self):
        self.assertEqual(e4.validate_run_id('20261212-e4a'), '20261212-e4a')
        with self.assertRaises(ValueError):
            e4.validate_run_id('20261212-e3a')


if __name__ == '__main__':
    unittest.main()
