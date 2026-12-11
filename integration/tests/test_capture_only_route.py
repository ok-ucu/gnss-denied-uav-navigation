"""AMD64-R1 E4 capture-only route. Offline: fake ROS and a local fake FCU socket.

The end-to-end case runs the real phase1_transport.main() with the capture-only
permit against the fake FCU of test_clock_only_route. No Docker, Gazebo, SITL,
VIO or MAVROS: it proves the admission and that nothing but the read-only
allowlist reaches the FCU.
"""
import json
import os
from pathlib import Path
import socket
import sys
import tempfile
import unittest
from unittest.mock import patch
import uuid

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from capture_only_route import CaptureOnlyRoute, PERMIT_NAME, SCOPE  # noqa: E402
import clock_only_route  # noqa: E402
from physics_clock_mapping import AppliedClockMapping  # noqa: E402
import phase1_transport  # noqa: E402
import test_clock_only_route as clock_tests  # noqa: E402

DIGEST = clock_tests.DIGEST


def make_run(tmp, **permit_override):
    run, identity = clock_tests.make_run(tmp)
    permit = json.loads((run / 'artifacts/clock_only_permit.json').read_text())
    (run / 'artifacts/clock_only_permit.json').unlink()
    permit.update(dict(scope=SCOPE), **permit_override)
    (run / 'artifacts' / PERMIT_NAME).write_text(json.dumps(permit))
    return run, identity


class RouteTests(unittest.TestCase):
    def test_route_admits_only_attested_firmware(self):
        with tempfile.TemporaryDirectory() as tmp:
            run, identity = make_run(tmp)
            route = CaptureOnlyRoute(run, run / 'artifacts' / PERMIT_NAME)
            self.assertFalse(route.vision)
            self.assertTrue(route.accepts_firmware(DIGEST))
            self.assertFalse(route.accepts_firmware('0' * 64))
            self.assertEqual(phase1_transport.prepared_firmware_digest(run, identity, route), DIGEST)
            AppliedClockMapping(identity['clock_epoch'], DIGEST, simulation_route=route)
            with self.assertRaises(ValueError):  # without the route amd64 capture stays closed
                phase1_transport.prepared_firmware_digest(run, identity, None)

    def test_permit_rejections(self):
        for override in (dict(scope=clock_only_route.SCOPE), dict(scope='gazebo-sitl-disarmed-vision'),
                         dict(run_id='other'), dict(vision_egress=True), dict(forwarding_enabled=True),
                         dict(live_identity='FAIL'), dict(firmware_sha256='0' * 64),
                         dict(fcu_exe_sha256='0' * 64), dict(fcu_container_id='short'),
                         dict(fcu_pid1_starttime='x')):
            with self.subTest(override=override), tempfile.TemporaryDirectory() as tmp:
                run, _ = make_run(tmp, **override)
                with self.assertRaises(ValueError):
                    CaptureOnlyRoute(run, run / 'artifacts' / PERMIT_NAME)

    def test_clock_only_permit_is_not_a_capture_permit(self):
        with tempfile.TemporaryDirectory() as tmp:
            run, _ = clock_tests.make_run(tmp)
            with self.assertRaises(ValueError):  # foreign path
                CaptureOnlyRoute(run, run / 'artifacts/clock_only_permit.json')
            (run / 'artifacts' / PERMIT_NAME).write_text((run / 'artifacts/clock_only_permit.json').read_text())
            with self.assertRaises(ValueError):  # clock-only scope
                CaptureOnlyRoute(run, run / 'artifacts' / PERMIT_NAME)

    def test_changed_firmware(self):
        with tempfile.TemporaryDirectory() as tmp:
            run, _ = make_run(tmp)
            (run / 'artifacts/arducopter').write_bytes(b'other')
            with self.assertRaises(ValueError):
                CaptureOnlyRoute(run, run / 'artifacts' / PERMIT_NAME)


class ArgumentTests(unittest.TestCase):
    def test_capture_only_excludes_forwarding_and_other_routes(self):
        for extra in (['--simulation-vision-permit', 'x'], ['--simulation-flight-plan', 'x'],
                      ['--clock-only-permit', 'x'], ['--initialize-capture-reference', str(uuid.uuid4())],
                      ['--fault-file', 'x']):
            argv = ['phase1_transport.py', '--run', 'unused', '--capture-only-permit', 'x'] + extra
            with self.subTest(extra=extra), patch('sys.argv', argv), \
                    patch.object(phase1_transport.socket, 'create_connection', side_effect=AssertionError('socket')), \
                    self.assertRaises(SystemExit):
                phase1_transport.main()


@unittest.skipUnless(socket.socket().connect_ex(('127.0.0.1', 5760)) != 0, 'port 5760 busy')
class EndToEndTests(unittest.TestCase):
    def test_capture_session_subscribes_vio_and_sends_no_vision(self):
        wire = clock_tests.load_codec()
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        run, _ = make_run(tmp.name)
        trace = run / 'evidence/applied.csv'
        trace.write_text('')
        fcu = clock_tests.FakeFcu(trace, wire)
        fcu.start()
        modules, node = clock_tests.fake_ros(lambda: fcu.source_ns)
        real_spec = phase1_transport.importlib.util.spec_from_file_location

        def spec(name, location, *a, **k):
            if str(location).startswith('/opt/integration/'):
                location = ROOT / str(location)[len('/opt/integration/'):]
            return real_spec(name, location, *a, **k)
        argv = ['phase1_transport.py', '--run', str(run), '--duration', '6', '--output-name', 'capture',
                '--capture-only-permit', str(run / 'artifacts' / PERMIT_NAME)]
        try:
            with patch.dict(sys.modules, modules), patch('sys.argv', argv), \
                    patch.dict(os.environ, {'PHASE1_GUARD_STATE_DIR': str(run / 'state')}), \
                    patch.object(phase1_transport.importlib.util, 'spec_from_file_location', spec):
                phase1_transport.main()
        finally:
            import stage_timing
            stage_timing._recorder = None
            fcu.stop.set()
            fcu.join(5)
        summary = json.loads((run / 'evidence/capture/summary.json').read_text())
        self.assertTrue(summary['clock_mapping_verified'], summary)
        self.assertEqual(summary['vision_sent_to_fcu'], 0)
        self.assertEqual(set(summary['fcu_egress']) - {'TIMESYNC_PROBE', 'PARAM_REQUEST_READ',
                                                       'REQUEST_MESSAGE_SYSTEM_TIME', 'MAVROS_TIMESYNC'}, set())
        self.assertNotIn('VISION_POSITION_ESTIMATE', fcu.received_kinds)
        self.assertIn('/vio/odom', node.subscriptions)  # the capture chain, unlike clock-only
        self.assertTrue((run / 'state/capture_reference.json').exists())
        self.assertFalse((run / 'evidence/capture/clock_only_result.json').exists())


if __name__ == '__main__':
    unittest.main()
