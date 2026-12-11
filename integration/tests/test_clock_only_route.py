"""AMD64-R1 E3 clock-only route. Offline: fake ROS and a local fake FCU socket.

The end-to-end case runs the real phase1_transport.main() in clock-only mode
against a fake FCU on 127.0.0.1:5760 that writes applied anchors and answers
SYSTEM_TIME. No Docker, Gazebo, SITL or MAVROS.
"""
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import socket
import sys
import tempfile
import threading
import time
import types
import unittest
from unittest.mock import patch
import uuid

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import clock_only_route as route_module  # noqa: E402
from clock_only_route import ClockOnlyRoute, ClockProbe, SCOPE, validate_permit  # noqa: E402
from physics_clock_mapping import AppliedClockMapping  # noqa: E402
import phase1_transport  # noqa: E402

CODEC = ROOT / 'mavros_live_runs/20261108/mavlink_v20.py'
FIRMWARE = b'\x7fELF amd64 test firmware'
DIGEST = hashlib.sha256(FIRMWARE).hexdigest()


def make_run(tmp, **permit_override):
    run = Path(tmp) / 'run'
    (run / 'artifacts').mkdir(parents=True)
    (run / 'evidence').mkdir()
    (run / 'state').mkdir()
    (run / 'artifacts/arducopter').write_bytes(FIRMWARE)
    identity = dict(run_id='20261208-e3a', clock_epoch=str(uuid.uuid4()), reference_nonce=str(uuid.uuid4()),
                    firmware_sha256=DIGEST, runtime_admitted=False, execution_allowed=False,
                    forwarding_enabled=False)
    (run / 'artifacts/run_identity.json').write_text(json.dumps(identity))
    permit = dict(scope=SCOPE, run_id='20261208-e3a', firmware_sha256=DIGEST, fcu_exe_sha256=DIGEST,
                  fcu_container_id='f' * 64, fcu_pid1_starttime='777', live_identity='PASS',
                  vision_egress=False, forwarding_enabled=False)
    permit.update(permit_override)
    (run / 'artifacts/clock_only_permit.json').write_text(json.dumps(permit))
    return run, identity


class RouteTests(unittest.TestCase):
    def test_route_admits_only_attested_firmware(self):
        with tempfile.TemporaryDirectory() as tmp:
            run, identity = make_run(tmp)
            route = ClockOnlyRoute(run, run / 'artifacts/clock_only_permit.json')
            self.assertTrue(route.accepts_firmware(DIGEST))
            self.assertFalse(route.accepts_firmware('0' * 64))
            self.assertEqual(phase1_transport.prepared_firmware_digest(run, identity, route), DIGEST)
            AppliedClockMapping(identity['clock_epoch'], DIGEST, simulation_route=route)
            with self.assertRaises(ValueError):
                AppliedClockMapping(identity['clock_epoch'], '0' * 64, simulation_route=route)
            with self.assertRaises(ValueError):  # without the route amd64 stays closed
                phase1_transport.prepared_firmware_digest(run, identity, None)

    def test_permit_rejections(self):
        for override in (dict(scope='gazebo-sitl-disarmed-vision'), dict(run_id='other'),
                         dict(vision_egress=True), dict(forwarding_enabled=True), dict(live_identity='FAIL'),
                         dict(firmware_sha256='0' * 64), dict(fcu_exe_sha256='0' * 64),
                         dict(fcu_container_id='short'), dict(fcu_pid1_starttime='x')):
            with self.subTest(override=override), tempfile.TemporaryDirectory() as tmp:
                run, _ = make_run(tmp, **override)
                with self.assertRaises(ValueError):
                    ClockOnlyRoute(run, run / 'artifacts/clock_only_permit.json')

    def test_changed_firmware_and_foreign_permit_path(self):
        with tempfile.TemporaryDirectory() as tmp:
            run, _ = make_run(tmp)
            other = Path(tmp) / 'permit.json'
            other.write_text((run / 'artifacts/clock_only_permit.json').read_text())
            with self.assertRaises(ValueError):
                ClockOnlyRoute(run, other)
            (run / 'artifacts/arducopter').write_bytes(b'changed')
            with self.assertRaises(ValueError):
                ClockOnlyRoute(run, run / 'artifacts/clock_only_permit.json')

    def test_validate_permit_is_pure(self):
        permit = dict(scope=SCOPE, run_id='r', firmware_sha256=DIGEST, fcu_exe_sha256=DIGEST,
                      fcu_container_id='f' * 64, fcu_pid1_starttime='1', live_identity='PASS',
                      vision_egress=False, forwarding_enabled=False)
        self.assertEqual(validate_permit(permit, dict(run_id='r', firmware_sha256=DIGEST), DIGEST), DIGEST)


class ProbeTests(unittest.TestCase):
    def mapping(self, anchors=10, checks=10):
        mapping = AppliedClockMapping('epoch', '047e4fbe21de2f88eba6c453e8aa3091ffd4b89b2b5568544f16cbf4c38d5970')
        for i in range(anchors):
            mapping.feed(1_000_000_000 + i * 20_000_000, 2_000_000_000 + i * 20_000_000,
                         10_000_000_000 + i * 20_000_000, parsed_no_time_sync=1, use_time_sync=0)
        mapping.remote_checks = checks
        mapping.verified = len(mapping.anchors) >= 3 and checks >= 10
        return mapping

    def test_accepts_bracketed_labels_within_budget(self):
        rows = []
        mapping = self.mapping()
        probe = ClockProbe(mapping, lambda **r: rows.append(r), period_ns=0)
        newest_host = mapping.anchors[-1]['host_ns']
        probe.label(1_000_000_000 + 30_000_000, newest_host)
        probe.label(1_000_000_000 + 60_000_000, newest_host)
        probe.drain(newest_host + 50_000_000)
        self.assertEqual(probe.stats['accepted'], 2)
        self.assertLessEqual(probe.stats['max_uncertainty_ns'], 20_000_000)
        self.assertEqual(probe.stats['max_anchor_age_ns'], 50_000_000)

    def test_never_extrapolates_and_expires_stale(self):
        rows = []
        mapping = self.mapping()
        probe = ClockProbe(mapping, lambda **r: rows.append(r), period_ns=0)
        future = mapping.anchors[-1]['source_ns'] + 1
        host = mapping.anchors[-1]['host_ns']
        probe.label(future, host)
        probe.drain(host + 10_000_000)
        self.assertEqual((probe.stats['accepted'], len(probe.pending)), (0, 1))
        probe.drain(host + 300_000_000)
        self.assertEqual((probe.stats['stale'], len(probe.pending)), (1, 0))

    def test_old_anchor_is_refused_as_not_fresh(self):
        mapping = self.mapping()
        probe = ClockProbe(mapping, lambda **r: None, period_ns=0, max_wait_ns=10**12)
        host = mapping.anchors[-1]['host_ns']
        probe.label(1_000_000_000 + 30_000_000, host)
        probe.drain(host + 250_000_000)
        self.assertEqual((probe.stats['refused'], probe.stats['accepted']), (1, 0))

    def test_unverified_mapping_maps_nothing(self):
        mapping = self.mapping(checks=3)
        probe = ClockProbe(mapping, lambda **r: None, period_ns=0)
        probe.label(1_000_000_000 + 30_000_000, 0)
        probe.drain(mapping.anchors[-1]['host_ns'])
        self.assertEqual((probe.stats['accepted'], probe.stats['unverified'], len(probe.pending)), (0, 1, 0))

    def test_label_rate_limit(self):
        probe = ClockProbe(self.mapping(), lambda **r: None, period_ns=100)
        probe.label(1, 1000)
        probe.label(2, 1050)
        probe.label(3, 1100)
        self.assertEqual(probe.stats['labels'], 2)


class ArgumentTests(unittest.TestCase):
    def test_clock_only_excludes_vision_and_capture(self):
        for extra in (['--simulation-vision-permit', 'x'], ['--initialize-capture-reference', str(uuid.uuid4())],
                      ['--fault-file', 'x'], ['--simulation-flight-plan', 'x']):
            argv = ['phase1_transport.py', '--run', 'unused', '--clock-only-permit', 'x'] + extra
            with self.subTest(extra=extra), patch('sys.argv', argv), \
                    patch.object(phase1_transport.socket, 'create_connection', side_effect=AssertionError('socket')), \
                    self.assertRaises(SystemExit):
                phase1_transport.main()

    def test_anchor_offset_requires_clock_only(self):
        argv = ['phase1_transport.py', '--run', 'unused', '--anchor-start-offset', '10']
        with patch('sys.argv', argv), \
                patch.object(phase1_transport.socket, 'create_connection', side_effect=AssertionError('socket')), \
                self.assertRaises(SystemExit):
            phase1_transport.main()


# --------------------------------------------------------------------------- end to end

def fake_ros(clock_source):
    """Minimal rclpy/message stand-ins. spin_once delivers the current /clock."""
    modules = {}

    class Msg:
        def __init__(self, *a, **k):
            pass

    class Node:
        def __init__(self):
            self.clock_cb = None
            self.subscriptions = []

        def create_publisher(self, *_a, **_k):
            return types.SimpleNamespace(publish=lambda *_: None, get_subscription_count=lambda: 0)

        def create_subscription(self, kind, topic, callback, *_a):
            self.subscriptions.append(topic)
            if topic == '/clock':
                self.clock_cb = callback

        def destroy_node(self):
            pass

    node = Node()

    def spin_once(_node, timeout_sec=0):
        ns = clock_source()
        if ns is not None and node.clock_cb:
            node.clock_cb(types.SimpleNamespace(clock=types.SimpleNamespace(sec=ns // 10**9, nanosec=ns % 10**9)))
        time.sleep(timeout_sec)

    rclpy = types.ModuleType('rclpy')
    rclpy.init = lambda: None
    rclpy.shutdown = lambda: None
    rclpy.create_node = lambda name: node
    rclpy.spin_once = spin_once
    modules['rclpy'] = rclpy
    modules['rclpy.parameter'] = types.SimpleNamespace(Parameter=Msg)
    modules['rclpy.qos'] = types.SimpleNamespace(qos_profile_sensor_data=None, QoSProfile=Msg,
                                                 ReliabilityPolicy=types.SimpleNamespace(BEST_EFFORT=0))
    for name, classes in (('nav_msgs.msg', ['Odometry']), ('std_msgs.msg', ['String']),
                          ('rosgraph_msgs.msg', ['Clock']),
                          ('geometry_msgs.msg', ['PoseWithCovarianceStamped', 'TwistWithCovarianceStamped']),
                          ('mavros_msgs.msg', ['TimesyncStatus'])):
        modules[name] = types.SimpleNamespace(**{c: Msg for c in classes})
    for package in ('nav_msgs', 'std_msgs', 'rosgraph_msgs', 'geometry_msgs', 'mavros_msgs'):
        modules[package] = types.ModuleType(package)
    return modules, node


class FakeFcu(threading.Thread):
    """Applied anchors every 20 ms plus HEARTBEAT and SYSTEM_TIME on TCP 5760."""

    def __init__(self, trace, wire, reset_after_s=None):
        super().__init__(daemon=True)
        self.trace, self.wire = trace, wire
        self.reset_after_s = reset_after_s
        self.server = socket.create_server(('127.0.0.1', 5760))
        self.server.settimeout(5)
        self.stop = threading.Event()
        self.start_ns = time.monotonic_ns()
        self.source_ns = None
        self.received_kinds = []
        self.reset_offset = None

    def now_model_ns(self):
        return (time.monotonic_ns() - self.start_ns) // 20_000_000 * 20_000_000 + 20_000_000

    def run(self):
        conn, _ = self.server.accept()
        conn.settimeout(0.005)
        enc = self.wire.MAVLink(None, srcSystem=1, srcComponent=1)
        dec = self.wire.MAVLink(None)
        dec.robust_parsing = True
        last_model = last_hb = 0
        shift = 0
        with conn, self.trace.open('a') as trace:
            while not self.stop.is_set():
                model = self.now_model_ns() - shift
                elapsed = (time.monotonic_ns() - self.start_ns) / 1e9
                if self.reset_after_s and elapsed > self.reset_after_s and not shift:
                    trace.flush()
                    self.reset_offset = self.trace.stat().st_size
                    shift = model - 20_000_000   # physics clock restarts near zero
                    model = self.now_model_ns() - shift
                    last_model = 0
                # One row per 20 ms physics step, even after a scheduling stall of this
                # thread (a real JSON backend never skips a step; a skipped one reads as
                # an unbounded applied interval and made the test flaky under load).
                step = model if not last_model else min(model, last_model + 20_000_000)
                while step <= model and step > last_model:
                    produced = time.monotonic_ns()
                    trace.write('%.9f,1,0,0.001,%d,0,%d,833,1200\n' % (step / 1e9, step // 1000, produced))
                    last_model = step
                    self.source_ns = step
                    step += 20_000_000
                trace.flush()
                if time.monotonic_ns() - last_hb > 200_000_000:
                    conn.sendall(self.wire.MAVLink_heartbeat_message(2, 3, 0, 0, 3, 3).pack(enc))
                    last_hb = time.monotonic_ns()
                try:
                    data = conn.recv(4096)
                except (socket.timeout, BlockingIOError):
                    continue
                if not data:
                    break
                for msg in dec.parse_buffer(data) or []:
                    self.received_kinds.append(msg.get_type())
                    if msg.get_type() == 'COMMAND_LONG' and msg.command == 512 and msg.param1 == 2:
                        boot_ms = last_model // 1_000_000
                        conn.sendall(self.wire.MAVLink_system_time_message(0, boot_ms).pack(enc))
        self.server.close()


def load_codec():
    spec = importlib.util.spec_from_file_location('wire_test', CODEC)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@unittest.skipUnless(socket.socket().connect_ex(('127.0.0.1', 5760)) != 0, 'port 5760 busy')
class EndToEndTests(unittest.TestCase):
    def run_transport(self, duration, reset_after_s=None, history=None, use_offset=False):
        wire = load_codec()
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        run, _ = make_run(tmp.name)
        trace = run / 'evidence/applied.csv'
        trace.write_text(history or '')
        fcu = FakeFcu(trace, wire, reset_after_s)
        fcu.start()
        modules, node = fake_ros(lambda: fcu.source_ns)
        real_spec = importlib.util.spec_from_file_location

        def spec(name, location, *a, **k):
            if str(location).startswith('/opt/integration/'):
                location = ROOT / str(location)[len('/opt/integration/'):]
            return real_spec(name, location, *a, **k)
        argv = ['phase1_transport.py', '--run', str(run), '--duration', str(duration),
                '--output-name', 'clock', '--clock-only-permit', str(run / 'artifacts/clock_only_permit.json')]
        if use_offset:
            argv += ['--anchor-start-offset', str(len((history or '').encode()))]
        try:
            with patch.dict(sys.modules, modules), patch('sys.argv', argv), \
                    patch.dict(os.environ, {'PHASE1_GUARD_STATE_DIR': str(run / 'state')}), \
                    patch.object(phase1_transport.importlib.util, 'spec_from_file_location', spec):
                phase1_transport.main()
        finally:
            import stage_timing
            stage_timing._recorder = None  # one profile per process in production
            fcu.stop.set()
            fcu.join(5)
        result = json.loads((run / 'evidence/clock/clock_only_result.json').read_text())
        return result, fcu, node, run

    def test_clock_only_session_verifies_and_sends_no_vision(self):
        result, fcu, node, _ = self.run_transport(4)
        self.assertTrue(result['clock_mapping_verified'], result)
        self.assertFalse(result['clock_latched'], result)
        self.assertGreaterEqual(result['anchors_validated'], 3)
        self.assertGreaterEqual(result['fcu_brackets'], 10)
        probe = result['probe']
        self.assertGreater(probe['accepted'], 0)
        self.assertLessEqual(probe['stale'] + probe['refused'], max(1, 0.02 * probe['labels']), probe)
        self.assertLessEqual(result['probe']['max_uncertainty_ns'], 20_000_000)
        self.assertLessEqual(result['probe']['max_anchor_age_ns'], 200_000_000)
        self.assertEqual(result['vision_sent_to_fcu'], 0)
        self.assertEqual(set(result['fcu_egress']) - {'TIMESYNC_PROBE', 'PARAM_REQUEST_READ',
                                                      'REQUEST_MESSAGE_SYSTEM_TIME', 'MAVROS_TIMESYNC'}, set())
        self.assertNotIn('VISION_POSITION_ESTIMATE', fcu.received_kinds)
        self.assertNotIn('/vio/odom', node.subscriptions)
        self.assertEqual(result['armed_samples'], 0)

    def test_reset_latches_mapping(self):
        result, fcu, _, run = self.run_transport(5, reset_after_s=3)
        self.assertTrue(result['clock_latched'], result)
        self.assertIn('reset', result['mapping_reason'])
        self.assertIsNotNone(fcu.reset_offset)

    HISTORY = ''.join('%.9f,1,0,0.001,%d,0,%d,833,1200\n' % (100 + i * 0.02, (100 + i * 0.02) * 1e6, i)
                      for i in range(50))

    def test_fresh_anchors_after_reset_reverify(self):
        result, _, _, _ = self.run_transport(4, history=self.HISTORY, use_offset=True)
        self.assertTrue(result['clock_mapping_verified'], result)
        self.assertFalse(result['clock_latched'], result)

    def test_pre_reset_history_without_offset_latches(self):
        result, _, _, _ = self.run_transport(3, history=self.HISTORY)
        self.assertTrue(result['clock_latched'], result)
        self.assertFalse(result['clock_mapping_verified'])


if __name__ == '__main__':
    unittest.main()
