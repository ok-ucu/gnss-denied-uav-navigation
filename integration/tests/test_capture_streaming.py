"""Streaming capture evidence and E2 cgroup snapshots. No ROS, Docker or simulator."""
import json
from pathlib import Path
import subprocess
import tempfile
import unittest

from vio_sensor_capture import BoundedRecords, RecordSink, STREAMED
from linux_gpu import run_source_runtime as runtime


class RecordSinkTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory(); self.addCleanup(temp.cleanup); self.dir = Path(temp.name)

    def test_whole_run_is_written_although_memory_keeps_a_short_window(self):
        sink = RecordSink(self.dir / 'imu.jsonl', period_s=.01)
        buffer = BoundedRecords(10, 'imu', rolling=True, sink=sink)
        for i in range(1000):
            buffer.append({'t': i * .001, 'f': (0.0, 0.0, -9.8)})
        self.assertEqual(len(buffer.snapshot()), 10)          # memory: last 10 only
        self.assertEqual(buffer.evicted, 990); self.assertEqual(buffer.dropped, 0)
        self.assertEqual(sink.close(), 1000)
        rows = [json.loads(line) for line in (self.dir / 'imu.jsonl').read_text().splitlines()]
        self.assertEqual([r['t'] for r in rows], [i * .001 for i in range(1000)])
        self.assertEqual(rows[0]['f'], [0.0, 0.0, -9.8])      # tuples serialize as before

    def test_existing_file_is_refused_and_failure_is_reported(self):
        (self.dir / 'clocks.jsonl').write_text('old\n')
        with self.assertRaises(FileExistsError):
            RecordSink(self.dir / 'clocks.jsonl')
        sink = RecordSink(self.dir / 'poses.jsonl', period_s=.01)
        sink.put({'t': 1.0, 'bad': object()})                  # not JSON serializable
        with self.assertRaisesRegex(RuntimeError, 'evidence sink'):
            sink.close()

    def test_buffer_without_sink_is_unchanged(self):
        buffer = BoundedRecords(3, rolling=True)
        for i in range(5):
            buffer.append(i)
        self.assertEqual(buffer.snapshot(), [2, 3, 4]); self.assertIsNone(buffer.sink)

    def test_capture_uses_the_module_json(self):
        # A local 'import json' anywhere in capture() made json unbound at its end
        # (UnboundLocalError on the rog 300 s E2 run).
        import vio_sensor_capture
        self.assertNotIn('json', vio_sensor_capture.capture.__code__.co_varnames)

    def test_streamed_kinds(self):
        self.assertEqual(STREAMED, ('imu', 'native_imu', 'poses', 'clocks'))


class CgroupSnapshotTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory(); self.addCleanup(temp.cleanup); self.dir = Path(temp.name)

    def test_snapshot_per_container_and_never_raises(self):
        calls = []
        def ok(cmd, **kw):
            calls.append(cmd); return subprocess.CompletedProcess(cmd, 0, '== memory.events\nmax 0\n', '')
        runtime.cgroup_snapshot(['phys', 'fcu'], self.dir, 'after-probe', run=ok)
        self.assertIn('max 0', (self.dir / 'cgroup-after-probe-phys.txt').read_text())
        self.assertEqual([c[2] for c in calls], ['phys', 'fcu'])
        self.assertIn('memory.events', calls[0][-1])
        def broken(cmd, **kw):
            raise subprocess.TimeoutExpired(cmd, 10)
        runtime.cgroup_snapshot(['phys'], self.dir, 'before-probe', run=broken)
        self.assertIn('snapshot failed', (self.dir / 'cgroup-before-probe-phys.txt').read_text())


class ComposeQuotaTests(unittest.TestCase):
    def test_e2_compose_quotas(self):
        text = (runtime.ROOT / 'linux_gpu/camera.compose.yaml').read_text()
        physics, fcu = text.split('\n  fcu:\n', 1)
        self.assertIn('cpus: 3.0', physics); self.assertIn('mem_limit: 4g', physics)
        self.assertIn('cpus: 1.0', fcu.split('\n  isolated:', 1)[0])


if __name__ == '__main__':
    unittest.main()
