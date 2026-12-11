"""Offline tests of gate_networks: which networks may be pruned, evidence, capacity probe."""
from datetime import datetime, timezone
import json
from pathlib import Path
import sys
import tempfile
import unittest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import gate_networks as gn  # noqa: E402

NOW = datetime(2026, 12, 11, 18, 0, tzinfo=timezone.utc)


class FakeDocker:
    """Records docker calls; `create_limit` networks can be created before the pool runs out."""

    def __init__(self, create_limit=99, rm_fails=()):
        self.calls, self.networks = [], set()
        self.create_limit, self.rm_fails = create_limit, set(rm_fails)

    def __call__(self, args):
        self.calls.append(list(args))
        if args[:2] == ['network', 'create']:
            if len(self.networks) >= self.create_limit:
                return 1, '', 'Error response from daemon: all predefined address pools have been fully subnetted'
            self.networks.add(args[-1])
            return 0, 'id\n', ''
        if args[:2] == ['network', 'rm']:
            if args[2] in self.rm_fails:
                return 1, '', 'error'
            self.networks.discard(args[2])
            return 0, args[2] + '\n', ''
        return 0, '', ''


ROWS = [
    dict(Name='gnss-gpu-20261211-e2d', Containers={}),
    dict(Name='gnss-p1-integrated-20261119-882cdisarmed192839', Containers={}),
    dict(Name='gnss-p1-integrated-20261211-e4a', Containers={'a' * 64: {'Name': 'gnss-p1-fcu-20261211-e4a'}}),
    dict(Name='gnss-something-else', Containers={}),
    dict(Name='gnss-capacity-probe-1-0', Containers={}),
    dict(Name='vazon_default', Containers={}),
]


class ClassifyTests(unittest.TestCase):
    def test_only_unused_gate_networks_are_removable(self):
        removable, kept = gn.classify(ROWS)
        self.assertEqual(removable, ['gnss-gpu-20261211-e2d', 'gnss-p1-integrated-20261119-882cdisarmed192839'])
        reasons = dict(kept)
        self.assertIn('in use', reasons['gnss-p1-integrated-20261211-e4a'])
        for foreign in ('gnss-something-else', 'gnss-capacity-probe-1-0', 'vazon_default'):
            self.assertEqual(reasons[foreign], 'not a gate network')

    def test_pattern_rejects_lookalikes(self):
        for name in ('gnss-gpu-2026121-e2a', 'gnss-gpu-20261211-E2A', 'gnss-gpu-20261211-e2a;rm',
                     'xgnss-gpu-20261211-e2a', 'gnss-p1-fcu-20261211-e4a'):
            self.assertIsNone(gn.PATTERN.fullmatch(name), name)


class PruneTests(unittest.TestCase):
    def test_writes_evidence_then_removes_only_removable(self):
        fake = FakeDocker()
        with tempfile.TemporaryDirectory() as tmp:
            path, record = gn.prune(ROWS, fake, Path(tmp), NOW)
            saved = json.loads(path.read_text())
        removed = [c[2] for c in fake.calls if c[:2] == ['network', 'rm']]
        self.assertEqual(removed, ['gnss-gpu-20261211-e2d', 'gnss-p1-integrated-20261119-882cdisarmed192839'])
        self.assertEqual(saved['results'], {n: 'removed' for n in removed})
        self.assertEqual([r['Name'] for r in saved['inspect']], ['gnss-gpu-20261211-e2d',
                                                                'gnss-p1-integrated-20261119-882cdisarmed192839'])
        self.assertEqual(path.name, '20261211T180000Z.json')

    def test_failed_removal_is_recorded(self):
        fake = FakeDocker(rm_fails={'gnss-gpu-20261211-e2d'})
        with tempfile.TemporaryDirectory() as tmp:
            _, record = gn.prune(ROWS, fake, Path(tmp), NOW)
        self.assertTrue(record['results']['gnss-gpu-20261211-e2d'].startswith('failed'))

    def test_record_is_never_overwritten(self):
        with tempfile.TemporaryDirectory() as tmp:
            gn.prune(ROWS, FakeDocker(), Path(tmp), NOW)
            with self.assertRaises(FileExistsError):
                gn.prune(ROWS, FakeDocker(), Path(tmp), NOW)


class CapacityTests(unittest.TestCase):
    def test_enough_capacity_leaves_nothing_behind(self):
        fake = FakeDocker()
        ok, detail = gn.check_capacity(5, fake, pid=7)
        self.assertTrue(ok, detail)
        self.assertEqual(fake.networks, set())
        created = [c[-1] for c in fake.calls if c[:2] == ['network', 'create']]
        self.assertEqual(created, ['gnss-capacity-probe-7-%d' % i for i in range(5)])
        self.assertTrue(all('--internal' in c for c in fake.calls if c[:2] == ['network', 'create']))

    def test_exhausted_pool_is_reported_and_cleaned_up(self):
        fake = FakeDocker(create_limit=3)
        ok, detail = gn.check_capacity(5, fake, pid=7)
        self.assertFalse(ok)
        self.assertIn('only 3 of 5', detail)
        self.assertIn('fully subnetted', detail)
        self.assertEqual(fake.networks, set())

    def test_probe_network_not_removed_is_a_problem(self):
        fake = FakeDocker(rm_fails={'gnss-capacity-probe-7-0'})
        ok, detail = gn.check_capacity(2, fake, pid=7)
        self.assertFalse(ok)
        self.assertIn('not removed', detail)


class GateRowsTests(unittest.TestCase):
    def test_no_networks_means_no_inspect(self):
        calls = []

        def run(args):
            calls.append(args)
            return 0, '\n', ''
        self.assertEqual(gn.gate_rows(run), [])
        self.assertEqual(len(calls), 1)

    def test_docker_failure_raises(self):
        with self.assertRaises(RuntimeError):
            gn.gate_rows(lambda args: (1, '', 'daemon down'))


if __name__ == '__main__':
    unittest.main()
