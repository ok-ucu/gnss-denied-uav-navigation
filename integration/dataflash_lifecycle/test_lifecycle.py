"""Process-level fixture tests. Set DATAFLASH_LIFECYCLE_FIXTURE to reuse the lab BIN.

Set DATAFLASH_LIFECYCLE_EVIDENCE to a new directory to retain each run's evidence.
"""
import json
import os
from pathlib import Path
import resource
import signal
import sys
import tempfile
import time
import unittest

from collect import collect
from writer import write_journal


def test_writer(mode, directory, source, journal_id):
    if mode == 'file_error':
        signal.signal(signal.SIGXFSZ, signal.SIG_IGN)
        resource.setrlimit(resource.RLIMIT_FSIZE, (100, 100))
    if mode == 'unfinished':
        (directory / 'journal.BIN').write_bytes(source.read_bytes())
        return 0
    if mode == 'hung':
        (directory / 'writer.pid').write_text(str(os.getpid()))
        time.sleep(60)
        return 1
    status = write_journal(directory, source, journal_id, synthetic_record=bytes(256) if mode == 'rejected' else None)
    if mode in ('identity_mismatch', 'size_mismatch', 'digest_mismatch', 'timeout_after_receipt'):
        path = directory / 'completion.json'
        receipt = json.loads(path.read_text())
        if mode == 'identity_mismatch':
            receipt['journal_id'] = 'different'
        elif mode == 'size_mismatch':
            receipt['bytes'] += 1
        elif mode == 'digest_mismatch':
            receipt['sha256'] = '0' * 64
        else:
            time.sleep(60)
            return 1
        path.write_text(json.dumps(receipt))
    return status


class LifecycleTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        evidence = os.environ.get('DATAFLASH_LIFECYCLE_EVIDENCE')
        fixture = os.environ.get('DATAFLASH_LIFECYCLE_FIXTURE')
        if evidence:
            cls.root = Path(evidence).resolve()
            cls.root.mkdir()
        else:
            temporary = tempfile.TemporaryDirectory()
            cls.addClassCleanup(temporary.cleanup)
            cls.root = Path(temporary.name)
        cls.source = cls.root / 'source.BIN'
        if fixture:
            cls.source.write_bytes(Path(fixture).read_bytes())
        else:
            # Keep the regression suite usable without the local lab archive.
            from test_e1_gate import build_log, expected, row
            parameters, _ = expected()
            cls.source.write_bytes(build_log(parameters, extra=row('TICK', 61_000_000)))

    def run_writer(self, mode, verdict, closed=False, *, source=None, timeout=5):
        result = collect(self.root / self._testMethodName, source or self.source,
                         timeout=timeout, writer=[sys.executable, '-B', __file__, mode])
        self.assertEqual(result['verdict'], verdict, result)
        self.assertIs(result['completion_verified'], closed, result)
        return result

    def test_successful_close(self):
        result = self.run_writer('normal', 'PASS', True)
        self.assertEqual(result['writer_exit'], 0)
        self.assertEqual(result['analysis']['checks']['log_no_drops'], 'PASS')

    def test_rejected_record_reported_out_of_band(self):
        result = self.run_writer('rejected', 'FAIL', True)
        notice = json.loads((self.root / self._testMethodName / 'stderr.log').read_text())
        self.assertEqual(notice['journal_id'], result['journal_id'])
        self.assertEqual(notice['stage'], 'record_rejected')
        self.assertEqual(result['analysis']['dropped_blocks'], 1)

    def test_file_write_error(self):
        result = self.run_writer('file_error', 'FAIL')
        self.assertEqual(result['writer_exit'], 1)
        directory = self.root / self._testMethodName
        self.assertEqual((directory / 'journal.BIN').stat().st_size, 100)
        self.assertFalse((directory / 'completion.json').exists())
        notice = json.loads((directory / 'stderr.log').read_text())
        self.assertEqual(notice['stage'], 'write')
        self.assertIn('File too large', notice['detail'])

    def test_exit_zero_without_receipt(self):
        result = self.run_writer('unfinished', 'NOT TESTED')
        self.assertEqual(result['writer_exit'], 0)
        self.assertIn('completion receipt missing', result['errors'])

    def test_hung_writer_killed_and_reaped(self):
        result = self.run_writer('hung', 'NOT TESTED', timeout=1)
        self.assertTrue(result['timed_out'])
        pid = int((self.root / self._testMethodName / 'writer.pid').read_text())
        with self.assertRaises(ProcessLookupError):
            os.kill(pid, 0)

    def test_timeout_even_after_receipt(self):
        result = self.run_writer('timeout_after_receipt', 'NOT TESTED', timeout=1)
        self.assertTrue(result['timed_out'])
        self.assertTrue((self.root / self._testMethodName / 'completion.json').is_file())

    def test_identity_mismatch(self):
        result = self.run_writer('identity_mismatch', 'FAIL')
        self.assertIn('journal identity or completion state mismatch', result['errors'])

    def test_size_mismatch(self):
        result = self.run_writer('size_mismatch', 'FAIL')
        self.assertIn('receipt size mismatch', result['errors'])

    def test_complete_file_with_positive_dp(self):
        result = self.run_writer('rejected', 'FAIL', True)
        checks = result['analysis']['checks']
        self.assertEqual(checks['log_parsed'], 'PASS')
        self.assertEqual(checks['log_no_drops'], 'FAIL')

    def test_incomplete_file_with_zero_dp(self):
        source = self.root / 'truncated-input.BIN'
        source.write_bytes(self.source.read_bytes()[:-1])
        result = self.run_writer('normal', 'FAIL', True, source=source)
        self.assertTrue(result['analysis']['stats']['truncated_tail'])
        self.assertEqual(result['analysis']['dropped_blocks'], 0)
        self.assertEqual(result['analysis']['checks']['log_parsed'], 'FAIL')

    def test_digest_mismatch(self):
        result = self.run_writer('digest_mismatch', 'FAIL')
        self.assertIn('receipt SHA-256 mismatch', result['errors'])


if __name__ == '__main__':
    if len(sys.argv) == 5:
        sys.exit(test_writer(sys.argv[1], Path(sys.argv[2]), Path(sys.argv[3]), sys.argv[4]))
    unittest.main()
