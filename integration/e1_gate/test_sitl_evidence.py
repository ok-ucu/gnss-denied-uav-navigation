"""Offline tests for SITL evidence readers."""
from pathlib import Path
import tempfile
import unittest

import sitl_evidence
from test_e1_gate import build_log, row

FCU_ID = 'f' * 64
TARGET_US = 50_000_000


class Helpers(unittest.TestCase):
    def test_trace_target_is_first_complete_row_at_or_after_checks_end(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'applied.csv'
            self.assertIsNone(sitl_evidence.trace_target_us(path, 0))
            path.write_bytes(trace_row(900, 40_000_000) + b'garbage\n' + trace_row(1000, 50_000_000) +
                             trace_row(1100, 51_000_000) + trace_row(2000, 60_000_000)[:-1])
            self.assertEqual(sitl_evidence.trace_target_us(path, 1000), 50_000_000)
            self.assertEqual(sitl_evidence.trace_target_us(path, 1001), 51_000_000)
            # The last row has no newline yet: it is still being written.
            self.assertIsNone(sitl_evidence.trace_target_us(path, 1500))

    def test_attest_requires_every_sign_of_sigterm_exit(self):
        good = {'Id': FCU_ID, 'State': dict(ExitCode=0, OOMKilled=False, Running=False, Pid=0)}
        coverage = dict(status='PASS', target_time_us=TARGET_US)
        kw = dict(grace_s=30, stop_exit=0, checks_ended_ns=1)
        drained = 'x\nLogger drained on exit: 512 bytes\nExitting\n'
        self.assertEqual(sitl_evidence.attest(good, drained, coverage, **kw)['stop'], 'GRACEFUL')
        # Firmware without the drain patch: the log tail is not completed on SIGTERM.
        self.assertEqual(sitl_evidence.attest(good, 'x\nExitting\n', coverage, **kw)['stop'], 'NOT GRACEFUL')
        killed = dict(good, State=dict(good['State'], ExitCode=137))
        self.assertEqual(sitl_evidence.attest(killed, 'Exitting', coverage, **kw)['stop'], 'NOT GRACEFUL')
        self.assertEqual(sitl_evidence.attest(good, '', coverage, **kw)['stop'], 'NOT GRACEFUL')
        self.assertEqual(sitl_evidence.attest(good, 'Exitting', coverage, **dict(kw, stop_exit=1))['stop'],
                         'NOT GRACEFUL')
        self.assertEqual(sitl_evidence.attest({}, 'Exitting', coverage, **kw)['stop'], 'NOT GRACEFUL')

    def test_rejects_error_prefixed_or_unordered_drain_markers(self):
        good = {'Id': FCU_ID, 'State': dict(ExitCode=0, OOMKilled=False, Running=False, Pid=0)}
        coverage = dict(status='PASS', target_time_us=TARGET_US)
        for text in ('Failed: Logger drained on exit: 0 bytes\nExitting\n',
                     'Exitting\nLogger drained on exit: 512 bytes\n',
                     'Logger drained on exit: NaN bytes\nExitting\n',
                     'Logger drained on exit: 512 bytes\nExitting\nExitting\n'):
            with self.subTest(text=text):
                report = sitl_evidence.attest(good, text, coverage, grace_s=30,
                                              stop_exit=0, checks_ended_ns=1)
                self.assertEqual(report['stop'], 'NOT GRACEFUL')

    def test_log_snapshot_retains_truncated_tail(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / '00000001.BIN'
            path.write_bytes(build_log({'VISO_TYPE': 1.0}, extra=row('DSF', 61_000_000, 1))
                             + row('TICK', 62_000_000)[:5])
            result = sitl_evidence.log_tail(sitl_evidence.single_log(tmp))
            self.assertTrue(result['truncated_tail'])
            self.assertEqual(result['last_complete_time_us'], 61_000_000)
            self.assertEqual(result['last_dsf_time_us'], 61_000_000)
            (Path(tmp) / '00000002.bin').touch()
            with self.assertRaises(ValueError):
                sitl_evidence.single_log(tmp)


def trace_row(host_ns, micros):
    """One applied.csv row as written by instrumentation.patch (9 fields)."""
    return b'%.9f,0,1,0.001,%d,%d,%d,1000,1000.0\n' % (micros / 1e6, micros, micros, host_ns)
