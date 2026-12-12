"""Opt-in CPU pinning of flight containers (audit P10 option B): parsing and override text."""
import unittest

import run_simulated_flight as rsf


class CpusetTests(unittest.TestCase):
    def test_off_by_default(self):
        self.assertEqual(rsf.parse_cpusets(None, 16), {})
        self.assertEqual(rsf.parse_cpusets([], 16), {})

    def test_valid_lists_and_override(self):
        got = rsf.parse_cpusets(['vio=8-11', 'physics=0-5,12'], 16)
        self.assertEqual(got, {'vio': '8-11', 'physics': '0-5,12'})
        self.assertEqual(rsf.cpuset_override(got),
                         'services:\n  physics:\n    cpuset: "0-5,12"\n  vio:\n    cpuset: "8-11"\n')

    def test_invalid_values_are_refused(self):
        for bad in (['vio'], ['gpu=1'], ['vio=1', 'vio=2'], ['vio=a-b'], ['vio=3-1'], ['vio=0-16'], ['vio=1,,2']):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                rsf.parse_cpusets(bad, 16)


    def test_vio_quota_for_the_pi5_envelope(self):
        self.assertEqual(rsf.PI5_VIO_CPUS, 4.0)   # a quota does not emulate a slower core
        self.assertEqual(rsf.cpuset_override({'vio': '16-19'}, 2.2),
                         'services:\n  vio:\n    cpuset: "16-19"\n    cpu_quota: 22000\n')
        self.assertEqual(rsf.cpuset_override({}, 1.0), 'services:\n  vio:\n    cpu_quota: 10000\n')
        self.assertIsNone(rsf.validate_vio_cpus(None))
        for bad in (0.1, 4.5):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                rsf.validate_vio_cpus(bad)


if __name__ == '__main__':
    unittest.main()
