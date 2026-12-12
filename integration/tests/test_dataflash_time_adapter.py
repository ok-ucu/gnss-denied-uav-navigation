"""DataFlash FCU boot time -> host monotonic adapter.

Same cases as the former pytest module; plain unittest so the project's
`unittest discover` actually runs them (pytest-style functions were never collected).
"""
import csv
import importlib.util
from pathlib import Path
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location(
    "dataflash_time_adapter",
    ROOT / "dataflash_time_adapter.py"
)
adapter = importlib.util.module_from_spec(spec)
spec.loader.exec_module(adapter)


def model():
    return {
        "verified_same_session": True,
        "source_clock": "FCU_BOOT_TIME_US",
        "target_clock": "HOST_MONOTONIC_NS",
        "a_ns": 1000000000,
        "b_ns_per_s": 1000,
        "t0_ap_ns": 1000000000,
    }


class DataflashTimeAdapterTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.tmp_path = Path(temp.name)

    def test_reject_unverified_model(self):
        m = model()
        m["verified_same_session"] = False
        with self.assertRaises(ValueError):
            adapter.validate_model(m)

    def test_reject_wrong_clock_domain(self):
        m = model()
        m["target_clock"] = "UNIX_NS"
        with self.assertRaises(ValueError):
            adapter.validate_model(m)

    def test_convert_timestamp(self):
        m = model()
        self.assertEqual(adapter.convert_time(1000000, m), 2000000000)
        self.assertEqual(adapter.convert_time(2000000, m), 3000001000)

    def test_convert_csv(self):
        source = self.tmp_path / "gps.csv"
        output = self.tmp_path / "gps_synced.csv"
        with source.open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["time_boot_us", "lat_deg"])
            writer.writerow([1000000, 50.0])
            writer.writerow([2000000, 50.1])
        self.assertEqual(adapter.convert_csv(source, output, model()), 2)
        with output.open() as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(int(rows[0]["time_host_ns"]), 2000000000)
        self.assertEqual(int(rows[1]["time_host_ns"]), 3000001000)

    def test_missing_timestamp_column(self):
        source = self.tmp_path / "gps.csv"
        source.write_text("lat_deg\n50.0\n")
        with self.assertRaises(ValueError):
            adapter.convert_csv(source, self.tmp_path / "out.csv", model())


if __name__ == '__main__':
    unittest.main()
