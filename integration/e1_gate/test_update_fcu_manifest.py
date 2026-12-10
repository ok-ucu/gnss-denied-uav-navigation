"""Offline tests for update_fcu_manifest.py."""
import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest

import update_fcu_manifest as tool

MANIFEST = Path(__file__).resolve().parent / 'AMD64_R1_MANIFEST.json'


def candidate(**override):
    m = json.loads(MANIFEST.read_text())
    data = dict(images=dict(m['images'], fcu='sha256:' + 'c' * 64), firmware_sha256='d' * 64,
                overlay_sha256=m['overlay']['binary_sha256'])
    data.update(override)
    return data


class UpdateFcuManifest(unittest.TestCase):
    def test_changes_only_fcu_image_firmware_and_retires_the_old_image(self):
        text = MANIFEST.read_text()
        old = json.loads(text)
        new_text = tool.updated(text, candidate())
        new = json.loads(new_text)
        self.assertEqual(new['images']['fcu'], 'sha256:' + 'c' * 64)
        self.assertEqual(new['firmware']['sha256'], 'd' * 64)
        self.assertIn(old['images']['fcu'], new['retired_images'])
        for key in ('images', 'firmware', 'retired_images'):
            old.pop(key), new.pop(key)
        self.assertEqual(new, old)
        changed = [line for line in new_text.splitlines() if line not in text.splitlines()]
        self.assertEqual(len(changed), 3, changed)

    def test_refuses_a_candidate_that_does_not_fit(self):
        m = json.loads(MANIFEST.read_text())
        for bad in (dict(images=dict(m['images'], fcu='sha256:' + 'c' * 64, physics='sha256:' + 'e' * 64)),
                    dict(images=dict(m['images'], fcu='sha256:' + 'c' * 64, transport='sha256:' + 'e' * 64)),
                    dict(overlay_sha256='0' * 64),
                    dict(images=dict(m['images'], fcu='gnss-fcu:latest')),
                    dict(firmware_sha256='short'),
                    dict(images=dict(m['images'])),
                    dict(firmware_sha256=m['firmware']['sha256']),
                    dict(images=dict(m['images'], fcu=next(iter(m['retired_images']))))):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                tool.updated(MANIFEST.read_text(), candidate(**bad))

    def test_cli_writes_the_manifest_copy(self):
        with tempfile.TemporaryDirectory() as tmp:
            path, cand = Path(tmp) / 'm.json', Path(tmp) / 'c.json'
            path.write_text(MANIFEST.read_text())
            cand.write_text(json.dumps(candidate()))
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(tool.main(['--candidate', str(cand), '--manifest', str(path)]), 0)
                self.assertEqual(json.loads(path.read_text())['firmware']['sha256'], 'd' * 64)
                self.assertEqual(tool.main(['--candidate', str(cand), '--manifest', str(path)]), 2)


if __name__ == '__main__':
    unittest.main()
