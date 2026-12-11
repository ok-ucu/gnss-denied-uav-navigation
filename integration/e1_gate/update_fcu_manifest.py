"""Point AMD64_R1_MANIFEST.json at a rebuilt FCU image (used by rebuild_fcu_image.sh).

Input is a runtime candidate written by integration/runtime_candidate.py, which
has already verified the exported firmware records (patch hashes, parser tests,
firmware digest). Only images.fcu and firmware.sha256 change; physics,
transport and the overlay must stay exactly as reviewed. The previous FCU image
moves to retired_images. The file is edited in place as text so every other
byte stays as reviewed.

  python3 -B integration/e1_gate/update_fcu_manifest.py --candidate CANDIDATE.json [--manifest PATH]

With --kind physics (rebuild_physics_image.sh) only images.physics changes instead.
"""
import argparse
import json
from pathlib import Path
import re
import sys

MANIFEST = Path(__file__).resolve().parent / 'AMD64_R1_MANIFEST.json'
IMAGE = re.compile(r'sha256:[0-9a-f]{64}')
DIGEST = re.compile(r'[0-9a-f]{64}')


def replace_once(text, old, new):
    if text.count(old) != 1:
        raise ValueError('expected exactly one occurrence of ' + old)
    return text.replace(old, new)


def updated(text, candidate, reason=None):
    """Return the new manifest text; raise ValueError when the candidate does not fit."""
    manifest = json.loads(text)
    images = candidate.get('images') or {}
    fcu, firmware = images.get('fcu', ''), candidate.get('firmware_sha256', '')
    if not IMAGE.fullmatch(fcu) or not DIGEST.fullmatch(firmware):
        raise ValueError('candidate needs an immutable FCU image ID and a firmware SHA-256')
    for kind in ('physics', 'transport'):
        if images.get(kind) != manifest['images'][kind]:
            raise ValueError('candidate %s image differs from the manifest' % kind)
    if candidate.get('overlay_sha256') != manifest['overlay']['binary_sha256']:
        raise ValueError('candidate overlay differs from the manifest')
    old_fcu, old_firmware = manifest['images']['fcu'], manifest['firmware']['sha256']
    if fcu == old_fcu or firmware == old_firmware:
        raise ValueError('candidate repeats the current FCU image or firmware; nothing to update')
    if fcu in manifest.get('retired_images', {}):
        raise ValueError('candidate FCU image is retired')
    reason = reason or 'firmware %s, replaced by the rebuilt FCU image with firmware %s' % (
        old_firmware[:12], firmware[:12])
    text = replace_once(text, '"fcu": "%s"' % old_fcu, '"fcu": "%s"' % fcu)
    text = replace_once(text, '"sha256": "%s"' % old_firmware, '"sha256": "%s"' % firmware)
    text = replace_once(text, '  "retired_images": {\n',
                        '  "retired_images": {\n    %s: %s,\n' % (json.dumps(old_fcu), json.dumps(reason)))
    result = json.loads(text)  # still valid JSON with exactly the intended changes
    expected = json.loads(json.dumps(manifest))
    expected['images']['fcu'] = fcu
    expected['firmware']['sha256'] = firmware
    expected['retired_images'] = {old_fcu: reason, **manifest.get('retired_images', {})}
    if result != expected:
        raise ValueError('manifest edit changed more than the FCU image and firmware')
    return text


def updated_physics(text, candidate, reason=None):
    """--kind physics (rebuild_physics_image.sh): only images.physics changes; FCU, firmware,
    transport and the overlay must stay exactly as in the manifest. The old image is retired."""
    manifest = json.loads(text)
    images = candidate.get('images') or {}
    physics = images.get('physics', '')
    if not IMAGE.fullmatch(physics):
        raise ValueError('candidate needs an immutable physics image ID')
    for kind in ('fcu', 'transport'):
        if images.get(kind) != manifest['images'][kind]:
            raise ValueError('candidate %s image differs from the manifest' % kind)
    if candidate.get('firmware_sha256') != manifest['firmware']['sha256']:
        raise ValueError('candidate firmware differs from the manifest')
    if candidate.get('overlay_sha256') != manifest['overlay']['binary_sha256']:
        raise ValueError('candidate overlay differs from the manifest')
    old = manifest['images']['physics']
    if physics == old:
        raise ValueError('candidate repeats the current physics image; nothing to update')
    if physics in manifest.get('retired_images', {}):
        raise ValueError('candidate physics image is retired')
    reason = reason or 'physics image before the ArduPilotPlugin world-reset fix'
    text = replace_once(text, '"physics": "%s"' % old, '"physics": "%s"' % physics)
    text = replace_once(text, '  "retired_images": {\n',
                        '  "retired_images": {\n    %s: %s,\n' % (json.dumps(old), json.dumps(reason)))
    expected = json.loads(json.dumps(manifest))
    expected['images']['physics'] = physics
    expected['retired_images'] = {old: reason, **manifest.get('retired_images', {})}
    if json.loads(text) != expected:
        raise ValueError('manifest edit changed more than the physics image')
    return text


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--candidate', type=Path, required=True)
    p.add_argument('--manifest', type=Path, default=MANIFEST)
    p.add_argument('--kind', choices=('fcu', 'physics'), default='fcu', help='image to update (default fcu)')
    p.add_argument('--reason', help='retired_images note for the previous image')
    args = p.parse_args(argv)
    try:
        update = updated_physics if args.kind == 'physics' else updated
        text = update(args.manifest.read_text(), json.loads(args.candidate.read_text()), args.reason)
    except (OSError, ValueError, KeyError) as exc:
        print('Refused: ' + str(exc), file=sys.stderr)
        return 2
    args.manifest.write_text(text)
    print(args.manifest)
    return 0


if __name__ == '__main__':
    sys.exit(main())
