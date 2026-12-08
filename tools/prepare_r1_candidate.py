#!/usr/bin/env python3
"""Prepare the AMD64-R1 runtime candidate for the approved manifest.

Run on the Linux amd64 target host, from outside the repository:
    python3 -I prepare_r1_candidate.py --repo <clone> --source-candidate <old candidate.json>

What it does (read-only towards images; nothing is started):
 1. Repository: HEAD is the expected commit and the tree is clean; manifest SHA-256 matches.
 2. Images: every manifest image ID exists locally as linux/amd64. No tags, no pulls.
 3. FCU image provenance: `docker create` (never started, network none) + `docker cp`
    of /opt/phase1/arducopter and both default .parm files, then the container is
    removed by full ID. Their SHA-256 must equal the manifest firmware / parameter digests.
 4. Exported artifacts: reuses ONLY firmware_dir, mavros_record_dir and overlay_dir of the
    source candidate. Their firmware / overlay SHA-256 must equal the manifest. Image IDs
    of the source candidate are ignored and never copied.
 5. Builds the candidate with the repository's own `runtime_candidate.py` (verify_builds
    unchanged), then re-reads it with `load_candidate` and applies the same three
    comparisons as `run_e1_gate.prepare`.
 6. Writes the candidate and a provenance record under integration/linux_gpu_runs/
    (git-ignored, so the tree stays clean). Any mismatch: exit 2, nothing written.
"""
import argparse
import hashlib
import json
import subprocess
import sys
import tempfile
from datetime import datetime, timezone
from pathlib import Path

EXPECTED_COMMIT = '846b55d60e9ec89f08feaeee95f893ac0b05ebe8'
EXPECTED_MANIFEST_SHA = '1ffdd7097c56c6b78f6a0d136ce44ef008bd8bca22dfd3e0217243c6565b1719'
FCU_FIRMWARE_IN_IMAGE = '/opt/phase1/arducopter'


class Blocked(Exception):
    pass


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def run(cmd, **kw):
    return subprocess.run(cmd, check=True, capture_output=True, text=True, **kw).stdout.strip()


def check_repo(repo):
    head = run(['git', 'rev-parse', 'HEAD'], cwd=repo)
    if head != EXPECTED_COMMIT:
        raise Blocked('HEAD %s is not %s' % (head, EXPECTED_COMMIT))
    if run(['git', 'status', '--porcelain', '--untracked-files=normal'], cwd=repo):
        raise Blocked('Working tree is not clean')
    manifest_path = repo / 'integration/e1_gate/AMD64_R1_MANIFEST.json'
    if sha(manifest_path) != EXPECTED_MANIFEST_SHA:
        raise Blocked('Manifest SHA-256 differs from the approved one')
    return head, json.loads(manifest_path.read_text())


def check_images(manifest):
    found = {}
    for role, image in manifest['images'].items():
        try:
            out = run(['docker', 'image', 'inspect', '--format', '{{.Id}} {{.Os}}/{{.Architecture}}', image])
        except subprocess.CalledProcessError:
            raise Blocked('Image for %s not present locally: %s' % (role, image))
        image_id, platform = out.split()
        if image_id != image or platform != 'linux/amd64':
            raise Blocked('%s image mismatch: %s %s' % (role, image_id, platform))
        found[role] = dict(id=image_id, platform=platform)
    return found


def fcu_image_digests(manifest, workdir):
    image = manifest['images']['fcu']
    files = {'firmware': FCU_FIRMWARE_IN_IMAGE}
    for index, entry in enumerate(manifest['parameters']['load_order']):
        if entry['path'].startswith('/home/docker/'):
            files['param_%d' % index] = entry['path']
    container = run(['docker', 'create', '--network', 'none', '--label', 'org.ok-ucu.r1.candidate=provenance',
                     image, 'true'])
    digests = {}
    try:
        for key, path in files.items():
            target = Path(workdir) / key
            run(['docker', 'cp', container + ':' + path, str(target)])
            if target.is_symlink() or not target.is_file():
                raise Blocked('Not a regular file in FCU image: ' + path)
            digests[key] = dict(path=path, sha256=sha(target))
    finally:
        subprocess.run(['docker', 'rm', container], capture_output=True)
    if digests['firmware']['sha256'] != manifest['firmware']['sha256']:
        raise Blocked('FCU image firmware differs from manifest: ' + digests['firmware']['sha256'])
    for index, entry in enumerate(manifest['parameters']['load_order']):
        key = 'param_%d' % index
        if key in digests and digests[key]['sha256'] != entry['sha256']:
            raise Blocked('FCU image parameter file differs from manifest: ' + entry['path'])
    return dict(container_id=container, files=digests)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--repo', type=Path, required=True)
    p.add_argument('--source-candidate', type=Path, required=True,
                   help='existing candidate JSON; only its exported artifact directories are reused')
    p.add_argument('--name', default='amd64-r1-candidate-' + datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ'))
    a = p.parse_args()
    repo = a.repo.resolve()
    integration = repo / 'integration'
    runs = integration / 'linux_gpu_runs'
    output = runs / (a.name + '.json')
    record_path = runs / (a.name + '.provenance.json')
    try:
        head, manifest = check_repo(repo)
        if output.exists() or record_path.exists():
            raise Blocked('Output already exists: ' + str(output))
        images = check_images(manifest)
        with tempfile.TemporaryDirectory() as workdir:
            fcu = fcu_image_digests(manifest, workdir)

        source_path = a.source_candidate.resolve()
        source = json.loads(source_path.read_text())
        dirs = {key: (source_path.parent / source[key]).resolve()
                for key in ('firmware_dir', 'mavros_record_dir', 'overlay_dir')}
        if not all(d.is_relative_to(runs) and d.is_dir() for d in dirs.values()):
            raise Blocked('Exported artifact directories must exist under integration/linux_gpu_runs')
        exported_fw = sha(dirs['firmware_dir'] / 'arducopter')
        exported_overlay = sha(dirs['overlay_dir'] / 'lib/libgnss_mavros_time_patch.so')
        if exported_fw != manifest['firmware']['sha256']:
            raise Blocked('Exported firmware differs from manifest: ' + exported_fw)
        if exported_overlay != manifest['overlay']['binary_sha256']:
            raise Blocked('Exported overlay differs from manifest: ' + exported_overlay)

        cmd = [sys.executable, '-B', 'runtime_candidate.py', '--architecture', 'amd64',
               '--firmware-dir', str(dirs['firmware_dir']), '--mavros-record-dir', str(dirs['mavros_record_dir']),
               '--overlay-dir', str(dirs['overlay_dir']), '--output', str(output)]
        for role in ('physics', 'fcu', 'transport'):
            cmd += ['--%s-image' % role, manifest['images'][role]]
        try:
            run(cmd, cwd=integration)
        except subprocess.CalledProcessError as exc:
            raise Blocked('runtime_candidate.py refused: ' + (exc.stderr.strip().splitlines() or ['?'])[-1])

        check = subprocess.run([sys.executable, '-B', '-c',
            'import json,sys;from runtime_candidate import load_candidate;'
            'c=load_candidate(sys.argv[1]);m=json.load(open(sys.argv[2]));'
            'assert c["images"]==m["images"],"images";'
            'assert c["firmware_sha256"]==m["firmware"]["sha256"],"firmware";'
            'assert c["overlay_sha256"]==m["overlay"]["binary_sha256"],"overlay";print("OK")',
            str(output), str(repo / 'integration/e1_gate/AMD64_R1_MANIFEST.json')],
            cwd=integration, capture_output=True, text=True)
        if check.returncode != 0 or check.stdout.strip() != 'OK':
            output.unlink()
            raise Blocked('New candidate failed load_candidate/manifest check: ' + check.stderr.strip()[-300:])

        record = dict(created_utc=datetime.now(timezone.utc).isoformat(), commit=head,
                      manifest_sha256=EXPECTED_MANIFEST_SHA, candidate=output.name, candidate_sha256=sha(output),
                      images=images, fcu_image_contents=fcu,
                      exported=dict(dirs={k: str(v.relative_to(integration)) for k, v in dirs.items()},
                                    firmware_sha256=exported_fw, overlay_sha256=exported_overlay),
                      source_candidate=dict(path=str(source_path), sha256=sha(source_path),
                                            images_ignored=source.get('images')),
                      note='Preparation evidence only. Not an approval and not a runtime result.')
        with record_path.open('x') as f:
            json.dump(record, f, indent=2)
            f.write('\n')
    except Blocked as exc:
        print('CANDIDATE BLOCKED:', exc, file=sys.stderr)
        return 2
    print('CANDIDATE READY:', output)
    print('PROVENANCE:', record_path)
    return 0


if __name__ == '__main__':
    sys.exit(main())
