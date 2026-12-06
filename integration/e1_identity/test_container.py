#!/usr/bin/env python3
"""Opt-in integration fixture: starts only a synthetic sleeping Python process, owns and removes only its container."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import uuid

from inspect_identity import DIGEST, command, require, sha


def run(image):
    with tempfile.TemporaryDirectory() as tmp:
        scratch = Path(tmp)
        name = 'e1-identity-fixture-' + uuid.uuid4().hex
        # Obtain ownership before starting anything. The full ID is the cleanup handle.
        params = scratch/'params'
        params.mkdir()
        for name in ('one.parm', 'two.parm'):
            (params/name).write_text(f'# synthetic {name}\n')
        paths = [f'/fixture/{name}' for name in ('one.parm', 'two.parm')]
        library = '/usr/lib/x86_64-linux-gnu/libc.so.6'
        token = uuid.uuid4().hex
        label = f'org.e1.fixture={token}'
        cid = None
        try:
            cid = command('docker', 'create', '--pull=never', '--name', name, '--label', label,
                          '--network', 'none', '--ipc', 'private', '--cap-drop', 'ALL',
                          '--read-only', '--security-opt', 'no-new-privileges',
                          '--user', f'{os.getuid()}:{os.getgid()}',
                          '--mount', f'type=bind,src={params},dst=/fixture,readonly',
                          '--entrypoint', '/usr/bin/python3', image, '-c',
                          'import time; time.sleep(120)', '--defaults', ','.join(paths)).strip()
            require(DIGEST.fullmatch(cid), 'Docker did not return an immutable fixture ID')
            print(f'fixture_container={cid}', flush=True)
            command('docker', 'cp', '-L', f'{cid}:/usr/bin/python3', str(scratch/'exe'))
            command('docker', 'cp', f'{cid}:{library}', str(scratch/'libc'))
            command('docker', 'start', cid)
            source, tree = command('git', 'show', '-s', '--format=%H %T').split()
            manifest = scratch/'manifest.json'
            data = dict(schema=1, source_commit=source, source_tree=tree, container_id=cid,
                        image_id=image, exe_sha256=sha(scratch/'exe'),
                        libraries={library: sha(scratch/'libc')},
                        mounts=[dict(source=str(params), destination='/fixture')],
                        parameter_files=[dict(path=path, sha256=sha(params/Path(path).name))
                                         for path in paths])
            cases = [('good', data, None),
                     ('wrong-exe', dict(data, exe_sha256='0'*64), 'Executable SHA-256 mismatch'),
                     ('wrong-order', dict(data, parameter_files=data['parameter_files'][::-1]),
                      'Parameter file order or --defaults syntax mismatch')]
            for case, expected, error in cases:
                manifest.write_text(json.dumps(expected))
                output = scratch/f'{case}.json'
                result = subprocess.run([sys.executable, '-B',
                    str(Path(__file__).with_name('inspect_identity.py')), '--manifest', str(manifest),
                    '--manifest-sha256', sha(manifest), '--output', str(output)], timeout=25)
                report = json.loads(output.read_text())
                print(f'{case} exit={result.returncode}: {json.dumps(report)}', flush=True)
                require(result.returncode == int(error is not None), f'Unexpected diagnostic exit: {case}')
                if error:
                    require(report['error'] == error, 'Wrong rejection cause')
                else:
                    require(report['libraries'][library]['sha256'] == data['libraries'][library]
                            and report['parameter_files'] == data['parameter_files'], 'Incomplete report')
        finally:
            cleanup_fixture(name, label, cid)


def cleanup_fixture(name, label, cid):
    def owned_ids():
        return command('docker', 'ps', '-aq', '--no-trunc',
                       '--filter', f'label={label}').splitlines()

    ids = owned_ids()
    require(len(ids) <= 1, 'Fixture ownership is ambiguous')
    if not ids:
        require(cid is not None and DIGEST.fullmatch(cid),
                'Fixture cleanup unconfirmed: create response and owned ID unavailable')
        print('fixture_cleanup=PASS already absent', flush=True)
        return
    owned_id, = ids
    require(DIGEST.fullmatch(owned_id) and (cid is None or owned_id == cid),
            'Fixture ownership ID mismatch')
    record, = json.loads(command('docker', 'container', 'inspect', owned_id))
    key, token = label.split('=', 1)
    require(record['Id'] == owned_id and record['Name'] == '/' + name and
            record['Config']['Labels'].get(key) == token, 'Fixture ownership not confirmed')
    command('docker', 'rm', '-f', owned_id)
    require(not owned_ids(), 'Fixture container survived cleanup')
    print('fixture_cleanup=PASS', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('image_id')
    args = parser.parse_args()
    require(args.image_id.startswith('sha256:') and DIGEST.fullmatch(args.image_id[7:]),
            'Use a locally available immutable image ID')
    run(args.image_id)
