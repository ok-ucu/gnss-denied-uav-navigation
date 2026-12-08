"""Real Docker metadata and stop proof for two network-none sleep containers."""
import json
from pathlib import Path
import secrets
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path.cwd() / 'integration/e1_gate'))
import run_e1_gate as gate
from linux_gpu.run_source_runtime import stop_owned

image = 'sha256:2198e4c65076e9cb0b3d695219df667c0e3b0072da64ca3c2648aca17dcecaf5'
token = secrets.token_hex(32)
project = 'e1-fixture-' + token[:16]
names = {kind: f'{project}-{kind}' for kind in gate.SERVICES}
plan = dict(project=project, names=names)
manifest = dict(images=dict.fromkeys(names, image))


def docker(cmd, label, timeout=30):
    print(label, cmd, flush=True)
    proc = subprocess.run(cmd, timeout=timeout, text=True, capture_output=True)
    print('exit:', proc.returncode, 'stdout:', proc.stdout, 'stderr:', proc.stderr, flush=True)
    if proc.returncode:
        raise gate.Blocked(label + ' failed')
    return proc.stdout


with tempfile.TemporaryDirectory(prefix='e1-synthetic-') as tmp:
    run = Path(tmp)
    spec = run / 'compose.json'
    spec.write_text(json.dumps({'name': project, 'services': {
        kind: {'image': image, 'container_name': name, 'network_mode': 'none',
               'restart': 'no', 'entrypoint': ['/bin/sleep'], 'command': ['90'],
               'volumes': [f'{run}:/run/integration']}
        for kind, name in names.items()}}))
    override = gate.ownership_override(run, token)
    compose = ['docker', 'compose', '-f', str(spec), '-f', str(override)]
    try:
        # Discard launch output from the recovery input, even on successful creation.
        docker(compose + ['up', '-d', '--no-build', '--pull', 'never'], 'fixture startup')
        wrong, errors = gate.recover_owned(docker, plan, manifest, run, 'unrelated-token')
        assert not wrong and len(errors) == 2, (wrong, errors)
        print('Wrong ownership marker rejected for both containers')
    finally:
        owned, errors = gate.recover_owned(docker, plan, manifest, run, token)
        ids = [row['Id'] for row in owned]
        print('Recovered:', ids, 'Errors:', errors)
        if owned:
            cleanup = stop_owned([r['Name'].lstrip('/') for r in owned], project, run, docker, owned)
            assert not cleanup, cleanup
            final = json.loads((run / 'source-owned-final.json').read_text())
            assert {r['Id'] for r in final} == set(ids)
            for row in final:
                state = row['State']
                assert state['Pid'] == 0 and not any(state[k] for k in ('Running', 'Paused', 'Restarting'))
                print('Confirmed terminal:', row['Id'], state['ExitCode'])
            docker(['docker', 'rm', *ids], 'remove confirmed stopped fixture IDs')
        assert len(owned) == 2 and not errors, errors
        assert not docker(['docker', 'ps', '-aq', '--filter',
                           'label=com.docker.compose.project=' + project], 'fixture residue').strip()
