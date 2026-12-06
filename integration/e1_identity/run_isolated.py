#!/usr/bin/env python3
"""Run and inspect a fixed synthetic Docker worker. No target integration."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

from inspect_identity import DIGEST, require, sha

WORKER = (
    'import signal,time,sys; '
    'signal.signal(signal.SIGTERM, lambda *_: sys.exit(0)); '
    'print("synthetic_ready",flush=True); time.sleep(90)'
)


class Evidence:
    def __init__(self, directory):
        self.directory = directory
        self.calls = []

    def run(self, *args, timeout=8):
        env = os.environ.copy()
        if args[0] == 'docker':
            args = ('docker', '--host', 'unix:///var/run/docker.sock', *args[1:])
            for key in ('DOCKER_HOST', 'DOCKER_CONTEXT', 'DOCKER_TLS_VERIFY', 'DOCKER_CERT_PATH'):
                env.pop(key, None)
        index = len(self.calls) + 1
        entry = dict(argv=args, timeout_s=timeout)
        self.calls.append(entry)
        # Persist the invocation even if interrupted before subprocess completion.
        self.save()
        try:
            with (self.directory / f'{index:02}.stdout').open('xb') as out, \
                 (self.directory / f'{index:02}.stderr').open('xb') as err:
                result = subprocess.run(args, stdout=out, stderr=err, timeout=timeout, env=env)
            entry['exit'] = result.returncode
            require(result.returncode == 0, f'Command {index} failed with exit {result.returncode}')
            return (self.directory / f'{index:02}.stdout').read_text()
        except subprocess.TimeoutExpired:
            entry['timeout'] = True
            raise
        except KeyboardInterrupt:
            entry['interrupted'] = True
            raise
        finally:
            self.save()

    def save(self):
        pending = self.directory / 'commands.pending'
        pending.write_text(json.dumps(self.calls, indent=2) + '\n')
        pending.replace(self.directory / 'commands.json')


def cleanup(evidence, name, label, cid, report):
    def ids():
        return evidence.run('docker', 'ps', '-aq', '--no-trunc',
                            '--filter', f'label={label}').splitlines()

    owned = ids()
    if not owned:
        # A lost create response and empty observation cannot prove absence.
        require(cid is not None, 'Cleanup unconfirmed after an unknown create outcome')
        report['cleanup'] = 'ABSENT_WITHOUT_EXIT_EVIDENCE'
        return
    require(len(owned) == 1 and DIGEST.fullmatch(owned[0])
            and (cid is None or cid == owned[0]), 'Fixture ownership ambiguous')
    owned_id, = owned
    ownership = evidence.run('docker', 'container', 'inspect', '--format',
                             '{{.Id}} {{.Name}} {{index .Config.Labels "org.e1.runner"}} {{.State.Running}}',
                             owned_id).split()
    token = label.split('=', 1)[1]
    require(len(ownership) == 4 and ownership[:3] == [owned_id, '/' + name, token]
            and ownership[3] in {'true', 'false'}, 'Fixture ownership not confirmed')
    errors = report['cleanup_errors']
    if ownership[3] == 'true':
        try:
            evidence.run('docker', 'stop', '--timeout', '2', owned_id)
        except (ValueError, OSError, subprocess.SubprocessError, KeyboardInterrupt) as error:
            errors.append(str(error) or type(error).__name__)
    for args in (('container', 'inspect', '--format', '{{json .State}}', owned_id),
                 ('logs', '--timestamps', owned_id)):
        try:
            result = evidence.run('docker', *args)
            if args[0] == 'container':
                report['state_before_removal'] = json.loads(result)
        except (ValueError, OSError, subprocess.SubprocessError, KeyboardInterrupt) as error:
            errors.append(str(error) or type(error).__name__)
    evidence.run('docker', 'rm', '-f', owned_id)
    require(not ids(), 'Owned container still visible after removal')
    report['owned_container_absent'] = True
    state = report.get('state_before_removal', {})
    stopped = (isinstance(state, dict) and state.get('Running') is False
               and state.get('Pid') == 0 and state.get('OOMKilled') is False
               and state.get('Dead') is False and state.get('Error') == '')
    if stopped and state.get('Status') == 'exited' and state.get('ExitCode') == 0:
        report['termination'] = 'PASS'
    elif stopped and state.get('Status') == 'created' and not report.get('start_attempted'):
        report['termination'] = 'NOT STARTED'
    else:
        report['termination'] = 'UNCONFIRMED'
    report['cleanup'] = ('PASS' if report['termination'] in {'PASS', 'NOT STARTED'}
                         and not errors else 'FAIL')


def validate_created(evidence, cid, image, name, label):
    # Inspect only the fields needed here. Do not emit the image's environment.
    template = '\n'.join('{{json ' + field + '}}' for field in (
        '.Id', '.Image', '.Name', '.Config.Labels', '.State.Status', '.Config.Healthcheck',
        '.Config.Volumes', '.Mounts', '.Path', '.Args', '.HostConfig.NetworkMode',
        '.HostConfig.ReadonlyRootfs', '.HostConfig.Privileged', '.HostConfig.CapDrop',
        '.HostConfig.CapAdd', '.HostConfig.Devices', '.HostConfig.DeviceRequests',
        '.HostConfig.Binds', '.HostConfig.PortBindings', '.HostConfig.PublishAllPorts',
        '.HostConfig.SecurityOpt', '.Config.User',
    ))
    (actual_id, actual_image, actual_name, labels, status, healthcheck, volumes,
     mounts, path, argv, network, readonly, privileged, cap_drop, cap_add,
     devices, device_requests, binds, ports, publish_all, security, user) = [
        json.loads(line) for line in evidence.run(
            'docker', 'container', 'inspect', '--format', template, cid).splitlines()
    ]
    require((actual_id, actual_image, actual_name, (labels or {}).get('org.e1.runner')) ==
            (cid, image, '/' + name, label.split('=', 1)[1]), 'Created container identity mismatch')
    require(status == 'created' and healthcheck and healthcheck.get('Test') == ['NONE']
            and not volumes and not mounts and not binds,
            'Created container has a healthcheck, mount or unexpected state')
    require(path == '/usr/bin/python3' and argv == ['-c', WORKER]
            and network == 'none' and readonly is True and privileged is False
            and cap_drop == ['ALL'] and not cap_add and not devices and not device_requests
            and not ports and publish_all is False and security == ['no-new-privileges']
            and user == f'{os.getuid()}:{os.getgid()}', 'Created container isolation mismatch')


def validate_snapshot(snapshot, expected, manifest_digest):
    require(isinstance(snapshot, dict) and snapshot.get('snapshot') == 'PASS'
            and snapshot.get('e1') == 'NOT TESTED', 'Invalid snapshot verdict')
    for field in ('source_commit', 'source_tree', 'image_id', 'container_id', 'exe_sha256'):
        require(snapshot.get(field) == expected[field], f'Snapshot identity mismatch: {field}')
    require(snapshot.get('manifest_sha256') == manifest_digest, 'Snapshot manifest digest mismatch')
    require(type(snapshot.get('pid')) is int and snapshot['pid'] > 0
            and isinstance(snapshot.get('started_at'), str) and snapshot['started_at']
            and isinstance(snapshot.get('process_start_ticks'), str)
            and snapshot['process_start_ticks'].isdigit()
            and snapshot.get('argv') == ['/usr/bin/python3', '-c', WORKER]
            and snapshot.get('network_interfaces') == ['lo']
            and snapshot.get('mounts') == [] and snapshot.get('effective_mounts') == {}
            and snapshot.get('libraries') == {} and snapshot.get('parameter_files') == [],
            'Snapshot process or isolation evidence incomplete')


def run(evidence, args, report):
    root = Path(__file__).resolve().parents[2]
    commit, tree = evidence.run('git', '-C', str(root), 'show', '-s', '--format=%H %T').split()
    require(commit == args.source_commit and tree == args.source_tree
            and not evidence.run('git', '-C', str(root), 'status', '--porcelain'),
            'Source identity mismatch or dirty checkout')
    image = evidence.run('docker', 'image', 'inspect', '--format',
                         '{{.Id}} {{.Os}} {{.Architecture}}', args.image_id).split()
    require(image == [args.image_id, 'linux', 'amd64'], 'Image identity or platform mismatch')
    report.update(source_commit=commit, source_tree=tree, image_id=args.image_id)

    token = uuid.uuid4().hex
    name, label = 'e1-synthetic-' + token, 'org.e1.runner=' + token
    report.update(container_name=name, ownership_label=label, cleanup='UNCONFIRMED')
    cid = None
    try:
        candidate = evidence.run('docker', 'create', '--pull=never', '--name', name,
                                 '--label', label, '--network', 'none', '--read-only', '--no-healthcheck',
                                 '--ipc', 'private', '--cap-drop', 'ALL', '--security-opt',
                                 'no-new-privileges', '--user', f'{os.getuid()}:{os.getgid()}',
                                 '--entrypoint', '/usr/bin/python3', args.image_id, '-c', WORKER).strip()
        require(DIGEST.fullmatch(candidate), 'Creation returned no immutable container ID')
        cid = candidate
        report['container_id'] = cid
        validate_created(evidence, cid, args.image_id, name, label)
        report['start_attempted'] = True
        evidence.run('docker', 'start', cid)
        until = time.monotonic() + args.ready_timeout
        while True:
            remaining = until - time.monotonic()
            require(remaining > 0, 'Synthetic readiness timeout')
            if 'synthetic_ready' in evidence.run('docker', 'logs', cid, timeout=min(remaining, 2)).splitlines():
                break
            time.sleep(min(0.1, remaining))

        manifest = evidence.directory / 'snapshot-manifest.json'
        expected = dict(schema=1, source_commit=commit, source_tree=tree, container_id=cid,
                        image_id=args.image_id, exe_sha256=args.exe_sha256,
                        parameter_files=[], libraries={}, mounts=[])
        manifest.write_text(json.dumps(expected, indent=2) + '\n')
        manifest_digest = sha(manifest)
        snapshot = evidence.directory / 'snapshot.json'
        try:
            evidence.run(sys.executable, '-B', str(Path(__file__).with_name('inspect_identity.py')),
                         '--manifest', str(manifest), '--manifest-sha256', manifest_digest,
                         '--output', str(snapshot), timeout=30)
        finally:
            last = evidence.calls[-1]
            report['diagnostic_exit'] = last.get('exit')
        validate_snapshot(json.loads(snapshot.read_text()), expected, manifest_digest)
        report['diagnostic'] = 'PASS'
    finally:
        try:
            cleanup(evidence, name, label, cid, report)
        except (ValueError, OSError, KeyError, TypeError, subprocess.SubprocessError, KeyboardInterrupt) as error:
            report['cleanup_errors'].append(str(error))
            report['cleanup'] = 'FAIL'


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-commit', required=True)
    parser.add_argument('--source-tree', required=True)
    parser.add_argument('--image-id', required=True)
    parser.add_argument('--exe-sha256', required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--ready-timeout', type=float, default=6)
    args = parser.parse_args(argv)
    if not (args.image_id.startswith('sha256:') and DIGEST.fullmatch(args.image_id[7:])
            and DIGEST.fullmatch(args.exe_sha256) and 0 < args.ready_timeout <= 10):
        parser.error('Require immutable image and ELF SHA-256 and readiness budget in (0, 10] seconds')
    args.output.mkdir(mode=0o700)
    evidence = Evidence(args.output.resolve())
    report = dict(scope='synthetic_only', e1='NOT TESTED', diagnostic='FAIL',
                  cleanup='NOT REQUIRED', cleanup_errors=[])
    try:
        run(evidence, args, report)
    except (ValueError, OSError, KeyError, TypeError, subprocess.SubprocessError, KeyboardInterrupt) as error:
        report['error'] = str(error) or type(error).__name__
    finally:
        (evidence.directory / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    return int(report['diagnostic'] != 'PASS' or report['cleanup'] != 'PASS' or 'error' in report)


def interrupted(_signal, _frame):
    raise KeyboardInterrupt


if __name__ == '__main__':
    signal.signal(signal.SIGTERM, interrupted)
    sys.exit(main())
