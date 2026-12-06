#!/usr/bin/env python3
"""Passive identity snapshot of an already running, isolated Docker container."""
import argparse
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import re
import stat
import subprocess
import sys
import tempfile

DIGEST = re.compile(r'[a-f0-9]{64}')
MAX_BYTES = 256 * 1024 * 1024


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def command(*args):
    env = None
    if args[0] == 'docker':
        # Never use the caller's Docker context or remote endpoint.
        endpoint = '/var/run/docker.sock'
        require(stat.S_ISSOCK(os.stat(endpoint).st_mode), 'Local Docker socket unavailable')
        args = ('docker', '--host', 'unix://' + endpoint, *args[1:])
        env = {k: v for k, v in os.environ.items() if k not in
               {'DOCKER_HOST', 'DOCKER_CONTEXT', 'DOCKER_TLS_VERIFY', 'DOCKER_CERT_PATH'}}
    return subprocess.run(args, check=True, capture_output=True, text=True,
                          timeout=8, env=env).stdout


def sha(path, device_inode=None):
    # O_NONBLOCK avoids hanging on a substituted FIFO before fstat can reject it.
    fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK | os.O_CLOEXEC)
    with os.fdopen(fd, 'rb') as stream:
        before = os.fstat(stream.fileno())
        require(stat.S_ISREG(before.st_mode), f'Not a regular file: {path}')
        identity = (before.st_dev, before.st_ino)
        require(device_inode is None or identity == device_inode,
                f'Mapped inode does not match file: {path}')
        require(before.st_size <= MAX_BYTES, f'File exceeds inspection limit: {path}')
        digest = hashlib.sha256()
        remaining = before.st_size
        while remaining:
            data = stream.read(min(remaining, 1024 * 1024))
            require(data, f'File truncated during inspection: {path}')
            digest.update(data)
            remaining -= len(data)
        after = os.fstat(stream.fileno())
        require((before.st_size, before.st_mtime_ns, before.st_ctime_ns) ==
                (after.st_size, after.st_mtime_ns, after.st_ctime_ns),
                f'File changed during inspection: {path}')
        return digest.hexdigest()


def container_path(path):
    require(isinstance(path, str) and path.startswith('/') and
            '..' not in PurePosixPath(path).parts and str(PurePosixPath(path)) == path,
            f'Invalid absolute namespace path: {path!r}')
    return path


def docker_state(container_id, expected):
    record, = json.loads(command('docker', 'container', 'inspect', container_id))
    require(record['Id'] == container_id and record['Image'] == expected['image_id'],
            'Container or image ID mismatch')
    state = record['State']
    require(state['Running'] and not state['Paused'] and not state['Restarting']
            and not state['OOMKilled'] and state['Pid'] > 0, 'Container is not healthy/running')
    config = record['HostConfig']
    require(config['NetworkMode'] == 'none' and not config['PortBindings']
            and not config.get('PublishAllPorts')
            and set(record['NetworkSettings']['Networks']) <= {'none'},
            'Container must have network none and no published ports')
    require(not config['Privileged'] and not config.get('Devices')
            and not config.get('DeviceRequests') and not config.get('DeviceCgroupRules')
            and not config.get('CapAdd') and 'ALL' in (config.get('CapDrop') or [])
            and config.get('PidMode') in ('', 'private')
            and config.get('IpcMode') in ('', 'private', 'none'),
            'Unexpected privileges, devices or shared namespaces')
    mounts = sorted((m['Destination'], m['Source'], m['Type'], m['RW'])
                    for m in record['Mounts'])
    intended = sorted((m['destination'], m['source'], 'bind', False) for m in expected['mounts'])
    require(mounts == intended, 'Mount identity mismatch (only declared read-only binds allowed)')
    for _, source, _, _ in mounts:
        check_bind_source(source)
    pid = expected.get('host_pid', state['Pid'])
    require(type(pid) is int and pid > 0, 'Invalid host PID')
    members = command('docker', 'top', container_id, '-eo', 'pid').splitlines()[1:]
    require(str(pid) in {line.strip() for line in members}, 'PID is not a container member')
    return state['Pid'], state['StartedAt'], pid, mounts


def check_cgroup(proc, cid):
    groups = [line.split(':', 2)[2] for line in (proc / 'cgroup').read_text().splitlines()]
    require(any(cid in group.split('/') or f'docker-{cid}.scope' in group.split('/')
                for group in groups), 'Local procfs cgroup does not match container ID')


def interfaces(proc):
    names = sorted(line.split(':', 1)[0].strip()
                   for line in (proc / 'net/dev').read_text().splitlines()[2:])
    require(names == ['lo'], 'Process namespace has non-loopback interfaces')
    return names


def decode_mount_field(field):
    return re.sub(r'\\([0-7]{3})', lambda m: chr(int(m[1], 8)), field)


def check_bind_source(source):
    host = Path(container_path(source))
    require(host != Path('/') and host.resolve(strict=True) == host,
            f'Unsupported root or symlinked bind source: {source}')
    host_stat = host.lstat()
    # Conservative policy: the approved bind may only expose directories and regular files.
    pending = [host]
    visited = 0
    while pending:
        path = pending.pop()
        visited += 1
        require(visited <= 4096, f'Bind inventory exceeds inspection limit: {source}')
        info = path.lstat()
        require(info.st_dev == host_stat.st_dev and
                (stat.S_ISREG(info.st_mode) or stat.S_ISDIR(info.st_mode)),
                f'Unsupported bind entry (socket, device, symlink or sub-filesystem): {path}')
        if stat.S_ISDIR(info.st_mode):
            with os.scandir(path) as children:
                for child in children:
                    require(visited + len(pending) < 4096,
                            f'Bind inventory exceeds inspection limit: {source}')
                    pending.append(Path(child.path))


def inspect_mounts(proc, mounts):
    effective = {}
    for line in (proc / 'mountinfo').read_text().splitlines():
        fields = line.split(' - ', 1)[0].split()
        effective.setdefault(decode_mount_field(fields[4]), []).append(fields[:6])
    for destination, source, _, _ in mounts:
        container_path(source)
        require(source != '/' and destination != '/', 'Root bind mounts are unsupported')
        entries = effective.get(destination, [])
        require(len(entries) == 1 and 'ro' in entries[0][5].split(','),
                f'Missing, ambiguous or writable effective mount: {destination}')
        require(not any(path.startswith(destination + '/') for path in effective),
                f'Nested effective mount under {destination}')
        host = Path(source)
        require(host.resolve(strict=True) == host, f'Bind source has symlink aliases: {source}')
        target = proc / 'root' / destination.lstrip('/')
        host_stat, target_stat = host.lstat(), target.stat()
        require((host_stat.st_dev, host_stat.st_ino) == (target_stat.st_dev, target_stat.st_ino),
                f'Effective mount does not match bind source: {destination}')
    return {destination: effective[destination][0] for destination, *_ in mounts}


def start_time(proc):
    # comm may contain spaces and parentheses. The remaining fields begin at field 3.
    fields = (proc / 'stat').read_text().rsplit(')', 1)[1].split()
    require(fields[0] not in {'Z', 'X'}, 'Process terminated')
    return fields[19]


def collect_libraries(proc, expected):
    if not expected:
        return {}
    mappings = {path: set() for path in expected}
    for line in (proc / 'maps').read_text().splitlines():
        fields = line.split(maxsplit=5)
        if len(fields) != 6:
            continue
        _, perms, _, device, inode, path = fields
        if path in mappings and 'x' in perms:
            major, minor = (int(part, 16) for part in device.split(':'))
            mappings[path].add((os.makedev(major, minor), int(inode)))
    result = {}
    for path, identities in mappings.items():
        require(len(identities) == 1, f'Missing or ambiguous executable mapping: {path}')
        identity, = identities
        digest = sha(proc / 'root' / path.lstrip('/'), identity)
        require(digest == expected[path], f'Mapped library SHA-256 mismatch: {path}')
        result[path] = {'sha256': digest, 'device': identity[0], 'inode': identity[1]}
    return result


def inspect(expected, result):
    root = Path(__file__).resolve().parents[2]
    source = command('git', '-C', str(root), 'show', '-s', '--format=%H %T').strip().split()
    require(source == [expected['source_commit'], expected['source_tree']]
            and not command('git', '-C', str(root), 'status', '--porcelain'),
            'Inspection checkout identity mismatch or dirty tree')
    result['source_commit'], result['source_tree'] = source
    cid = expected['container_id']
    require(DIGEST.fullmatch(cid) and re.fullmatch(r'sha256:[a-f0-9]{64}', expected['image_id']),
            'Require full container and immutable image IDs')
    files = expected['parameter_files']
    libraries = expected['libraries']
    for path in [*libraries, *(item['path'] for item in files),
                 *(m['destination'] for m in expected['mounts'])]:
        container_path(path)
    for digest in [expected['exe_sha256'], *libraries.values(), *(f['sha256'] for f in files)]:
        require(DIGEST.fullmatch(digest), 'Invalid SHA-256 in expectations')

    state = docker_state(cid, expected)
    init_pid, started, pid, mounts = state
    proc = Path('/proc') / str(pid)
    initial = start_time(proc)
    check_cgroup(Path('/proc') / str(init_pid), cid)
    check_cgroup(proc, cid)
    initial_interfaces = interfaces(proc)
    effective_mounts = inspect_mounts(proc, mounts)
    argv = (proc / 'cmdline').read_bytes().rstrip(b'\0').decode().split('\0')
    result.update(container_id=cid, image_id=expected['image_id'], pid=pid,
                  started_at=started, process_start_ticks=initial, network_interfaces=initial_interfaces,
                  mounts=mounts, effective_mounts=effective_mounts, argv=argv, exe_sha256=sha(proc / 'exe'))
    require(result['exe_sha256'] == expected['exe_sha256'], 'Executable SHA-256 mismatch')
    result['libraries'] = collect_libraries(proc, libraries)
    # The diagnostic verifies the exact '--defaults VALUE' form used by the launcher.
    defaults = [argv[i + 1].split(',') for i, arg in enumerate(argv[:-1]) if arg == '--defaults']
    require('--defaults' not in argv[-1:] and not any(arg.startswith('--defaults=') for arg in argv)
            and defaults == ([[f['path'] for f in files]] if files else []),
            'Parameter file order or --defaults syntax mismatch')
    result['parameter_files'] = []
    for item in files:
        path = item['path']
        actual = sha(proc / 'root' / path.lstrip('/'))
        result['parameter_files'].append({'path': path, 'sha256': actual})
        require(actual == item['sha256'], f'Parameter file SHA-256 mismatch: {path}')
    require(start_time(proc) == initial and docker_state(cid, expected) == state
            and sha(proc / 'exe') == result['exe_sha256']
            and (proc / 'cmdline').read_bytes().rstrip(b'\0').decode().split('\0') == argv
            and collect_libraries(proc, libraries) == result['libraries'],
            'Process, mappings or container changed during inspection')
    check_cgroup(proc, cid)
    require(interfaces(proc) == initial_interfaces, 'Network interfaces changed during inspection')
    require(inspect_mounts(proc, mounts) == effective_mounts, 'Effective mounts changed during inspection')
    for item in result['parameter_files']:
        require(sha(proc / 'root' / item['path'].lstrip('/')) == item['sha256'],
                f"Parameter file changed during inspection: {item['path']}")
    require(start_time(proc) == initial, 'Process changed during final inspection')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', type=Path, required=True)
    parser.add_argument('--manifest-sha256', required=True)
    parser.add_argument('--output', type=Path, required=True, help='New JSON report')
    args = parser.parse_args(argv)
    result = {'snapshot': 'FAIL', 'e1': 'NOT TESTED',
              'full_window_vision_egress': 'NOT TESTED',
              'applied_parameters': 'NOT TESTED', 'disarmed_heartbeat': 'NOT TESTED',
              'target_cleanup': 'NOT TESTED'}
    if os.path.lexists(args.output):
        raise FileExistsError(args.output)
    with tempfile.NamedTemporaryFile(mode='w', dir=args.output.parent, delete=False) as output:
        temporary = Path(output.name)
    try:
        try:
            fd = os.open(args.manifest, os.O_RDONLY | os.O_NONBLOCK | os.O_CLOEXEC)
            with os.fdopen(fd, 'rb') as manifest:
                require(stat.S_ISREG(os.fstat(manifest.fileno()).st_mode),
                        'Manifest must be a regular file')
                raw = manifest.read(1024 * 1024 + 1)
            require(len(raw) <= 1024 * 1024, 'Manifest exceeds inspection limit')
            actual = hashlib.sha256(raw).hexdigest()
            result['manifest_sha256'] = actual
            require(actual == args.manifest_sha256, 'Manifest SHA-256 mismatch')
            expected = json.loads(raw)
            require(expected['schema'] == 1, 'Unsupported manifest schema')
            inspect(expected, result)
            result['snapshot'] = 'PASS'
        except (OSError, ValueError, KeyError, TypeError, IndexError, subprocess.SubprocessError) as error:
            result['error'] = str(error)
            if isinstance(error, subprocess.CalledProcessError):
                result['command_exit'] = error.returncode
                result['command_stderr'] = error.stderr
        temporary.write_text(json.dumps(result, indent=2) + '\n')
        os.link(temporary, args.output)  # Atomic publication without replacing another report.
    finally:
        temporary.unlink()
    return int(result['snapshot'] != 'PASS')


if __name__ == '__main__':
    sys.exit(main())
