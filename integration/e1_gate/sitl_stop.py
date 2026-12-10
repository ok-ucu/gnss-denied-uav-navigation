"""SITL stop protocol for the AMD64-R1 gates (E1, E2, E3).

Why: unpatched ArduPilot SITL at 9279df6 handles SIGTERM by setting a flag;
the main loop then calls exit(0) without draining the logger's write buffer
(HAL_SITL_Class.cpp:161-174, 268-270). The logger writes 512-byte aligned
chunks (AP_Logger_File.cpp 926-1046), so that stop almost always cuts the
final DataFlash record. linux_gpu/SITL_LOG_DRAIN_ON_EXIT.patch makes the exit
path write the whole buffer (whole records) and close the log first, then
print "Logger drained on exit: N bytes" before "Exitting". GRACEFUL requires
both lines; the analyzer still requires a complete tail.

What this module proves instead, without sending any MAVLink byte:
1. Coverage: the R1 FCU firmware writes evidence/applied.csv
   (GNSS_EXPERIMENT_TRACE, instrumentation.patch) with AP_HAL::micros64(),
   the DataFlash TimeUS base, and the host CLOCK_MONOTONIC. The first trace
   row at or after the moment the checks ended gives an FCU time at least as
   late as that moment (target). Before the stop the FCU keeps running until
   its BIN holds complete records and a DSF drop-counter sample stamped at or
   after the target. No trace row -> coverage NOT TESTED (fail closed).
2. Graceful exit: the FCU container is stopped by its full ID with a long
   grace period; afterwards ExitCode 0, no OOM kill and the SITL "Exitting"
   line prove the SIGTERM path, not SIGKILL (ExitCode 137).

The result is written to evidence/SITL_STOP.json and every command to
evidence/sitl-stop-commands.jsonl. The drain reports observed coverage.
Final BIN integrity and drop checks remain in the analyzer. An interruption (SIGTERM/Ctrl+C) during the drain skips straight to
the stop and is re-raised afterwards.

CLI (manual stop when a gate died after its checks, Linux host only):
  python3 -B integration/e1_gate/sitl_stop.py --run-dir RUN --container FULL_ID
"""
import argparse
import json
from pathlib import Path
import re
import subprocess
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))
from dataflash import bin_identity
from sitl_evidence import ATTESTATION, TRACE, attest, log_tail, single_log, trace_target_us

GRACE_S = 30
POLL_S = 1.0
MAX_DRAIN_S = 900
STALL_S = 120   # neither the trace nor the BIN grew: the FCU stopped (e.g. physics died)


def progress(run_dir):
    """Sizes of the FCU trace and BIN files; unchanged sizes mean the FCU logs nothing."""
    files = [run_dir / 'evidence' / TRACE, *sorted((run_dir / 'state/fcu/logs').glob('*.BIN'))]
    return tuple(f.stat().st_size if f.is_file() else -1 for f in files)


def wait_for_coverage(run_dir, checks_end_ns, max_drain_s, *, clock=time.monotonic, sleep=time.sleep,
                      poll_s=POLL_S, stall_s=STALL_S):
    """Poll trace and BIN until complete records and a DSF sample reach the target."""
    run_dir = Path(run_dir)
    started = changed = clock()
    target = tail = error = seen = None
    while True:
        try:
            now = progress(run_dir)
            if now != seen:
                seen, changed = now, clock()
            if target is None:
                target = trace_target_us(run_dir / 'evidence' / TRACE, checks_end_ns)
            if target is None:
                error = 'no FCU trace row at or after the checks end yet'
            else:
                tail = log_tail(single_log(run_dir / 'state/fcu/logs'))
                error = None
                if (tail['parse_error'] is None and tail['skipped_bytes'] == 0 and
                        (tail['last_complete_time_us'] or -1) >= target and
                        (tail['last_dsf_time_us'] or -1) >= target):
                    return dict(status='PASS', target_time_us=target, waited_s=clock() - started, tail=tail)
        except (OSError, ValueError) as exc:
            error = str(exc)
        if clock() - started >= max_drain_s:
            return dict(status='NOT TESTED', target_time_us=target, waited_s=clock() - started, tail=tail,
                        error=error or 'log did not reach the checks-end time before the drain limit')
        if clock() - changed >= stall_s:
            return dict(status='NOT TESTED', target_time_us=target, waited_s=clock() - started, tail=tail,
                        error='FCU trace and log stopped growing for %d s: %s' % (stall_s, error or 'no coverage'))
        sleep(poll_s)


def check_owner(row, run_dir):
    """Manual use: the container must be this run's FCU (service label and run bind mount)."""
    labels = ((row.get('Config') or {}).get('Labels') or {})
    binds = [m for m in row.get('Mounts') or [] if m.get('Destination') == '/run/integration']
    if labels.get('com.docker.compose.service') != 'fcu':
        raise ValueError('container is not a compose fcu service')
    source = binds[0].get('Source') if len(binds) == 1 and binds[0].get('Type') == 'bind' else None
    if not isinstance(source, str) or not source or not Path(source).is_absolute():
        raise ValueError('container has no unambiguous run bind mount at /run/integration')
    if Path(source).resolve() != Path(run_dir).resolve():
        raise ValueError('container does not mount this run directory at /run/integration')


def stop_sitl(container_id, run_dir, evidence, *, checks_ended_ns=None, grace_s=GRACE_S,
              max_drain_s=MAX_DRAIN_S, require_owner=False, drain=True, run=subprocess.run,
              clock=time.monotonic, sleep=time.sleep, mono_ns=time.monotonic_ns):
    """Drain, stop the FCU by full ID, attest. Always attempts the stop; never removes.

    drain=False (the checks did not complete: violation, failure, interruption)
    stops at once; coverage is then NOT TESTED.
    """
    if not re.fullmatch('[0-9a-f]{64}', container_id or ''):
        raise ValueError('full 64-hex FCU container ID required')
    evidence = Path(evidence)
    checks_ended_ns = mono_ns() if checks_ended_ns is None else checks_ended_ns
    audit = (evidence / 'sitl-stop-commands.jsonl').open('a')

    def docker(args, timeout):
        record: dict = dict(command=['docker', *args], monotonic_start_ns=mono_ns(), exit=None)
        try:
            answer = run(record['command'], capture_output=True, text=True, timeout=timeout)
            record['exit'] = answer.returncode
            return answer
        except subprocess.TimeoutExpired:
            record['exit'] = 'timeout'
            raise
        finally:
            record['monotonic_end_ns'] = mono_ns()
            audit.write(json.dumps(record) + '\n')
            audit.flush()

    def inspect():
        answer = docker(['inspect', '--type', 'container', container_id], 15)
        if answer.returncode:
            raise RuntimeError('docker inspect failed: ' + answer.stderr.strip())
        rows = json.loads(answer.stdout)
        if (not isinstance(rows, list) or len(rows) != 1 or not isinstance(rows[0], dict) or
                rows[0].get('Id') != container_id):
            raise RuntimeError('docker inspect returned an unexpected container')
        return rows[0]

    if require_owner:
        # The manual path has no previously verified ownership record.
        # Refuse before any stop if inspection or ownership proof fails.
        try:
            owned_row = inspect()
            check_owner(owned_row, run_dir)
        except BaseException as exc:
            audit.close()
            if not isinstance(exc, Exception):
                raise
            raise ValueError('Cannot confirm FCU ownership: ' + str(exc)) from exc

    interrupted = None
    coverage = dict(status='NOT TESTED', target_time_us=None, error='FCU was not running at drain start')
    try:
        row = owned_row if require_owner else inspect()
        if not drain:
            coverage = dict(coverage, error='drain skipped: the checks did not complete')
        elif (row.get('State') or {}).get('Running') is True:
            coverage = wait_for_coverage(run_dir, checks_ended_ns, max_drain_s, clock=clock, sleep=sleep)
    except Exception as exc:
        coverage = dict(coverage, error=str(exc))
    except BaseException as exc:  # SIGTERM/Ctrl+C: stop now, re-raise after the stop
        interrupted = exc
        coverage = dict(coverage, status='NOT TESTED', error='drain interrupted: ' + type(exc).__name__)
    stop_exit = 'not run'
    final, logs_text = {}, ''
    try:
        try:
            stop_exit = docker(['stop', '--time', str(grace_s), container_id], grace_s + 15).returncode
        except subprocess.TimeoutExpired:
            stop_exit = 'timeout'
        except Exception as exc:  # e.g. docker CLI missing: still attest (NOT GRACEFUL)
            stop_exit = 'error: ' + str(exc)
        try:
            final = inspect()
            logs = docker(['logs', container_id], 30)
            output = (logs.stdout or '') + '\n' + (logs.stderr or '')
            (evidence / 'sitl-stop-logs.txt').write_text(output)
            if logs.returncode:
                raise RuntimeError('docker logs failed with exit %d' % logs.returncode)
            logs_text = output
        except Exception as exc:
            coverage = dict(coverage, error=str(coverage.get('error') or '') + '; post-stop evidence: ' + str(exc))
    except BaseException as exc:  # interrupted during the stop itself: attest what is known, re-raise
        interrupted = interrupted or exc
        coverage = dict(coverage, error=str(coverage.get('error') or '') + '; stop interrupted: ' +
                        type(exc).__name__)
    report = attest(final, logs_text, coverage, grace_s=grace_s, stop_exit=stop_exit,
                    checks_ended_ns=checks_ended_ns)
    try:
        if report['stop'] == 'GRACEFUL' and report['coverage'] == 'PASS':
            try:
                path = single_log(Path(run_dir) / 'state/fcu/logs')
                report.update(log_name=path.name, **bin_identity(path.read_bytes()))
            except (OSError, ValueError) as exc:
                report.update(coverage='NOT TESTED', drain_error='final BIN unavailable: ' + str(exc))
        (evidence / ATTESTATION).write_text(json.dumps(report, indent=2, default=str) + '\n')
    finally:
        audit.close()
        if interrupted is not None:
            raise interrupted  # never swallowed by a failed evidence write
    return report


def fcu_from_records(records):
    """Full ID of the single FCU in docker inspect rows (compose service label 'fcu')."""
    ids = [r['Id'] for r in records
           if ((r.get('Config') or {}).get('Labels') or {}).get('com.docker.compose.service') == 'fcu']
    if len(ids) != 1:
        raise ValueError('expected exactly one FCU container, found %d' % len(ids))
    return ids[0]


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--run-dir', type=Path, required=True)
    p.add_argument('--container', required=True, help='full 64-hex FCU container ID of this run')
    p.add_argument('--grace-s', type=int, default=GRACE_S)
    p.add_argument('--max-drain-s', type=float, default=MAX_DRAIN_S)
    args = p.parse_args(argv)
    if sys.platform != 'linux':
        print('Linux Docker host required', file=sys.stderr)
        return 2
    evidence = args.run_dir / 'evidence'
    if (evidence / ATTESTATION).exists():
        print('Refuse to overwrite ' + str(evidence / ATTESTATION), file=sys.stderr)
        return 2
    try:
        report = stop_sitl(args.container, args.run_dir, evidence, grace_s=args.grace_s,
                           max_drain_s=args.max_drain_s, require_owner=True)
    except ValueError as exc:
        print('Refused: ' + str(exc), file=sys.stderr)
        return 2
    print(json.dumps({k: report[k] for k in ('stop', 'coverage', 'exit_code', 'exit_marker_seen')}))
    return 0 if report['stop'] == 'GRACEFUL' and report['coverage'] == 'PASS' else 2


if __name__ == '__main__':
    sys.exit(main())
