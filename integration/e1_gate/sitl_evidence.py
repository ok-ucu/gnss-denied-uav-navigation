"""Read SITL evidence and classify recorded stop metadata."""
import json
from pathlib import Path

import dataflash

# Exact spelling of ArduPilot 9279df6 HAL_SITL_Class.cpp:269.
EXIT_MARKER = 'Exitting'
ATTESTATION = 'SITL_STOP.json'
TRACE = 'applied.csv'
TRACE_MICROS, TRACE_HOST_NS = 5, 6   # columns written by instrumentation.patch


def trace_target_us(path, checks_end_ns):
    """micros64 of the first complete trace row whose host monotonic >= checks_end_ns."""
    try:
        data = Path(path).read_bytes()
    except OSError:
        return None
    for line in data[:data.rfind(b'\n') + 1].splitlines():
        fields = line.split(b',')
        try:
            if len(fields) == 9 and int(fields[TRACE_HOST_NS]) >= checks_end_ns:
                return int(fields[TRACE_MICROS])
        except ValueError:
            continue
    return None


def log_tail(path):
    """Last complete record time and last DSF time of a (possibly growing) BIN."""
    data = Path(path).read_bytes()
    last_us = last_dsf_us = None
    parse_error = None
    stats = dict(bytes=len(data), skipped_bytes=None, truncated_tail=None)
    reader = dataflash.read(data)
    while True:
        try:
            name, row = next(reader)
        except StopIteration as stop:
            stats = stop.value
            break
        except (ValueError, KeyError) as exc:
            parse_error = str(exc)
            break
        stamp = row.get('TimeUS')
        if isinstance(stamp, int):
            last_us = stamp if last_us is None else max(last_us, stamp)
            if name == 'DSF':
                last_dsf_us = stamp if last_dsf_us is None else max(last_dsf_us, stamp)
    return dict(stats, last_complete_time_us=last_us, last_dsf_time_us=last_dsf_us,
                parse_error=parse_error)


def single_log(log_dir):
    logs = sorted(Path(log_dir).glob('*.BIN')) + sorted(Path(log_dir).glob('*.bin'))
    if len(logs) != 1:
        raise ValueError('expected exactly one DataFlash log in %s, found %d' % (log_dir, len(logs)))
    return logs[0]


def attest(final_row, logs_text, coverage, *, grace_s, stop_exit, checks_ended_ns):
    """Pure verdict: GRACEFUL only for ExitCode 0, no OOM, stopped and the SITL exit line."""
    state = final_row.get('State') if isinstance(final_row, dict) else None
    state = state if isinstance(state, dict) else {}
    marker = EXIT_MARKER in (logs_text or '')
    graceful = (stop_exit == 0 and state.get('ExitCode') == 0 and state.get('OOMKilled') is False and
                state.get('Running') is False and state.get('Pid') == 0 and marker)
    return dict(
        schema=2, stop='GRACEFUL' if graceful else 'NOT GRACEFUL',
        coverage=coverage['status'], target_time_us=coverage.get('target_time_us'),
        target_source='first applied.csv micros64 with host CLOCK_MONOTONIC >= checks end',
        container_id=final_row.get('Id') if isinstance(final_row, dict) else None,
        checks_ended_monotonic_ns=checks_ended_ns, started_at=state.get('StartedAt'),
        finished_at=state.get('FinishedAt'), grace_s=grace_s, docker_stop_exit=stop_exit,
        exit_code=state.get('ExitCode'), oom_killed=state.get('OOMKilled'), exit_marker_seen=marker,
        drain_waited_s=coverage.get('waited_s'), drain_tail=coverage.get('tail'),
        drain_error=coverage.get('error'),
        note='A cut final DataFlash record is expected after a SITL stop; see sitl_stop.py docstring.')


def load_attestation(evidence):
    path = Path(evidence) / ATTESTATION
    try:
        data = json.loads(path.read_text())
    except (OSError, ValueError):
        return None
    return data if isinstance(data, dict) else None
