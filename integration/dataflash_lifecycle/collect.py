"""Run an owned synthetic writer and verify its independent completion receipt."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys
import uuid

from writer import dataflash


def collect(directory, source, *, timeout, writer=None):
    if not math.isfinite(timeout) or timeout <= 0:
        raise ValueError('timeout must be finite and positive')
    directory = directory.resolve()
    source = source.resolve()
    directory.mkdir()
    journal_id = uuid.uuid4().hex
    if writer is None:
        writer = [sys.executable, '-B', str(Path(__file__).with_name('writer.py'))]
    command = [*writer, str(directory), str(source), journal_id]
    result = dict(journal_id=journal_id, command=command, writer_exit=None,
                  timed_out=False, completion_verified=False, errors=[])
    stdout = stderr = b''
    try:
        run = subprocess.run(command, capture_output=True, timeout=timeout, check=False)
        stdout, stderr = run.stdout, run.stderr
        result['writer_exit'] = run.returncode
    except subprocess.TimeoutExpired as exc:
        stdout, stderr = exc.output or b'', exc.stderr or b''
        result['timed_out'] = True
        result['errors'].append('writer deadline exceeded; owned process killed and reaped')
    except OSError as exc:
        result['errors'].append(f'writer launch failed: {exc}')
    (directory / 'stdout.log').write_bytes(stdout)
    (directory / 'stderr.log').write_bytes(stderr)
    if result['writer_exit'] not in (None, 0):
        result['errors'].append(f'writer exit {result["writer_exit"]}')

    completion_errors = []
    log = directory / 'journal.BIN'
    data = report = None
    try:
        data = log.read_bytes()
    except OSError as exc:
        completion_errors.append(f'BIN unavailable: {exc}')
    else:
        report = dataflash.analyze(data, {}, {}, set(), min_span_s=0)
        result['analysis'] = report
    receipt_path = directory / 'completion.json'
    if receipt_path.is_file():
        try:
            receipt = json.loads(receipt_path.read_text())
        except (OSError, ValueError) as exc:
            receipt = None
            completion_errors.append(f'cannot read completion receipt: {exc}')
        if not isinstance(receipt, dict):
            completion_errors.append('completion receipt must be a JSON object')
        else:
            if receipt.get('journal_id') != journal_id or receipt.get('state') != 'closed':
                completion_errors.append('journal identity or completion state mismatch')
            if data is not None:
                if type(receipt.get('bytes')) is not int or receipt['bytes'] != len(data):
                    completion_errors.append('receipt size mismatch')
                if receipt.get('sha256') != hashlib.sha256(data).hexdigest():
                    completion_errors.append('receipt SHA-256 mismatch')
                final_dp = report['last_dsf_drop_count']
                if ('final_dp' not in receipt or type(receipt['final_dp']) is not type(final_dp)
                        or receipt['final_dp'] != final_dp):
                    completion_errors.append('receipt final Dp mismatch')
    else:
        completion_errors.append('completion receipt missing')
    result['completion_verified'] = result['writer_exit'] == 0 and not completion_errors
    result['errors'].extend(completion_errors)
    negative = bool(report and any(report['checks'][key] == 'FAIL'
                                   for key in ('log_parsed', 'log_no_drops')))
    proven = bool(report and all(report['checks'][key] == 'PASS'
                                 for key in ('log_parsed', 'log_no_drops')))
    if (negative or result['writer_exit'] not in (None, 0)
            or (completion_errors and receipt_path.exists())):
        result['verdict'] = 'FAIL'
    elif result['completion_verified'] and proven:
        result['verdict'] = 'PASS'
    else:
        result['verdict'] = 'NOT TESTED'
    (directory / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('source', type=Path)
    parser.add_argument('--timeout', type=float, default=5)
    args = parser.parse_args()
    result = collect(args.directory, args.source, timeout=args.timeout)
    print(result['verdict'])
    sys.exit({'PASS': 0, 'FAIL': 1, 'NOT TESTED': 2}[result['verdict']])
