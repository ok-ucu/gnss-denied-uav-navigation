"""Standalone synthetic DataFlash writer. No firmware or vehicle interfaces."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import struct
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'e1_gate'))
import dataflash


def publish_receipt(directory, receipt):
    pending = directory / 'completion.pending'
    with pending.open('x') as stream:
        json.dump(receipt, stream)
        stream.write('\n')
        stream.flush()
        os.fsync(stream.fileno())
    pending.rename(directory / 'completion.json')


def write_journal(directory, source, journal_id, synthetic_record=None):
    first_fault = None

    def record_fault(stage, detail):
        nonlocal first_fault
        if first_fault is None:
            first_fault = dict(journal_id=journal_id, stage=stage, detail=detail,
                               monotonic_ns=time.monotonic_ns())
            print(json.dumps(first_fault), file=sys.stderr, flush=True)

    stage = 'input'
    try:
        payload = source.read_bytes()
        # DataFlash's FMT length is one byte. Admit only record-sized input.
        if synthetic_record is not None and len(synthetic_record) <= 255:
            payload += synthetic_record
        elif synthetic_record is not None:
            record_fault('record_rejected', f'{len(synthetic_record)} bytes exceeds record limit 255')
            # Append the next cumulative sample to the synthetic stream, using
            # its own DSF layout. The rejection notice uses stderr, not BIN.
            rows = list(dataflash.read(payload))
            fmt = next(row for name, row in rows if name == 'FMT' and row['Name'] == 'DSF')
            last = [row for name, row in rows if name == 'DSF'][-1]
            stamp = max(row.get('TimeUS', 0) for _, row in rows)
            layout = dataflash.Format(fmt['Type'], fmt['Length'], fmt['Name'],
                                      fmt['Format'], fmt['Columns'])
            fields = [stamp + 1, last['Dp'] + 1] + [0] * (len(layout.columns) - 2)
            payload += dataflash.HEAD + bytes([fmt['Type']]) + layout.struct.pack(*fields)
        report = dataflash.analyze(payload, {}, {}, set(), min_span_s=0)
        stage = 'open'
        with (directory / 'journal.BIN').open('xb', buffering=0) as stream:
            stage = 'write'
            remaining = memoryview(payload)
            while remaining:
                count = stream.write(remaining)
                if not count:
                    raise OSError('Zero-byte write')
                remaining = remaining[count:]
            stage = 'sync'
            os.fsync(stream.fileno())
            stage = 'close'
        stage = 'receipt'
        publish_receipt(directory, dict(journal_id=journal_id, state='closed',
                        bytes=len(payload), sha256=hashlib.sha256(payload).hexdigest(),
                        final_dp=report['last_dsf_drop_count']))
    except (OSError, ValueError, KeyError, StopIteration, IndexError, struct.error) as exc:
        record_fault(stage, str(exc))
        if first_fault['stage'] != stage:
            print(f'{stage}: {exc}', file=sys.stderr, flush=True)
        return 1
    return 0


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('source', type=Path)
    parser.add_argument('journal_id')
    parser.add_argument('--reject', action='store_true')
    args = parser.parse_args()
    sys.exit(write_journal(args.directory, args.source, args.journal_id, bytes(256) if args.reject else None))
