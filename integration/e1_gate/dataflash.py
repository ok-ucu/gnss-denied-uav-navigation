"""Dependency-free ArduPilot DataFlash reader for the E1/E3/E4 FCU-side witness.

The FCU's own log is the only observation point that covers every MAVLink
input (all SITL serial ports) for the whole window from boot to stop. With
VISO_TYPE != 0 ArduPilot logs every received VISION_POSITION_ESTIMATE,
VISION_SPEED_ESTIMATE and ODOMETRY as VISP/VISV/VISO, so "zero VIS* rows" is
a sensitive negative only when the log also proves VISO_TYPE != 0.

Offline only. Never connects to an FCU.
"""
import hashlib
import math
import re
from pathlib import Path
import struct

HEAD = b'\xa3\x95'
FMT_TYPE = 128
FORMAT_CHARS = {
    'a': '32h', 'b': 'b', 'B': 'B', 'h': 'h', 'H': 'H', 'i': 'i', 'I': 'I',
    'f': 'f', 'd': 'd', 'n': '4s', 'N': '16s', 'Z': '64s', 'c': 'h', 'C': 'H',
    'e': 'i', 'E': 'I', 'L': 'i', 'M': 'B', 'q': 'q', 'Q': 'Q',
}
SCALED = {'c': 100.0, 'C': 100.0, 'e': 100.0, 'E': 100.0, 'L': 1e7}
VISION_PREFIX = 'VIS'
EV_ARMED = 10


def _text(raw):
    return raw.split(b'\0', 1)[0].decode('ascii', 'replace')


class Format:
    def __init__(self, mtype, length, name, fmt, columns):
        self.type, self.length, self.name, self.fmt = mtype, length, name, fmt
        self.columns = columns.split(',') if columns else []
        try:
            self.struct = struct.Struct('<' + ''.join(FORMAT_CHARS[c] for c in fmt))
        except KeyError as exc:
            raise ValueError('Unsupported DataFlash format char in %s: %s' % (name, exc))
        if self.struct.size + 3 != length:
            raise ValueError('DataFlash FMT length mismatch for ' + name)
        if len(self.columns) != len(fmt):
            raise ValueError('DataFlash FMT column count mismatch for ' + name)

    def decode(self, payload):
        values = self.struct.unpack(payload)
        row, index = {}, 0
        for column, char in zip(self.columns, self.fmt):
            value = values[index] if char != 'a' else list(values[index:index + 32])
            index += 32 if char == 'a' else 1
            if char in 'nNZ':
                value = _text(value)
            elif char in SCALED:
                value = value / SCALED[char]
            row[column] = value
        return row


FMT_FORMAT = Format(FMT_TYPE, 89, 'FMT', 'BBnNZ', 'Type,Length,Name,Format,Columns')


def read(data):
    """Yield (name, row). Returns stats via the generator's StopIteration value."""
    formats = {FMT_TYPE: FMT_FORMAT}
    offset = skipped = 0
    truncated = False
    size = len(data)
    while offset + 3 <= size:
        if data[offset:offset + 2] != HEAD:
            offset += 1
            skipped += 1
            continue
        fmt = formats.get(data[offset + 2])
        if fmt is None:
            offset += 1
            skipped += 1
            continue
        if offset + fmt.length > size:
            truncated = True
            break
        row = fmt.decode(data[offset + 3:offset + fmt.length])
        offset += fmt.length
        if fmt.type == FMT_TYPE:
            formats[row['Type']] = Format(row['Type'], row['Length'], row['Name'],
                                          row['Format'], row['Columns'])
        yield fmt.name, row
    if offset < size and not truncated and size - offset < 3:
        truncated = True
    return dict(bytes=size, skipped_bytes=skipped, truncated_tail=truncated)


def parse_parm_file(text):
    """ArduPilot defaults syntax: NAME VALUE or NAME,VALUE; '#' comments; last wins."""
    values = {}
    for number, line in enumerate(text.splitlines(), 1):
        line = line.split('#', 1)[0].strip()
        if not line:
            continue
        parts = line.replace(',', ' ').replace('\t', ' ').split()
        if len(parts) != 2:
            raise ValueError('Malformed parameter line %d: %r' % (number, line))
        value = float(parts[1])
        if not math.isfinite(value):
            raise ValueError('Non-finite parameter value on line %d' % number)
        values[parts[0]] = value
    return values


def merge_parm_files(texts):
    merged, origin = {}, {}
    for index, text in enumerate(texts):
        for name, value in parse_parm_file(text).items():
            merged[name] = value
            origin[name] = index
    return merged, origin


def same_float32(a, b):
    fa = struct.unpack('<f', struct.pack('<f', a))[0]
    fb = struct.unpack('<f', struct.pack('<f', b))[0]
    return fa == fb or math.isclose(fa, fb, rel_tol=1e-6, abs_tol=1e-6)


def bin_identity(data):
    return dict(log_size=len(data), log_sha256=hashlib.sha256(data).hexdigest())


def attested_coverage(last_us, last_dsf_us, attestation, *, container_id, log_name, data):
    """Check that a consistent stop report and the BIN cover the checks."""
    if (not isinstance(attestation, dict) or attestation.get('schema') != 3 or
            not isinstance(container_id, str) or not re.fullmatch(r'[0-9a-f]{64}', container_id) or
            attestation.get('container_id') != container_id or
            not log_name or attestation.get('log_name') != log_name or
            type(attestation.get('log_size')) is not int or
            any(attestation.get(key) != value for key, value in bin_identity(data).items())):
        return False
    target = attestation.get('target_time_us')
    exit_code = attestation.get('exit_code')
    return (attestation.get('stop') == 'GRACEFUL' and attestation.get('coverage') == 'PASS' and
            attestation.get('exit_marker_seen') is True and attestation.get('drain_marker_seen') is True and
            attestation.get('oom_killed') is False and not attestation.get('drain_error') and
            type(attestation.get('docker_stop_exit')) is int and attestation['docker_stop_exit'] == 0 and
            type(exit_code) is int and exit_code == 0 and
            type(target) is int and target > 0 and
            last_us is not None and last_us >= target and
            last_dsf_us is not None and last_dsf_us >= target)


def analyze(data, expected, origin, required_files, *, min_span_s, stop_attestation=None,
            expected_fcu_id=None, log_name=None):
    """FCU-side E1 witness. `required_files` are indices in `origin` that must all be present."""
    counts, params, texts = {}, {}, []
    armed_events = []
    vision_rows = 0
    first_us = last_us = last_dsf_us = None
    dropped = 0
    drop_samples = 0
    previous_drop_count = 0
    drop_counter_decreases = 0
    parse_error = None
    stats = dict(bytes=len(data), skipped_bytes=None, truncated_tail=None)
    reader = read(data)
    while True:
        try:
            name, row = next(reader)
        except StopIteration as stop:
            stats = stop.value
            break
        except (ValueError, KeyError, struct.error) as exc:
            parse_error = str(exc)
            break
        counts[name] = counts.get(name, 0) + 1
        stamp = row.get('TimeUS')
        if isinstance(stamp, int):
            first_us = stamp if first_us is None else min(first_us, stamp)
            last_us = stamp if last_us is None else max(last_us, stamp)
        if name == 'PARM':
            key, value = row.get('Name'), row.get('Value')
            if (not isinstance(key, str) or not key or
                    not isinstance(value, (int, float)) or not math.isfinite(value) or
                    abs(value) > 3.4028234663852886e38):
                parse_error = 'PARM record lacks a valid Name or float32 Value'
                break
            params[key] = value
        elif name.startswith(VISION_PREFIX):
            vision_rows += 1
        elif name == 'EV' and row.get('Id') == EV_ARMED:
            armed_events.append(stamp)
        elif name == 'ARM' and row.get('ArmState') == 1:
            armed_events.append(stamp)
        elif name == 'DSF':
            count = row.get('Dp')
            if not isinstance(count, int) or count < 0:
                parse_error = 'DSF record lacks a valid Dp count'
                break
            drop_samples += 1
            if isinstance(stamp, int):
                last_dsf_us = stamp if last_dsf_us is None else max(last_dsf_us, stamp)
            # DSF reports a cumulative count for the current log. Across a
            # decrease, the last observed value and the new value provide
            # a lower bound, since the old counter could have risen unseen.
            if count < previous_drop_count:
                drop_counter_decreases += 1
                dropped += count
            else:
                dropped += count - previous_drop_count
            previous_drop_count = count
        elif name == 'MSG' and len(texts) < 64:
            texts.append(row.get('Message'))
    mismatched, missing_required, missing_optional = {}, [], []
    for key, value in sorted(expected.items()):
        if key not in params:
            (missing_required if origin[key] in required_files else missing_optional).append(key)
        elif not same_float32(params[key], value):
            mismatched[key] = dict(expected=value, applied=params[key])
    span_s = None if first_us is None else (last_us - first_us) / 1e6
    viso_type = params.get('VISO_TYPE')
    framing_complete = (parse_error is None and bool(counts) and
                        stats['skipped_bytes'] == 0 and not stats['truncated_tail'])
    checks = dict(
        log_parsed=framing_complete,
        log_span=span_s is not None and span_s >= min_span_s,
        log_no_drops=dropped == 0,
        parameters_logged=bool(params),
        applied_parameters_match=bool(params) and not mismatched and not missing_required,
        vision_logging_sensitive=viso_type is not None and viso_type != 0,
        zero_vision_rows=vision_rows == 0,
        never_armed=not armed_events,
    )
    checks = {key: 'PASS' if value else 'FAIL' for key, value in checks.items()}
    if stop_attestation is not None:
        covered = framing_complete and attested_coverage(
            last_us, last_dsf_us, stop_attestation, container_id=expected_fcu_id,
            log_name=log_name, data=data)
        checks['log_covers_checks'] = 'PASS' if covered else 'NOT TESTED'
    if not dropped and (not drop_samples or not framing_complete):
        checks['log_no_drops'] = 'NOT TESTED'
    # Positive observations still count, but absence in incomplete evidence
    # cannot establish that an event did not occur.
    if (checks['log_parsed'] != 'PASS' or checks['log_no_drops'] != 'PASS' or
            checks.get('log_covers_checks', 'PASS') != 'PASS'):
        for key in ('zero_vision_rows', 'never_armed'):
            if checks[key] == 'PASS':
                checks[key] = 'NOT TESTED'
    if parse_error:
        for key in ('log_span', 'parameters_logged', 'applied_parameters_match',
                    'vision_logging_sensitive'):
            checks[key] = 'NOT TESTED'
    status = 'FAIL' if 'FAIL' in checks.values() else (
        'NOT TESTED' if 'NOT TESTED' in checks.values() else 'PASS')
    return dict(
        status=status, checks=checks, parse_error=parse_error, drop_samples=drop_samples,
        stats=stats, counts=counts, span_s=span_s, first_time_us=first_us, last_time_us=last_us,
        # This is the observed lower bound. A valid final record cannot
        # prove that no additional writes were lost after the final DSF.
        dropped_blocks=dropped if drop_samples else None,
        drop_count_is_lower_bound=True if drop_samples else None,
        drop_counter_decreases=drop_counter_decreases,
        last_dsf_drop_count=previous_drop_count if drop_samples else None,
        records_decoded=sum(counts.values()), framing_complete=framing_complete,
        vision_rows=vision_rows, armed_events=armed_events,
        viso_type=viso_type, parameter_count=len(params), mismatched=mismatched,
        missing_required=missing_required, missing_optional=missing_optional, messages=texts)


def analyze_file(path, expected, origin, required_files, *, min_span_s, stop_attestation=None,
                 expected_fcu_id=None):
    path = Path(path)
    return analyze(path.read_bytes(), expected, origin, required_files, min_span_s=min_span_s,
                   stop_attestation=stop_attestation, expected_fcu_id=expected_fcu_id,
                   log_name=path.name)
