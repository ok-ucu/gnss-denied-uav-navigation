"""AMD64-R1 E3 clock-only route: clock admission for the native amd64 firmware
WITHOUT any vision path.

AppliedClockMapping and prepared_firmware_digest accept only the arm64
PATCHED_SHA or an inspected simulation-vision route. This route is the third
option: it admits exactly the firmware digest that the host E3 gate attested
LIVE in this run (/proc/1/exe of the owned FCU) and nothing else. It never
opens a vision route; phase1_transport refuses to combine it with vision,
capture authorization, fault injection or flight.

The permit is written by the host gate after the live identity check. Like the
simulation permit it is operator/run binding, not cryptographic attestation.
"""
import hashlib
import json
from pathlib import Path
import re

SCOPE = 'amd64-r1-e3-clock-only'
PERMIT_NAME = 'clock_only_permit.json'


def _sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def validate_permit(permit, identity, firmware_digest, scope=SCOPE):
    """Pure check of the permit against the run identity and copied firmware."""
    problems = []
    if permit.get('scope') != scope:
        problems.append('scope')
    if permit.get('run_id') != identity.get('run_id'):
        problems.append('run_id')
    if permit.get('vision_egress') is not False or permit.get('forwarding_enabled') is not False:
        problems.append('vision/forwarding must be false')
    if permit.get('live_identity') != 'PASS':
        problems.append('live identity not PASS')
    digest = permit.get('firmware_sha256')
    if not isinstance(digest, str) or not re.fullmatch('[0-9a-f]{64}', digest):
        problems.append('firmware digest format')
    elif not (digest == identity.get('firmware_sha256') == firmware_digest == permit.get('fcu_exe_sha256')):
        problems.append('firmware digest binding')
    if not re.fullmatch('[0-9a-f]{64}', str(permit.get('fcu_container_id', ''))):
        problems.append('fcu container id')
    if not str(permit.get('fcu_pid1_starttime', '')).isdigit():
        problems.append('fcu pid1 starttime')
    if problems:
        raise ValueError('%s permit rejected: %s' % ('Clock-only' if scope == SCOPE else scope, ', '.join(problems)))
    return digest


class ClockOnlyRoute:
    vision = False

    def __init__(self, run, permit_path):
        run = Path(run).resolve()
        permit_path = Path(permit_path).resolve()
        if permit_path != run / 'artifacts' / PERMIT_NAME:
            raise ValueError('Require this run\'s exact clock-only permit')
        self.permit = json.loads(permit_path.read_text())
        identity = json.loads((run / 'artifacts/run_identity.json').read_text())
        self.firmware_sha256 = validate_permit(self.permit, identity, _sha(run / 'artifacts/arducopter'))

    def accepts_firmware(self, digest):
        return digest == self.firmware_sha256


class ClockProbe:
    """Map ROS /clock labels exactly like VIO acquisitions, but never publish.

    A label waits until an applied anchor at or after it exists (never
    extrapolate), and is dropped as stale after 200 ms of host waiting, the same
    bound as queued VIO. Accepted maps prove freshness (<=200 ms) and the
    uncertainty budget (<=20 ms) because AppliedClockMapping.map enforces both.
    """

    def __init__(self, mapping, log, max_wait_ns=200_000_000, limit=64, period_ns=100_000_000):
        self.mapping, self.log = mapping, log
        self.max_wait_ns, self.limit, self.period_ns = max_wait_ns, limit, period_ns
        self.pending = []
        self.last_label_host = None
        self.stats = dict(labels=0, unverified=0, accepted=0, stale=0, refused=0, overflow=0,
                          max_uncertainty_ns=None, max_anchor_age_ns=None)

    def label(self, source_ns, host_ns):
        if not self.mapping.verified or self.mapping.broken:
            self.stats['unverified'] += 1  # labels before proof are never queued
            return
        if self.last_label_host is not None and host_ns - self.last_label_host < self.period_ns:
            return
        self.last_label_host = host_ns
        self.pending.append((source_ns, host_ns))
        self.stats['labels'] += 1
        if len(self.pending) > self.limit:
            self.pending.pop(0)
            self.stats['overflow'] += 1

    def drain(self, now_ns):
        if not self.mapping.verified or self.mapping.broken or not self.mapping.anchors:
            return
        newest = self.mapping.anchors[-1]
        keep = []
        for source_ns, queued in self.pending:
            if now_ns - queued > self.max_wait_ns:
                self.stats['stale'] += 1
                self.log(event='clock_probe', result='stale', source_ns=source_ns, waited_ns=now_ns - queued)
                continue
            if source_ns > newest['source_ns']:
                keep.append((source_ns, queued))  # wait for a later anchor; never extrapolate
                continue
            try:
                mapped = self.mapping.map(source_ns, now_ns, self.mapping.source_epoch)
            except ValueError as exc:
                self.stats['refused'] += 1
                self.log(event='clock_probe', result='refused', source_ns=source_ns, reason=str(exc))
                continue
            age = now_ns - newest['host_ns']
            self.stats['accepted'] += 1
            for key, value in (('max_uncertainty_ns', mapped['uncertainty_ns']), ('max_anchor_age_ns', age)):
                if self.stats[key] is None or value > self.stats[key]:
                    self.stats[key] = value
            self.log(event='clock_probe', result='accepted', source_ns=source_ns, fcu_ns=mapped['fcu_ns'],
                     uncertainty_ns=mapped['uncertainty_ns'], anchor_age_ns=age)
        self.pending = keep
