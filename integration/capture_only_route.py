"""AMD64-R1 E4 capture-only route: the full VIO -> interlock -> MAVROS -> wire
chain for the native amd64 firmware, with NO vision path to the FCU.

The default capture contract (phase1_transport without a route) accepts only the
admitted arm64 legacy candidate. This route admits exactly the firmware digest the
host E4 gate attested LIVE in this run (/proc/1/exe of the owned FCU), like
clock_only_route for E3. Unlike E3 the transport subscribes to VIO, authorizes a
reference, publishes to MAVROS and checks every VISION_* packet on the wire; it
never forwards one (fcu_allowed admits TIMESYNC only). phase1_transport refuses to
combine it with the simulation vision permit, flight, clock-only, capture reference
initialization or fault injection.

The permit is written by the host gate after the live identity check. It is
operator/run binding, not cryptographic attestation.
"""
import json
from pathlib import Path

from clock_only_route import _sha, validate_permit

SCOPE = 'amd64-r1-e4-capture-only'
PERMIT_NAME = 'capture_only_permit.json'


class CaptureOnlyRoute:
    vision = False

    def __init__(self, run, permit_path):
        run = Path(run).resolve()
        permit_path = Path(permit_path).resolve()
        if permit_path != run / 'artifacts' / PERMIT_NAME:
            raise ValueError('Require this run\'s exact capture-only permit')
        self.permit = json.loads(permit_path.read_text())
        identity = json.loads((run / 'artifacts/run_identity.json').read_text())
        self.firmware_sha256 = validate_permit(self.permit, identity, _sha(run / 'artifacts/arducopter'), SCOPE)

    def accepts_firmware(self, digest):
        return digest == self.firmware_sha256
