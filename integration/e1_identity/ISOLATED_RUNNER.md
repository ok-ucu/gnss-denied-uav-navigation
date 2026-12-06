# Synthetic isolated diagnostic runner

This review candidate runs one fixed inert Python worker. It accepts an immutable
local Linux/amd64 image and an expected ELF digest. It accepts neither custom
commands nor binds, devices, endpoints, VIO, MAVROS, SITL or launch settings.
The container uses network none, filesystem read-only, no added capabilities
and no-new-privileges. The accepted inspector is invoked unchanged.

Run from a clean checkout. Supply the full reviewed commit and tree, the exact
image ID, the SHA-256 of its Python ELF and a new output directory:

```sh
python3 -B integration/e1_identity/run_isolated.py \
  --source-commit REVIEW_SHA --source-tree REVIEW_TREE \
  --image-id sha256:LOCAL_IMAGE_ID --exe-sha256 EXPECTED_SHA \
  --output /absolute/path/to/new-evidence
```

Evidence includes command vectors, raw per-command streams, exit/timeout results,
snapshot inputs and output, final container state and cleanup. The ownership
label and name are assigned before create, and removal requires the exact
container ID, name and label. Missing exit evidence or uncertain ownership
cannot produce overall PASS. Docker operations have per-call deadlines, readiness
is capped and the inspector has a separate deadline. SIGTERM/SIGINT request
unwinding. A hard process kill or unavailable daemon can leave cleanup
unconfirmed; recover via the recorded ownership label after verifying ownership.

`report.json` reports synthetic diagnostic and cleanup outcomes separately.
E1 stays NOT TESTED. This runner is intentionally limited to synthetic workers.
A real E1 process plan requires independent review of scope and evidence plus
separate runtime authorization.

Before starting the created container, the runner disables image healthchecks
and verifies the effective image, name, ID, ownership label, entrypoint,
arguments, isolation settings and absence of mounts or volumes. A snapshot
must include matching manifest and process identities. Resource removal and
clean process termination are reported separately. An interruption during stop
or evidence collection is recorded as cleanup failure; the runner attempts to
finish removal of the verified owned resource. If ownership discovery or
removal itself is interrupted, recovery remains unconfirmed. Reconciliation on
a later invocation must independently verify the saved name, token and ID.
