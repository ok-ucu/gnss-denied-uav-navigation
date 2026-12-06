# Passive E1 identity snapshot · review candidate

This standalone utility reads Docker inspect/top and host procfs. It never invokes a launcher, starts targets or sends control/navigation traffic. Run it only on an already approved isolated target. The CLI requires a clean source checkout and a separately supplied digest of the reviewed JSON manifest.

Manifest schema 1 requires `source_commit`, `source_tree`, full `container_id`, immutable `image_id`, `exe_sha256`, `mounts` (objects with `source` and `destination`), ordered `parameter_files` (objects with `path` and `sha256`), and `libraries` (absolute mapped paths to SHA-256). Optional `host_pid` selects a Docker top member; omission selects the container init PID. Docker must be local to the inspected host and procfs reads must be authorized there. Only network-none targets with declared read-only bind mounts are supported. The output path must be new.

```sh
timeout 30s python3 -B integration/e1_identity/inspect_identity.py \
  --manifest reviewed-snapshot.json --manifest-sha256 REVIEWED_SHA256 --output snapshot.json
```

The snapshot detects mismatched image IDs, process changes, unsafe Docker configuration, inconsistent mounts, duplicate/changed executable mappings, SHA mismatch and ordered `--defaults` discrepancies. A mapping is verified against its device and inode before hashing the backing file. That hash covers backing bytes, not relocated memory. Each Docker operation times out after eight seconds. The enclosing timeout bounds the overall CLI; interrupted capture is not a PASS.

A snapshot PASS only describes observed identity and isolation at inspection time. The report explicitly leaves full-window zero-vision evidence, applied parameter values, DISARMED heartbeat, target shutdown and E1 adjudication NOT TESTED. A separate reviewed orchestrator/witness is still required for those. No admission bit changes or target teardown are available in the inspector. Reports include raw process arguments; review them before external publication.

Unit tests run with `python3 -B -m unittest discover -s integration/e1_identity -p 'test_inspect_identity.py'`. For an explicit Docker fixture, `python3 -B integration/e1_identity/test_container.py sha256:LOCAL_IMAGE_ID` starts only a short-lived synthetic Python sleeper in network none. The fixture tracks its own immutable ID, removes only that ID and checks daemon state with bounded commands. It requires host access to the fixture's procfs entries. It never uses a simulated or physical FCU.

The inspector pins Docker CLI calls to `unix:///var/run/docker.sock` and requires the init and inspected PIDs to have a matching container ID in local procfs cgroups. It checks both Docker mount metadata and the process's effective declared bind mounts. Bind sources must contain only regular files and directories, without symlinks, sockets, devices or nested effective mounts. Final checks repeat the network, mount and parameter observations. A snapshot remains non-atomic and cannot attest historical isolation. Reports are published atomically at a new path. An interrupted run without a report provides no evidence.

The fixture labels resources before creation and attempts bounded reconciliation by exact ownership even if the create response is lost. Unknown ownership or an unconfirmed create outcome fails explicitly. Run all synthetic regressions with `python3 -B -m unittest discover -s integration/e1_identity -p 'test_*.py'`.
