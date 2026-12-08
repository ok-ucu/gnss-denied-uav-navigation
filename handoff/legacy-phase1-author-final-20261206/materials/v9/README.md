# Legacy V9 · DISARMED source-validation evidence · 2026-12-06

**Phase 1 HOLD.** Local no-derotation runtime run `20261206-v9disarmed1` passed **62/62** with launcher exit 0. Gazebo and SITL started, DISARMED heartbeat and isolated local ROS delivery passed, and both containers exited 0. The 60.049 s capture delivered 310/310 estimates, with maximum gaps of 268.289 ms at the publisher and 268.664 ms at the receiver.

| Review branch | Commit | Git tree | Successful local DISARMED runtime |
|---|---|---|---|
| review/legacy-v9-no-derotation-20261206 | 4d12cbbdee58192d2fb886992c558ee764ca3cc1 | d879d5918d720abf2c5baf084b24f2770257c72e | PASS |
| review/legacy-v9-derotation-20261206 | 83e47b301feb7693b60659d331365a32d85d71ea | 77d5bea7d233fdb9d22738a6ff594a7f5bd0a131 | NOT TESTED |

ARM and flight were outside this run. EKF3 fusion, MAVROS transport and physical hardware are NOT TESTED. The historical vioprobe4 trigger remains unknown.

## Evidence

- `V9_ENGINEERING_HANDOFF.md`, `VALIDATION.md` and `offline/` preserve the offline review, historical suite results and both clean identity reruns.
- `preflight/` preserves the pre-execution status and identities.
- `runtime/run/evidence/source-probe/SOURCE_RESULT.json` is the complete 62-check result. `runtime/run/evidence/SOURCE_RUNTIME_RESULT.json` records startup, VIO and cleanup. `runtime/run/evidence/` contains heartbeat, publisher, observer, sensor and IPC artifacts. `runtime/` also contains full terminal streams and container exit states.
- `author/` preserves the author reports, launch outputs, matrix logs, source identity descriptions and extracted result files for the supplied runs, including the seven successful and five unsuccessful v9 reports. Those are author-run results. The original nested capture archives remain in the local author ZIP.
- `MANIFEST.tsv` records sizes and `SHA256SUMS` records publication-file integrity.

The exact historical launcher invocation is retained in `runtime/launcher.log` and `runtime/run-once.sh`.

```bash
export PHASE1_SOURCE_SHA=4d12cbbdee58192d2fb886992c558ee764ca3cc1
python3 -B integration/linux_gpu/run_source_runtime.py --run-id 20261206-v9disarmed1 --ros-domain 123 --egl-vendor-file /usr/share/glvnd/egl_vendor.d/10_nvidia.json --execute --probe
```

The first argument-validation failure happened before starting containers. Its exact invocation and output are preserved separately.

## Original evidence retained locally

- `/home/solomiia/Downloads/changed-files-20261206.zip` (867591885 bytes), SHA-256 `f36436ab3a9db035d4e3aacd941e6bfa1e257138f8b0c9942077216220c486c4`. The original ZIP, its nested raw captures and build contexts remain local due to size.
- `/home/solomiia/visual/V9_DISARMED_RUNTIME_20261206.zip`, SHA-256 `22e4296c5600c6a9dc6a584628619b916eb467c2a6bcc6cee81e922737b3f5e7`. The original ZIP and personal authorization record remain local. The successful runtime evidence is published as individual files; the model-contact email was redacted in the publication copy of `model.config`.
