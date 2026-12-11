# E1 gate · AMD64-R1

Standard E1 entry point for the amd64 integrated stack. Decisions, procedure,
E1–E5 criteria and admission rules: [AMD64_R1_DECISIONS_UK.md](AMD64_R1_DECISIONS_UK.md).

- `AMD64_R1_MANIFEST.json` – supported configuration; the gate requires its SHA-256.
- `run_e1_gate.py` – starts only `physics` + `fcu` of `phase1.compose.yaml` (NVIDIA overlay),
  proves isolation, live identity, applied parameters, DISARMED and zero vision ingress
  (FCU DataFlash with `VISO_TYPE 1`), stops only owned containers by full ID.
  Without `--execute` it prepares only. `--execute` runs; no approval file is needed
  (optional `--approval`, see `E1_APPROVAL.template.json`). Exit 0 PASS, 1 FAIL, 2 BLOCKED/NOT TESTED.
- `run_e2_r1.py` – E2 for R1: the accepted V9 source-only harness with only the FCU's third
  parameter file changed to `externalnav.parm`; adds FCU-side PARM/zero-vision/firmware checks.
  See [AMD64_R1_E2_DECISION_UK.md](AMD64_R1_E2_DECISION_UK.md). `--execute` runs; `--approval` is optional.
- `run_e3_r1.py` – E3 clock-only session (physics+FCU+transport, no VIO/vision) using
  `integration/clock_only_route.py`; overlay maps attestation, clock probe, reset re-anchoring.
  See [AMD64_R1_E3_DECISION_UK.md](AMD64_R1_E3_DECISION_UK.md). `--execute` runs; `--approval` is optional.
- `run_e4_r1.py` – E4 capture-only session (physics+FCU+VIO+transport, `--isolated-imu`) using
  `integration/capture_only_route.py`: VIO -> interlock -> MAVROS -> wire checked, zero FCU vision.
  See [AMD64_R1_E4_DECISION_UK.md](AMD64_R1_E4_DECISION_UK.md). `--execute` runs; `--approval` is optional.
- `run_e5_r1.py` – E5 DISARMED vision ingress/fusion on the same session (`--simulation-disarmed-vision`
  route): DataFlash VISP/VISV, ExternalNav, innovations, dropout/recovery, GT error.
  See [AMD64_R1_E5_DECISION_UK.md](AMD64_R1_E5_DECISION_UK.md). `--execute` runs; `--approval` is optional.
- `vio_session.py` – shared E4/E5 session: four-container isolation, mount, sensors, transport windows.
- `dataflash.py` – dependency-free DataFlash reader and E1 witness analysis.
- `sitl_stop.py` – SITL stop protocol used by E1–E5 before the owned stop: keeps the FCU running
  until its BIN covers the end of the checks (FCU trace `evidence/applied.csv`), stops the FCU first by
  full ID (`docker stop --time 30`), then physics, and writes `evidence/SITL_STOP.json`
  (GRACEFUL = ExitCode 0, no OOM, SITL `Exitting` line). The gates pass this attestation to
  `dataflash.py`; DataFlash integrity also requires `log_covers_checks` = PASS. Missing or
  contradictory attestation gives NOT TESTED. Acceptance criteria are unchanged: a cut final record
  still fails `log_parsed`. The FCU firmware carries `linux_gpu/SITL_LOG_DRAIN_ON_EXIT.patch`: on
  SIGTERM SITL writes the whole logger buffer and closes the BIN before `exit(0)`; GRACEFUL also
  requires its `Logger drained on exit:` line. `linux_gpu/SITL_STARTUP_FMT_NO_DROP.patch` removes the
  startup `SIM2` format drop (`DSF.Dp=1` at log open); the zero-drop criterion is unchanged. Manual use after a crashed gate:
  `python3 -B integration/e1_gate/sitl_stop.py --run-dir RUN --container FULL_ID`.
- `rebuild_fcu_image.sh` – on the Linux amd64 stand: builds the FCU image with both log patches,
  exports its build records, creates a runtime candidate (`runtime_candidate.py`; MAVROS record and
  overlay exported from the manifest transport image, or reused from an optional `--base-candidate`) and points the
  manifest at the new FCU image and firmware (`update_fcu_manifest.py`; physics, transport and overlay
  unchanged, the old FCU image is retired). Review and commit the manifest before running the gates.
- `rebuild_physics_image.sh` – on the Linux amd64 stand: builds the physics image from
  `linux_gpu/Camera.Dockerfile` (pinned plugin with the world-reset fix that E3 needs), checks the fix in
  the image, creates a runtime candidate from the manifest FCU/transport records and points the manifest at
  the new physics image (`update_fcu_manifest.py --kind physics`; FCU, firmware, transport and overlay
  unchanged, the old physics image is retired). Review and commit the manifest, then repeat E1/E2 and run E3.
- `run_e1_e2_series.sh` – preflight, offline tests, E1 and the E2 series (3×60 s + 1×300 s) with a
  summary in `integration/linux_gpu_runs/SERIES-<date>-<suffix>.txt`; `--dry-run` starts nothing.
- Operator guide (UK): [E1_E2_RUNBOOK_UK.md](E1_E2_RUNBOOK_UK.md) – machine checks, FCU rebuild, series, stop, how to read the summary.
- Offline tests (no Docker): `python3 -B -m unittest discover -s integration/e1_gate -p 'test_*.py'`.

No transport/MAVROS/VIO, MAVLink writes, ARM/mode/PARAM_SET, image build/pull or
resource removal. Admission flags in code stay false.

Review policy: independent human review is optional and happens only when the team
asks for it (see [§7](AMD64_R1_DECISIONS_UK.md)). Since 2026-12-08 no approval file is required to run
(team decision); all technical protections are unchanged. If an approval file is used, `reviewed_by`
is optional; if filled, it must differ from `approved_by`.
