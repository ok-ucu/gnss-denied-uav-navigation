# DISARMED source-only startup · 2026-12-04

**Startup PASS, cleanup PASS, launcher exit 0. Phase 1 HOLD.**

One run, `20261204-sourceonly1`, from a clean `gazebo-sitl-integration` checkout at `1fb0afd39e39d661accaa90d135f3fdb23d0da7b`. The approved image IDs matched both local tags. `--execute` was used without `--probe`. The launcher retained its HOLD, execution-disabled and forwarding-disabled decision flags. See `authorization.txt` for the authorization evidence and its limits.

- Private Compose network and owned-container checks passed. The renderer gate corroborated NVIDIA Quadro T2000 with Max-Q Design against the actual Ogre log.
- Expected-source DISARMED heartbeat passed before and after startup checks: 5 and 4 heartbeats respectively from system 1, component 1, with zero BAD_DATA. These are two bounded observations.
- Native camera, IMU, clock and pose topic checks and source preflight passed. Gimbal mount PASS, 48 settled snapshots, maximum measured axis error 0.029°. The OFF/ON/OFF VIO probe was NOT TESTED.
- Gazebo and the SITL container ran for approximately 54.7 and 53.6 seconds. Both exited 0 with PID 0, no OOM, no restart and no cleanup errors. Raw runtime streams include shutdown, collected by immutable container ID after stop.
- Admission result: `evidence/SOURCE_RUNTIME_RESULT.json`. Standard output/error for all internal launcher checks and raw heartbeat evidence are under `evidence/`. Terminal states are in `terminal-status.jsonl`.
