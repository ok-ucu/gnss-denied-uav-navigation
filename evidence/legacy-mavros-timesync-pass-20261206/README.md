# Isolated MAVROS TIMESYNC replay · 2026-12-06

**Phase 1 HOLD.** Reviewed branch `fix/legacy-mavros-jazzy-bootstrap`, tested commit `53af62d2ab18964b43306c181766287ddccef1ec`, Git tree `a85f34b895d3fd2968d2bae0a87ffa97f2bfc53c`.

- MAVROS 2.16.0 image `gnss-p1-transport-amd64:fusion-build01` at `sha256:eeba41819880d63018915092d383c5fc6d0a327ec7d230ebe349669975685aaf`.
- Verified overlay SHA-256 `0439624d0179d51e9f1996e9defafffd8790881d31057caf4ce2787450b77f83`.
- Seven positive cases passed: minus, zero, plus, jitter, drift, domain and reset. The negative bad_domain case returned the expected exit 2. The maximum absolute offset error was 5 ms. All eight logs record sys_time_patched initialization.
- Launcher and container exit 0. Cleanup PASS. Container exited with PID 0 and no OOM, and removal was confirmed. The suite used a synthetic loopback peer and Docker network none.
- `runtime_admitted=false`, `forwarding_enabled=false`. FCU integration, fusion, flight and hardware remain untested.

## Evidence map

| Directory | Contents |
|---|---|
| preflight | Image resolution, historical pin absence and documented procedure |
| attempt-permissions | Original invocation, permission denial and container cleanup |
| bind-mount | UID/GID, ACL and filesystem-only regression evidence |
| attempt-ros-init | Original invocation, Jazzy nounset failure and cleanup |
| bootstrap | Exact shell repair diff and before/after failure propagation checks |
| filesystem-review | Corrected overlay location, static dependency checks and missing/wrong library regressions |
| final-replay | Exact executed command, stdout/stderr, final container state, individual console and packet logs, results and complete [suite.json](final-replay/replay-final/suite.json) |

Warnings and errors remain in the raw logs. The final consoles include 32 autopilot version service timeouts, 32 command plugin service failures and four time synchronizer resets. They did not cause a criterion failure in this isolated replay. Their applicability to FCU integration remains unverified.

`ORIGINAL_ARCHIVES.sha256` records hashes and local locations of the four intact original ZIPs. Only extracted reviewed copies are published. Personal `AUTHORIZATION.md` records were omitted. The per-case `authorization.json` files are synthetic reset-test state and are retained. `MANIFEST.tsv` lists publication files and sizes, and `SHA256SUMS` verifies the files and manifest.
