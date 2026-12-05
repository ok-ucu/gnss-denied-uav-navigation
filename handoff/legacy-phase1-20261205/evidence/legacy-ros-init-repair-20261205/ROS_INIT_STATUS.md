# ROS 2 Jazzy shell bootstrap · 2026-12-05

**Shell-only candidate PASS. Integrated VIO NOT TESTED. Phase 1 HOLD.**

- Baseline `1fb0afd39e39d661accaa90d135f3fdb23d0da7b`, failed run `20261205-vioprobe1`.
- Candidate `b71c118638385897b6de88468fb91afe76b918dd`, local branch `fix/legacy-ros-jazzy-bootstrap`, separate worktree `/tmp/legacy-ros-init-fix-20261205`.
- Baseline `integration/run_vio_source_probe.sh:4` enables nounset. Line 21 sources `/opt/ros/jazzy/setup.bash`. Line 8 of the installed ROS setup expands the optional `AMENT_TRACE_SETUP_FILES` directly. `local_setup.bash` has the same pattern. The image uses GNU Bash 5.2.21. Neither installed setup script was edited.
- The candidate disables nounset only while sourcing ROS and re-enables it immediately afterward. Errexit and pipefail remain active. The direct source call propagates a nonzero status through errexit.
- Actual pinned image `sha256:1653eb3241db282628fab9a528328aede57d556c0f16bdaa3e0d7ef3c49faed9`, shell-only Docker runs with network none, read-only filesystem, no GPU and no simulator. Baseline reproduces the exact stderr and exit 1. Candidate exit 0, ROS_DISTRO=jazzy, parameter_bridge executable present, all three Bash options on after setup.
- Synthetic regression: baseline 4/5, expected regression failure on the unset optional variable. Candidate 5/5, including missing script, nonzero setup status, setup pipeline failure and restored nounset. Bash syntax and staged diff checks passed. The unchanged witness shell identity/dispatch test passed at the committed candidate SHA.
- Original failure artifacts unchanged, verified ZIP hash. No integrated simulation was run. The patch requires source review, approval of its exact new SHA and a new one-run authorization before a repeat with the unchanged acceptance criteria. No merge or push was made.

Files: `candidate.diff`, `before.bash`, `after.bash`, `before.log`, `after.log`, `ros-setup-inspection.log`, `regression-baseline.log`, `regression-host.log`, `witness-identity.log`, `original-zip.sha256`.
