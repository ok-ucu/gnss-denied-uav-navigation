# DISARMED probe shutdown · targeted review

**ACCEPTABLE FOR SEPARATE RUNTIME REVIEW. Phase 1 HOLD.**

Baseline `b71c118638385897b6de88468fb91afe76b918dd`. Candidate `13906d34b42b6581a860918b19fb94d7f30ae4fc`, branch `fix/legacy-vio-probe-shutdown` in `/tmp/legacy-vio-cleanup-fix-20261205`. Original run `20261205-vioprobe2` unchanged; original ZIP checksum verified.

## Receiver: confirmed cause and sequence

The launcher sends SIGTERM to the owned process groups in `integration/run_vio_source_probe.sh:39–41`. Baseline `integration/observe_frame_bridge.py:20` uses default rclpy signal registration. The exact failure appears first at line 61, `rclpy.spin_once`, as `RCLError: failed to initialize wait set: the given context is not valid, either rcl_init() was not called or rcl_shutdown() was called., at ./src/rcl/wait.c:130`. The unconditional `rclpy.shutdown()` at line 64 then raised `RCLError: failed to shutdown: rcl_shutdown already called on the given context, at ./src/rcl/init.c:333`. A single application shutdown call followed the context shutdown on signal. In the pinned Jazzy image an isolated SIGTERM reproduced both exceptions and observer exit 1. Normal baseline exit was 0.

The candidate lets its own SIGINT/SIGTERM handlers request loop termination and disables automatic ROS signal handlers for this observer. It closes logs, destroys the node and uses idempotent `rclpy.try_shutdown()`. The loop retains its bounded spin timeout and real exceptions remain uncaught.

## PGID 532: evidence and limits

Run configuration identifies 532 as the source leader. Detector `integration/run_vio_source_probe.sh:44–65` uses `kill -0 -- -PGID`, which reports existence and does not distinguish a running process from an unreaped zombie. The run shows the group remained visible after TERM and after attempted KILL. No terminal PID/state snapshot was recorded for that group. The last periodic resource snapshot lists a `parameter_bridg` process after disappearance of the source profile PID. That snapshot includes no PGID or process state. It cannot identify what remained in group 532 at the final check.

Baseline `integration/vio_sensor_capture.py:115–117` launches the bridge through `ros2 run`; lines 72–75 terminate and wait on the wrapper. A shell-only ROS process test with the actual image reproduced the wrapper returning −15 while the live bridge remained in its group. A test-only subreaper cleaned that fixture. With the bridge executable started directly, SIGTERM returned 0, wait reaped the executable, and the group was empty. This establishes a concrete wrapper ownership defect consistent with the incident, without claiming the final historical process state. Observer PID 530 failed separately during rclpy shutdown. The symptoms occurred during the same cleanup sequence and have distinct mechanisms.

For the probe-owned bridge only, the candidate launches the existing Jazzy executable directly with the same ROS arguments and QoS/configuration inputs. Timeout still triggers kill and bounded wait, then propagates failure. Unexpected child status propagates as failure. The outer shell group checks, the cleanup acceptance check, and all runtime admission/quality criteria remain unchanged.

## Results and remaining work

Pinned image `sha256:1653eb3241db282628fab9a528328aede57d556c0f16bdaa3e0d7ef3c49faed9`, network none, no integrated simulation. Candidate observer normal exit, TERM, two TERM sends, and INT all returned 0. Baseline wrapper left a live child in the test; direct candidate bridge was reaped with no remaining process in its group. Process cleanup suite **7/7 PASS**, covering owned-group isolation, crash cleanup, bounded failure, a nonzero child, forced stop and no surviving probe-owned child in the normal fixture. The new failure-propagation test failed against baseline as expected. Git diff check passed.

Source review and separate authorization for the exact candidate SHA are required before a new OFF/ON/OFF run on the unchanged images. Capture process PID/PPID/PGID/SID and state at cleanup if the group is still visible. Integrated `collection_exits_and_cleanup` remains NOT TESTED on this candidate. No replay, merge or push was performed.
