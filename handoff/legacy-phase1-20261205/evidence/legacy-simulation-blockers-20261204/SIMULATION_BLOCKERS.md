# Concrete simulator blockers

**Phase 1 HOLD.** Passive Gazebo → ROS 2 operated continuously in the measured window. Docker image identity and package provenance checks were performed locally. SITL, MAVROS nodes and any vehicle integration were NOT TESTED in this stage.

1. **MAVROS.** The named historical builder, its historical base and the pinned transport image are absent. Two compatible-version amd64 builds are already available for review. The exact next action is to review and approve one digest for the intended transport scope, or obtain the historical signed/provenanced artifact if that identity is required. See [MAVROS image status](MAVROS_IMAGE_STATUS.md).
2. **Source runtime.** Supply the exact 40-character `PHASE1_SOURCE_SHA` from an approved source-only DISARMED handoff. The local branch pointer and candidate baseline do not supply this approval. Retain the existing checks. MAVROS is not a blocker for this source-only launcher. See [source admission status](SOURCE_ADMISSION_STATUS.md).
3. **Passive streams.** The measured camera and IMU streams had uniform simulation timestamp steps. The clock stream had seven one-tick gaps and no stalls over 100 ms. See [passive sensor status](PASSIVE_SENSOR_STATUS.md).
