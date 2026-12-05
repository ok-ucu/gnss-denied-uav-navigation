# MAVROS image status

**BLOCKED for the exact historical builder tag and the pinned production transport. PASS for local amd64 candidate artifact inspection.**

| Identity | Result |
|---|---|
| `gnss-mavros-isolated:jazzy-2.16.0` | NOT FOUND. Docker inspect exit 1. Default offline builder used by `integration/build_mavros_time_patch.sh:7`, which supports an explicit `PATCH_BUILDER_IMAGE`. |
| `gnss-gazebo-ardupilot:dev` | NOT FOUND. Historical ARM64 base in `integration/MAVROS.isolated.Dockerfile`. The native amd64 procedure explicitly avoids this recipe. |
| Historical transport image | NOT FOUND. `sha256:acd5f652ca1e72744c6427ed63d7d0805412ead3b1b1da95f2a2f08dcbfa7698` is pinned in `integration/phase1.compose.yaml:64` and `integration/launch_phase1.py`. |
| `gnss-phase1-mavros:linux-gpu` | Present. Linux amd64, `sha256:24bb7bb83a97e900fdf9a0b2c932101c70cb06c17bb4c5aeb7cfb9bc000e2af7`. Verified from a no-network shell that MAVROS, extras, msgs and libmavconn are 2.16.0 and the overlay is present. |
| `gnss-p1-transport-amd64:fusion-build01` | Present. Linux amd64, `sha256:eeba41819880d63018915092d383c5fc6d0a327ec7d230ebe349669975685aaf`. Same verified base digest, primary versions and overlay hash. Some Debian package revisions differ. |

Both local candidates record base `ros@sha256:00b8d47a6e6384a2834e3d01fa87ae767876543baa574f2d64a75c04ea33c698`. Their recorded overlay source SHA-256 matches the current checked-out `sys_time.cpp` and both overlay shared libraries hash to `0439624d0179d51e9f1996e9defafffd8790881d31057caf4ce2787450b77f83`. These are static checks. No MAVROS nodes were started. No authenticated archive or registry reference for the exact historical identities was identified in the documentation or searched local locations.

**Next action.** For amd64, submit one of these existing immutable IDs and its provenance for explicit transport review. This avoids rebuilding merely to populate a tag. If the historical identity is required, obtain the owner-supplied authenticated Docker archive or registry digest, verify its checksum and architecture, then load the archive with `docker load -i "$VERIFIED_IMAGE_ARCHIVE"` and verify the exact image ID. The expected historical base is ARM64. Retagging either amd64 build would not satisfy the transport pin.

**Documented fallback if a new amd64 build is required.** Use `integration/AMD64_TRANSPORT_READINESS.md:79–104` for registry digest resolution, the four exact amd64 apt versions and the following build after network/build approval for that scope. Supply the resolved digest and Debian version variables, with no fallback to latest. The result remains PREPARE-ONLY pending admission.

```bash
python3 -B integration/linux_gpu/prepare_context.py --kind mavros --output "$out/ctx-mavros"
docker build --pull --platform linux/amd64 \
  --build-arg ROS_BASE="$ROS_BASE" \
  --build-arg MAVROS_DEB_VERSION="$MAVROS_DEB_VERSION" \
  --build-arg MAVROS_EXTRAS_DEB_VERSION="$MAVROS_EXTRAS_DEB_VERSION" \
  --build-arg MAVROS_MSGS_DEB_VERSION="$MAVROS_MSGS_DEB_VERSION" \
  --build-arg LIBMAVCONN_DEB_VERSION="$LIBMAVCONN_DEB_VERSION" \
  -t "gnss-p1-transport-amd64:$id" "$out/ctx-mavros"
docker image inspect "gnss-p1-transport-amd64:$id"
```

`integration/linux_gpu/MAVROS.Dockerfile` builds the separate TIMESYNC overlay and records base, compiler, package and source metadata, including GeographicLib prerequisites. Immutable base and direct package pins make builds reviewable. Byte-for-byte reproduction also requires a frozen apt snapshot and GeographicLib data. No pull, build, load or retag was performed because local review candidates already exist and no verified source for the exact historical image was supplied.
