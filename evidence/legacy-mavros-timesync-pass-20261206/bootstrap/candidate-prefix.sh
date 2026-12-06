#!/usr/bin/env bash
# Run only inside a NEW --network none transport container; never near FCU.
set -euo pipefail
[[ $# == 1 ]] || { echo 'Require a NEW output directory'; exit 2; }
for interface in /sys/class/net/*; do
  [[ "${interface##*/}" == lo ]] || { echo 'Require --network none (loopback only)'; exit 2; }
done
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
out="$1"
mkdir "$out"
# ROS and overlay setup hooks may read optional variables before defining them.
set +u
source /opt/ros/jazzy/setup.bash
source /tmp/patch_install/setup.bash
set -u
