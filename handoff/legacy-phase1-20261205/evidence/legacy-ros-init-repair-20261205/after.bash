set -euo pipefail
unset AMENT_TRACE_SETUP_FILES
# Jazzy setup hooks can read optional variables before defining them.
set +u
source /opt/ros/jazzy/setup.bash
set -u
test "$ROS_DISTRO" = jazzy
test -x /opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge
set -o | grep -E '^(errexit|nounset|pipefail)'
printf 'ROS_DISTRO=%s\n' "$ROS_DISTRO"
