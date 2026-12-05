#!/bin/bash
set -eo pipefail
cd /evidence
exec >> startup.log 2>&1
set -x
date -Ins
source /opt/ros/jazzy/setup.bash
set -u
mkdir -p /tmp/legacy-smoke-xdg
chmod 700 /tmp/legacy-smoke-xdg
export XDG_RUNTIME_DIR=/tmp/legacy-smoke-xdg
export HOME=/tmp/legacy-smoke-home
mkdir -p "$HOME"
export ROS_LOG_DIR=/tmp/legacy-smoke-ros
export ROS_LOCALHOST_ONLY=1
pids=()
cleanup() {
  local result=$? pid child
  trap - EXIT
  {
    date -Ins
    ps -eo pid,ppid,stat,comm
    for pid in "${pids[@]}"; do
      if kill -0 "$pid" 2>/dev/null; then kill -INT "$pid" || true; fi
    done
    for pid in "${pids[@]}"; do
      for ((i=0;i<50;i++)); do
        kill -0 "$pid" 2>/dev/null || break
        sleep 0.1
      done
      if kill -0 "$pid" 2>/dev/null; then
        echo "Terminating remaining owned PID $pid"
        kill -TERM "$pid" || true
        sleep 1
        if kill -0 "$pid" 2>/dev/null; then echo "Killing remaining owned PID $pid"; kill -KILL "$pid" || true; fi
      fi
      child=0
      wait "$pid" || child=$?
      echo "pid=$pid exit=$child"
    done
    find "$HOME/.gz" -name ogre2.log -exec cp {} /evidence/ogre2.log \; 2>/dev/null || true
    if [ -d "$ROS_LOG_DIR" ]; then cp -r "$ROS_LOG_DIR" /evidence/ros-node-logs; fi
    echo "probe_exit=$result"
  } >> shutdown.log 2>&1
  exit "$result"
}
trap cleanup EXIT
trap 'exit 143' TERM
{
  date -Ins
  cat /etc/os-release
  python3 -VV
  gz sim --versions
  echo "ROS_DISTRO=$ROS_DISTRO"
  ros2 pkg prefix ros_gz_bridge
  nvidia-smi --query-gpu=name,driver_version,memory.used,memory.total --format=csv
  cat "$__EGL_VENDOR_LIBRARY_FILENAMES"
  if command -v eglinfo; then timeout 8 eglinfo -B; fi
} >> environment.txt 2>&1 || true
gz sim -s -r --headless-rendering -v 4 /evidence/camera_world.sdf > gazebo.log 2>&1 &
pids+=("$!")
/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge \
  '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image' \
  '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU' \
  '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' > ros.log 2>&1 &
pids+=("$!")
printf 'gazebo_pid=%s bridge_pid=%s\n' "${pids[@]}"
outcome=0
{
  for ((attempt=0;attempt<15;attempt++)); do
    topics=$(timeout 3 gz topic -l) || topics=
    if grep -qx /camera/image_raw <<< "$topics" && grep -qx /imu <<< "$topics"; then break; fi
    sleep 0.5
  done
  date -Ins
  printf '%s\n' "$topics"
  timeout 4 ros2 topic list -t --no-daemon || true
  for topic in /camera/image_raw /imu /clock; do
    field=header
    case "$topic" in
      /camera/image_raw) type=sensor_msgs/msg/Image;;
      /imu) type=sensor_msgs/msg/Imu;;
      /clock) type=rosgraph_msgs/msg/Clock; field=clock;;
    esac
    status=0
    timeout 9 ros2 topic echo --once --no-daemon --qos-reliability best_effort --field "$field" "$topic" "$type" || status=$?
    echo "topic=$topic exit=$status"
    if ((status)); then outcome=1; fi
  done
  date -Ins
  for metric in memory.current memory.peak cpu.stat; do
    printf '\n%s\n' "$metric"
    cat "/sys/fs/cgroup/$metric"
  done
  nvidia-smi --query-gpu=name,memory.used,memory.total --format=csv || true
  for pid in "${pids[@]}"; do kill -0 "$pid" || outcome=1; done
} > sensor-status.log 2>&1
exit "$outcome"
