#!/bin/bash
set -euo pipefail
out=$(cd "$(dirname "$0")" && pwd)
xdir=$(mktemp -d <XAUTH_TMP>)
chmod 700 "$xdir"
trap 'rm -f -- "$xdir/client"; rmdir -- "$xdir"' EXIT
image=sha256:1653eb3241db282628fab9a528328aede57d556c0f16bdaa3e0d7ef3c49faed9
name=legacy-gui-demo-20261205
: "${DISPLAY:?Graphical host session required}"
xdpyinfo > "$out/display.log"
touch "$xdir/client"
xauth extract "$xdir/client" "$DISPLAY"
test -s "$xdir/client"
set -x
cid=$(docker run -d --init --pull=never --network none --name "$name" --hostname "$(hostname)" \
  --gpus all -e NVIDIA_DRIVER_CAPABILITIES=graphics,utility,display \
  -e DISPLAY -e XAUTHORITY=/tmp/demo.xauth -e QT_QPA_PLATFORM=xcb -e QT_X11_NO_MITSHM=1 \
  -e GZ_PARTITION=legacy-gui-demo-20261205 \
  --mount type=bind,src=/tmp/.X11-unix,dst=/tmp/.X11-unix,readonly \
  --mount "type=bind,src=$xdir/client,dst=/tmp/demo.xauth,readonly" \
  --mount "type=bind,src=$out/camera_world.sdf,dst=/demo/camera_world.sdf,readonly" \
  --entrypoint /bin/bash "$image" -lc 'set -e; source /opt/ros/jazzy/setup.bash; unset LIBGL_ALWAYS_SOFTWARE; exec gz sim -r -v 4 /demo/camera_world.sdf')
printf '%s\n' "$cid" > "$out/container-id.txt"
for ((i=0;i<25;i++)); do
  xwininfo -root -tree > "$out/windows.log"
  if grep -Ei 'Gazebo Sim|Gazebo GUI' "$out/windows.log"; then break; fi
  test "$(docker inspect --format '{{.State.Running}}' "$cid")" = true || break
  sleep 1
done
docker inspect --format 'id={{.Id}} image={{.Image}} network={{.HostConfig.NetworkMode}} state={{json .State}} ports={{json .HostConfig.PortBindings}}' "$cid" > "$out/container-status.log"
docker logs --timestamps "$cid" > "$out/gazebo.stdout.log" 2> "$out/gazebo.stderr.log"
docker exec "$cid" timeout 6 gz model --list > "$out/models.log" 2>&1 || :
