"""REPLAY of a CLOSED simulated flight in a separate, offline Gazebo. Demonstration only.

Moves the drone model along the ground-truth poses that the VIO source recorded from
Gazebo during the flight (evidence/flight-source/poses.jsonl, model iris_with_gimbal),
in real time. It never touches the flight's own containers, FCU or VIO: it runs inside
the replay container started by replay_flight.sh, against its own paused world.

Why a replay and not a live window: any Gazebo window attached to the running flight made
the CPU-capped physics container slower (RTF 0.77 -> 0.56, 20261212-f1route3/-f1route5)
and the VIO watchdog landed the drone during the climb.
"""
import argparse
import json
import math
from pathlib import Path
import subprocess
import time

MODEL = 'iris_with_gimbal'
WORLD = 'iris_runway'


def track(poses_path, model=MODEL):
    """[(sim_t, (x, y, z), (qx, qy, qz, qw))] of the model's world pose, time-ordered, deduplicated."""
    out = []
    with open(poses_path) as f:
        for line in f:
            if not line.strip():
                continue
            row = json.loads(line)
            for p in row.get('poses', ()):
                if p.get('name') == model:
                    t = float(row['t'])
                    if not out or t > out[-1][0]:
                        out.append((t, tuple(p['p']), tuple(p['q'])))
                    break
    return out


def flight_window(track_rows, pad_s=5.0, moving_m=0.05):
    """Sim-time window from pad_s before the first motion to pad_s after the last one."""
    if not track_rows:
        raise ValueError('No %s poses recorded' % MODEL)
    x0 = track_rows[0][1]
    moving = [t for t, p, _ in track_rows if math.dist(p, x0) > moving_m]
    if not moving:
        return track_rows[0][0], track_rows[-1][0]
    last = track_rows[-1][1]
    settled = [t for t, p, _ in track_rows if math.dist(p, last) > moving_m]
    end = settled[-1] if settled else moving[-1]
    return max(track_rows[0][0], moving[0]-pad_s), min(track_rows[-1][0], end+pad_s)


def resample(track_rows, start, end, hz):
    """Poses at a fixed rate (nearest earlier sample: replays exactly what was recorded)."""
    rows = [r for r in track_rows if start <= r[0] <= end]
    out, i, t = [], 0, start
    while t <= end and rows:
        while i+1 < len(rows) and rows[i+1][0] <= t:
            i += 1
        out.append((t, rows[i][1], rows[i][2]))
        t += 1.0/hz
    return out


def look_at(camera, target):
    """Quaternion (x, y, z, w) of a Gazebo camera at `camera` looking at `target` (no roll)."""
    dx, dy, dz = (t-c for t, c in zip(target, camera))
    yaw = math.atan2(dy, dx)
    pitch = math.atan2(-dz, math.hypot(dx, dy))  # Gazebo: positive pitch looks down
    cy, sy, cp, sp = math.cos(yaw/2), math.sin(yaw/2), math.cos(pitch/2), math.sin(pitch/2)
    return (-sp*sy, sp*cy, cp*sy, cp*cy)


def chase_camera(position, offset):
    """Camera pose that keeps a fixed world offset from the drone and looks at it."""
    camera = tuple(p+o for p, o in zip(position, offset))
    return camera, look_at(camera, position)


def pose_message(position, orientation):
    from gz.msgs10.pose_pb2 import Pose
    msg = Pose()
    msg.name = MODEL
    msg.position.x, msg.position.y, msg.position.z = position
    msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = orientation
    return msg


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run', type=Path, required=True, help='closed run directory (read-only)')
    p.add_argument('--hz', type=float, default=30.0)
    p.add_argument('--speed', type=float, default=1.0, help='1.0 = real time')
    p.add_argument('--loops', type=int, default=1)
    p.add_argument('--camera', default='-2.5,-2.5,1.2',
                   help='chase camera offset from the drone, metres x,y,z (world: x east, y north); "off" = free camera')
    a = p.parse_args()
    offset = None if a.camera == 'off' else tuple(float(v) for v in a.camera.split(','))
    from gz.transport13 import Node
    from gz.msgs10.pose_pb2 import Pose
    from gz.msgs10.boolean_pb2 import Boolean
    try:
        from gz.msgs10.gui_camera_pb2 import GUICamera
    except ImportError:
        print('no gz.msgs GUICamera: chase camera off, move the camera by hand', flush=True)
        offset = None
    rows = track(a.run/'evidence/flight-source/poses.jsonl')
    start, end = flight_window(rows)
    frames = resample(rows, start, end, a.hz)
    print('REPLAY of recorded GT: %d poses, %.1f s of flight, %.1fx real time' % (len(frames), end-start, a.speed), flush=True)
    node = Node()
    service = '/world/%s/set_pose' % WORLD
    for loop in range(a.loops):
        t0 = time.monotonic()
        for i, (t, position, orientation) in enumerate(frames):
            due = t0+(t-start)/a.speed
            delay = due-time.monotonic()
            if delay > 0:
                time.sleep(delay)
            ok, _ = node.request(service, pose_message(position, orientation), Pose, Boolean, 500)
            if not ok and i == 0:
                raise SystemExit('set_pose refused: is the replay world running?')
            if offset is not None and i % 3 == 0:
                # The window eases to each requested camera pose (gz-gui move_to), so 10 Hz reads as a
                # smooth chase. The window's own Follow did not track poses set on the paused world.
                camera, look = chase_camera(position, offset)
                view = GUICamera()
                view.pose.position.x, view.pose.position.y, view.pose.position.z = camera
                view.pose.orientation.x, view.pose.orientation.y, view.pose.orientation.z, view.pose.orientation.w = look
                node.request('/gui/move_to/pose', view, GUICamera, Boolean, 100)
            if i % int(a.hz*2) == 0:
                print('  t=%6.1f s  height %.2f m  north %+.2f m  east %+.2f m' % (
                    t-start, position[2], position[1], position[0]), flush=True)
        print('replay %d/%d done' % (loop+1, a.loops), flush=True)
        time.sleep(3)


if __name__ == '__main__':
    main()
