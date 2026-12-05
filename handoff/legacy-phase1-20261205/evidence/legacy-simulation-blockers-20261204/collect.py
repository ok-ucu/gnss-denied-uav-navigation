import csv
import json
import math
import statistics
import time
from pathlib import Path

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, Imu

TOPICS = {"/camera/image_raw": Image, "/imu": Imu, "/clock": Clock}
WINDOW_NS = 20_000_000_000


def timing(values):
    gaps = [right - left for left, right in zip(values, values[1:])]
    span = values[-1] - values[0] if len(values) > 1 else 0
    positive = sorted(gap for gap in gaps if gap > 0)
    return {
        "rate_hz": (len(values) - 1) * 1e9 / span if span > 0 else None,
        "duplicates": gaps.count(0),
        "backward": sum(gap < 0 for gap in gaps),
        "median_gap_ms": statistics.median(positive) / 1e6 if positive else None,
        "p95_gap_ms": positive[math.ceil(len(positive) * .95) - 1] / 1e6 if positive else None,
        "max_gap_ms": max(positive) / 1e6 if positive else None,
        "gaps_over_100ms": sum(gap > 100_000_000 for gap in gaps),
    }


def inspect_message(topic, msg):
    if topic == "/clock":
        return msg.clock, "", True, ""
    if topic == "/camera/image_raw":
        valid = (msg.width, msg.height, msg.encoding) == (640, 480, "rgb8")
        valid = valid and msg.step == msg.width * 3 and len(msg.data) == msg.step * msg.height
        detail = f"{msg.width}x{msg.height} {msg.encoding} step={msg.step} bytes={len(msg.data)}"
    else:
        vectors = (msg.angular_velocity, msg.linear_acceleration)
        valid = all(math.isfinite(value) for vector in vectors for value in (vector.x, vector.y, vector.z))
        detail = json.dumps([[vector.x, vector.y, vector.z] for vector in vectors])
    return msg.header.stamp, msg.header.frame_id, valid, detail


def main():
    seen = set()
    rows = {topic: [] for topic in TOPICS}
    start = stop = None

    def receive(topic, msg):
        arrival = time.monotonic_ns()
        seen.add(topic)
        if start is None or not start <= arrival < stop:
            return
        stamp, frame, payload_ok, detail = inspect_message(topic, msg)
        stamp_ok = stamp.sec >= 0 and 0 <= stamp.nanosec < 1_000_000_000
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        rows[topic].append((arrival, stamp_ns, stamp_ok and stamp_ns > 0, frame, payload_ok, detail))

    rclpy.init()
    node = rclpy.create_node("legacy_passive_continuity")
    try:
        for topic, msg_type in TOPICS.items():
            node.create_subscription(msg_type, topic, lambda msg, t=topic: receive(t, msg), qos_profile_sensor_data)
        deadline = time.monotonic() + 12
        while seen != TOPICS.keys() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        start = time.monotonic_ns()
        stop = start + WINDOW_NS
        if seen == TOPICS.keys():
            while time.monotonic_ns() < stop:
                rclpy.spin_once(node, timeout_sec=.05)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    result = {"warmup_seen": sorted(seen), "window_s": WINDOW_NS / 1e9, "topics": {}}
    for topic, samples in rows.items():
        name = topic.strip("/").replace("/", "_")
        with Path(f"{name}.csv").open("x", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(("host_monotonic_ns", "stamp_ns", "stamp_ok", "frame_id", "payload_ok", "detail"))
            writer.writerows(samples)
        arrival = [row[0] for row in samples]
        stamps = [row[1] for row in samples]
        result["topics"][topic] = {
            "messages": len(samples),
            "invalid_stamps": sum(not row[2] for row in samples),
            "invalid_payloads": sum(not row[4] for row in samples),
            "first_arrival_ms_from_start": (arrival[0] - start) / 1e6 if arrival else None,
            "last_arrival_ms_before_end": (stop - arrival[-1]) / 1e6 if arrival else None,
            "arrival": timing(arrival),
            "stamp": timing(stamps),
        }
    Path("continuity.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2), flush=True)
    return int(any(item["messages"] < 2 or item["invalid_stamps"] or item["invalid_payloads"]
                   or item["stamp"]["duplicates"] or item["stamp"]["backward"]
                   for item in result["topics"].values()))


if __name__ == "__main__":
    raise SystemExit(main())
