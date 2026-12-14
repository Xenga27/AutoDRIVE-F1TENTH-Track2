import csv
import math
import re
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from geometry_msgs.msg import Point

ROOT = Path(__file__).resolve().parents[1]

BAG = (
    Path.home()
    / "track2_submission"
    / "track2_v10_adaptive_20261215_033836"
)

IPS_TOPIC = "/autodrive/f1tenth_1/ips"

# Read lap boundaries from the controller log.
laps = []

pattern = (
    r"\[INFO\]\s+\[([\d.]+)\].*?"
    r"Lap\s+(\d+)\s+completed.*?"
    r"time:\s*([\d.]+)"
)

for line in (ROOT / "results/pid_race.log").read_text().splitlines():

    match = re.search(pattern, line)

    if match:

        end = float(match.group(1))
        lap = int(match.group(2))
        duration = float(match.group(3))

        laps.append((lap, end-duration, end, duration))

if [lap[0] for lap in laps] != list(range(1, 11)):
    raise SystemExit("STOP: Expected exactly 10 laps")

# Open Rosbag.
reader = rosbag2_py.SequentialReader()

reader.open(
    rosbag2_py.StorageOptions(
        uri=str(BAG),
        storage_id="sqlite3"
    ),
    rosbag2_py.ConverterOptions("", "")
)

topics = {
    topic.name: topic.type
    for topic in reader.get_all_topics_and_types()
}

if topics.get(IPS_TOPIC) != "geometry_msgs/msg/Point":
    print(topics)
    raise SystemExit("STOP: IPS topic or type does not match")

reader.set_filter(
    rosbag2_py.StorageFilter(topics=[IPS_TOPIC])
)

samples = []

while reader.has_next():

    topic, data, stamp = reader.read_next()

    msg = deserialize_message(data, Point)

    if math.isfinite(msg.x) and math.isfinite(msg.y):
        samples.append((stamp * 1e-9, msg.x, msg.y))

samples.sort()

print(f"IPS samples: {len(samples)}")

if len(samples) < 2:
    raise SystemExit("STOP: Insufficient IPS data")

if samples[0][0] > laps[0][1] or samples[-1][0] < laps[-1][2]:
    raise SystemExit(
        "STOP: Rosbag does not cover the entire race "
        "or timestamps do not match"
    )

results = []

print("\n===== FINAL RACE STATISTICS =====")

for lap, start, end, duration in laps:

    distance = 0.0
    max_gap = 0.0
    count = 0

    for a, b in zip(samples[:-1], samples[1:]):

        dt = b[0] - a[0]

        if dt <= 0:
            continue

        overlap = max(
            0.0,
            min(end, b[0]) - max(start, a[0])
        )

        if overlap <= 0:
            continue

        segment = math.hypot(
            b[1]-a[1],
            b[2]-a[2]
        )

        distance += segment * overlap / dt
        max_gap = max(max_gap, dt)
        count += 1

    speed = distance / duration

    results.append([
        lap,
        duration,
        distance,
        speed,
        count,
        max_gap
    ])

    print(
        f"Lap {lap:02d} | "
        f"Time={duration:.3f} s | "
        f"Distance={distance:.3f} m | "
        f"Average speed={speed:.3f} m/s | "
        f"Max IPS gap={max_gap:.3f} s"
    )

total_time = sum(r[1] for r in results)
total_distance = sum(r[2] for r in results)
average_speed = total_distance / total_time

print("\n===== TOTAL =====")
print(f"Total time: {total_time:.3f} s")
print(f"Total distance: {total_distance:.3f} m")
print(f"Average speed: {average_speed:.3f} m/s")
print(f"Average speed: {average_speed*3.6:.3f} km/h")

output = ROOT / "results/race_statistics.csv"

with output.open("w", newline="") as f:

    writer = csv.writer(f)

    writer.writerow([
        "lap",
        "lap_time_s",
        "ips_distance_m",
        "average_speed_mps",
        "ips_segments",
        "max_ips_gap_s"
    ])

    for r in results:
        writer.writerow([
            r[0],
            f"{r[1]:.3f}",
            f"{r[2]:.3f}",
            f"{r[3]:.3f}",
            r[4],
            f"{r[5]:.3f}"
        ])

print(f"\nSaved: {output}")
