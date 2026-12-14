import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]

with (ROOT / "results/race_statistics.csv").open() as f:
    rows = list(csv.DictReader(f))

laps = [int(r["lap"]) for r in rows]
times = [float(r["lap_time_s"]) for r in rows]
speeds = [float(r["average_speed_mps"]) for r in rows]
distances = [float(r["ips_distance_m"]) for r in rows]

assert laps == list(range(1, 11))

average_time = sum(times) / len(times)
average_speed = sum(distances) / sum(times)

plt.rcParams.update({
    "font.size": 11,
    "figure.dpi": 150
})

# Lap time chart
fig, ax = plt.subplots(figsize=(12, 5))

best = times.index(min(times))

colors = [
    "#16a34a" if i == best else "#2563eb"
    for i in range(len(laps))
]

bars = ax.bar(laps, times, color=colors)

ax.bar_label(bars, fmt="%.2f", padding=3)

ax.axhline(
    average_time,
    color="#dc2626",
    linestyle="--",
    label=f"Average: {average_time:.3f} s"
)

ax.set_title("V10 Adaptive - 10 Collision-Free Laps")
ax.set_xlabel("Lap")
ax.set_ylabel("Lap Time (s)")
ax.set_xticks(laps)
ax.set_ylim(0, max(times)*1.15)
ax.grid(axis="y", alpha=0.2)
ax.legend()

fig.tight_layout()
fig.savefig(ROOT / "images/lap_time_chart.png")
plt.close(fig)

# Average speed chart
fig, ax = plt.subplots(figsize=(12, 5))

bars = ax.bar(laps, speeds, color="#0891b2")

ax.bar_label(bars, fmt="%.3f", padding=3)

ax.axhline(
    average_speed,
    color="#dc2626",
    linestyle="--",
    label=f"Race average: {average_speed:.3f} m/s"
)

ax.axhline(
    0.40,
    color="#64748b",
    linestyle=":",
    label="Target speed: 0.400 m/s"
)

ax.set_title("Average Vehicle Speed Estimated from IPS")
ax.set_xlabel("Lap")
ax.set_ylabel("Average Speed (m/s)")
ax.set_xticks(laps)
ax.set_ylim(0, max(max(speeds), 0.40)*1.25)
ax.grid(axis="y", alpha=0.2)
ax.legend()

fig.tight_layout()
fig.savefig(ROOT / "images/average_speed_chart.png")
plt.close(fig)

# Cumulative time chart
cumulative = []
total = 0.0

for value in times:
    total += value
    cumulative.append(total)

fig, ax = plt.subplots(figsize=(12, 5))

ax.plot(
    [0] + laps,
    [0] + cumulative,
    marker="o",
    linewidth=2,
    color="#7c3aed"
)

ax.set_title("Cumulative Race Time")
ax.set_xlabel("Completed Laps")
ax.set_ylabel("Total Elapsed Time (s)")
ax.set_xticks(range(11))
ax.grid(alpha=0.25)

fig.tight_layout()
fig.savefig(ROOT / "images/cumulative_time_chart.png")
plt.close(fig)

print("SUCCESS: Lap time chart")
print("SUCCESS: Average speed chart")
print("SUCCESS: Cumulative time chart")
print(f"Total distance: {sum(distances):.3f} m")
print(f"Average speed: {average_speed:.3f} m/s")
