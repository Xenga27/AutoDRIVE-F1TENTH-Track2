import csv
import yaml
import numpy as np
import matplotlib.pyplot as plt

from pathlib import Path
from PIL import Image
from matplotlib.colors import ListedColormap, BoundaryNorm

# Load best 9-lap path.
with open("racing_line_v5.csv") as f:
    rows = list(csv.DictReader(f))

xy = np.array([
    [float(r["x"]), float(r["y"])]
    for r in rows
])

n = len(xy)

if n != 360:
    raise SystemExit("STOP: Expected 360 waypoints")

# Distance along path.
ds = np.linalg.norm(
    np.diff(xy, axis=0), axis=1
)

s = np.concatenate(([0.0], np.cumsum(ds)))

# Estimate curvature over a wider spatial window.
curvature = np.zeros(n)

for i in range(1, n-1):

    j = max(
        0,
        np.searchsorted(s, s[i]-0.4)-1
    )

    k = min(
        n-1,
        np.searchsorted(s, s[i]+0.4)
    )

    a = xy[i] - xy[j]
    b = xy[k] - xy[i]

    cross = abs(a[0]*b[1]-a[1]*b[0])

    den = (
        np.linalg.norm(a) *
        np.linalg.norm(b) *
        np.linalg.norm(a+b)
    )

    curvature[i] = 2*cross / max(den, 1e-9)

curvature[0] = curvature[1]
curvature[-1] = curvature[-2]

# Classify waypoints.
speed = np.full(n, 0.15)

speed[curvature < 0.35] = 0.20
speed[curvature < 0.20] = 0.25
speed[curvature < 0.08] = 0.40
speed[curvature < 0.035] = 0.50

# Remove isolated fast sections shorter than 1.5 m.
i = 0

while i < n:

    if speed[i] < 0.40:
        i += 1
        continue

    j = i

    while j+1 < n and speed[j+1] >= 0.40:
        j += 1

    if s[j]-s[i] < 1.5:
        speed[i:j+1] = 0.25

    i = j+1

# Preserve slow speed in the dangerous S curve.
speed[260:346] = 0.15

# Preserve slow speed around the start/finish bridge.
speed[:15] = 0.15
speed[-15:] = 0.15

# Preview braking zone:
# Look 1.2 m ahead before choosing the speed.
preview = speed.copy()

for i in range(n):

    j = np.searchsorted(
        s, s[i]+1.2, side="right"
    )

    preview[i] = np.min(speed[i:max(i+1, j)])

speed = preview

# Smooth speed transitions.
# Conservative acceleration/deceleration targets.
accel = 0.15
decel = 0.20

for i in range(1, n):

    limit = np.sqrt(
        speed[i-1]**2 + 2*accel*ds[i-1]
    )

    speed[i] = min(speed[i], limit)

for i in range(n-2, -1, -1):

    limit = np.sqrt(
        speed[i+1]**2 + 2*decel*ds[i]
    )

    speed[i] = min(speed[i], limit)

# Save coordinates unchanged.
with open(
    "racing_line_v5_speed.csv",
    "w", newline=""
) as f:

    writer = csv.DictWriter(
        f,
        fieldnames=[
            "index", "x", "y",
            "yaw_rad", "target_speed"
        ]
    )

    writer.writeheader()

    for i, row in enumerate(rows):

        writer.writerow({
            "index": row["index"],
            "x": row["x"],
            "y": row["y"],
            "yaw_rad": row["yaw_rad"],
            "target_speed": f"{speed[i]:.4f}"
        })

# Load original occupancy map.
map_file = (
    Path(__file__).resolve().parents[2] / "maps/my_map.yaml"
)

with open(map_file) as f:
    cfg = yaml.safe_load(f)

res = float(cfg["resolution"])
ox, oy, _ = cfg["origin"]

img = np.array(
    Image.open(
        map_file.parent / cfg["image"]
    ).convert("L")
)

h, w = img.shape

# Plot color-coded speed map.
cmap = ListedColormap([
    "red", "orange", "gold",
    "dodgerblue", "limegreen"
])

norm = BoundaryNorm(
    [0.0, 0.18, 0.23, 0.33, 0.45, 0.51],
    cmap.N
)

plt.figure(figsize=(10, 14))

plt.imshow(
    img,
    cmap="gray",
    extent=[ox, ox+w*res, oy, oy+h*res],
    origin="upper"
)

sc = plt.scatter(
    xy[:, 0], xy[:, 1],
    c=speed,
    cmap=cmap,
    norm=norm,
    s=24
)

for i in range(0, n, 10):
    plt.text(
        xy[i, 0], xy[i, 1],
        str(i), fontsize=8
    )

bar = plt.colorbar(sc)
bar.set_label("Target speed (m/s)")

plt.xlabel("X (m)")
plt.ylabel("Y (m)")
plt.title("Track 2 - Waypoint Speed Profile")
plt.axis("equal")
plt.grid(alpha=0.2)
plt.tight_layout()
plt.savefig("speed_profile_v5_map.png", dpi=180)
plt.close()

# Plot speed by waypoint index.
plt.figure(figsize=(14, 4))

plt.plot(
    np.arange(n),
    speed,
    linewidth=2
)

plt.axvspan(
    260, 345,
    alpha=0.15,
    color="red",
    label="Protected S curve"
)

plt.xlabel("Waypoint index")
plt.ylabel("Target speed (m/s)")
plt.ylim(0, 0.55)
plt.grid(alpha=0.3)
plt.legend()
plt.tight_layout()
plt.savefig("speed_profile_v5_graph.png", dpi=180)
plt.close()

print("===== SPEED PROFILE =====")
print("Waypoints:", n)
print("Minimum speed:", round(speed.min(), 3))
print("Maximum speed:", round(speed.max(), 3))
print("Mean waypoint speed:", round(speed.mean(), 3))
print("Fast waypoints:", np.sum(speed >= 0.35))
print("Slow waypoints:", np.sum(speed <= 0.16))
print("Coordinates unchanged")
print("Saved: racing_line_v5_speed.csv")
print("Saved: speed_profile_v5_map.png")
print("Saved: speed_profile_v5_graph.png")
