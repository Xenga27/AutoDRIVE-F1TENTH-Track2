import csv
import math
import yaml
import numpy as np
import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
from pathlib import Path
from PIL import Image
from scipy.ndimage import distance_transform_edt

# Load original map
map_yaml = Path(__file__).resolve().parents[2] / "maps/my_map.yaml"

with open(map_yaml) as f:
    cfg = yaml.safe_load(f)

img = np.array(
    Image.open(map_yaml.parent / cfg["image"]).convert("L")
)

res = cfg["resolution"]
ox, oy, angle = cfg["origin"]
h, w = img.shape

assert abs(angle) < 1e-6

prob = img / 255.0 if cfg.get("negate", 0) else 1.0 - img / 255.0
free = prob < cfg["free_thresh"]

dist = distance_transform_edt(
    np.pad(free, 1, constant_values=False)
)[1:-1, 1:-1] * res

# Load original 360 waypoints
with open("smoothed_path.csv") as f:
    rows = list(csv.DictReader(f))

xy = np.array([
    [float(r["x"]), float(r["y"])]
    for r in rows
])

yaw = np.array([
    float(r["yaw_rad"]) for r in rows
])

def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))

def clearance(p):
    gx = np.floor((p[:, 0] - ox) / res).astype(int)
    gy = h - 1 - np.floor((p[:, 1] - oy) / res).astype(int)

    valid = (
        (gx >= 0) & (gx < w) &
        (gy >= 0) & (gy < h)
    )

    result = np.zeros(len(p))
    result[valid] = dist[gy[valid], gx[valid]]

    return np.maximum(0, result - res * math.sqrt(2))

def sample_path(p):
    samples = []

    for a, b in zip(p[:-1], p[1:]):
        n = max(1, math.ceil(np.linalg.norm(b-a) / 0.01))

        for t in np.linspace(0, 1, n, endpoint=False):
            samples.append(a + t * (b-a))

    samples.append(p[-1])
    return np.array(samples)

def curve_region(p):
    return (
        (p[:, 0] < -3.3) &
        (p[:, 1] > 3.5) &
        (p[:, 1] < 6.8)
    )

def curvature(p):
    a = p[1:-1] - p[:-2]
    b = p[2:] - p[1:-1]

    cross = np.abs(a[:, 0]*b[:, 1] - a[:, 1]*b[:, 0])

    den = (
        np.linalg.norm(a, axis=1) *
        np.linalg.norm(b, axis=1) *
        np.linalg.norm(a+b, axis=1)
    )

    return 2 * cross / np.maximum(den, 1e-9)

def evaluate(p):
    s = sample_path(p)
    c = clearance(s)
    region = curve_region(s)

    k = curvature(p)
    local_k = k[curve_region(p[1:-1])]

    return (
        c.min(),
        c[region].min(),
        local_k.max(),
        k.max()
    )

# Smooth displacement around the U-turn.
def smoothstep(t):
    t = np.clip(t, 0, 1)
    return t*t*(3-2*t)

x, y = xy.T

wx = smoothstep((-3.3-x)/1.4)
wy = (
    smoothstep((y-3.5)/1.2) *
    smoothstep((6.8-y)/1.2)
)

weight = wx * wy

old = evaluate(xy)

print("===== ORIGINAL =====")
print("Local clearance:", round(old[1], 3), "m")
print("Local max curvature:", round(old[2], 3), "1/m")

best = None
best_score = -np.inf

print("\n===== TEST CANDIDATES =====")

for shift in [0.10, 0.15, 0.20, 0.25]:

    candidate = xy.copy()

    # Shift left, away from the inner wall.
    candidate[:, 0] -= shift * weight

    result = evaluate(candidate)

    print(
        f"Shift={shift:.2f} m | "
        f"clearance={result[1]:.3f} m | "
        f"curvature={result[2]:.3f} 1/m"
    )

    safe = (
        result[0] >= old[0] - 1e-6 and
        result[1] > old[1] + 1e-4 and
        result[2] <= old[2] * 1.02 and
        result[3] <= old[3] * 1.02
    )

    if safe:
        score = result[1] - 0.03 * result[2]

        if score > best_score:
            best_score = score
            best = (shift, candidate, result)

if best is None:
    print("\nSTOP: No suitable candidate.")
    print("Original path has not been changed.")
    raise SystemExit(0)

shift, new_xy, result = best

# Correct waypoint yaw to match the changed path.
old_d = np.gradient(xy, axis=0)
new_d = np.gradient(new_xy, axis=0)

old_heading = np.arctan2(old_d[:, 1], old_d[:, 0])
new_heading = np.arctan2(new_d[:, 1], new_d[:, 0])

new_yaw = wrap(yaw + wrap(new_heading-old_heading))

with open("widened_path.csv", "w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(["index", "x", "y", "yaw_rad"])

    for i, (p, a) in enumerate(zip(new_xy, new_yaw)):
        writer.writerow([i, p[0], p[1], a])

print("\n===== SELECTED PATH =====")
print("Selected shift:", shift, "m")
print("Waypoints:", len(new_xy))
print("Old clearance:", round(old[1], 3), "m")
print("New clearance:", round(result[1], 3), "m")
print("Old curvature:", round(old[2], 3), "1/m")
print("New curvature:", round(result[2], 3), "1/m")

plt.figure(figsize=(9, 7))

plt.imshow(
    img, cmap="gray",
    extent=[ox, ox+w*res, oy, oy+h*res],
    origin="upper"
)

plt.plot(
    xy[:, 0], xy[:, 1],
    "r--", linewidth=2,
    label="Original path"
)

plt.plot(
    new_xy[:, 0], new_xy[:, 1],
    "b-", linewidth=2,
    label="Widened path"
)

plt.xlim(-6.3, -2.0)
plt.ylim(3.0, 7.0)
plt.gca().set_aspect("equal")
plt.grid(alpha=0.2)
plt.legend()
plt.title("Track 2 - Widened U-turn")
plt.tight_layout()
plt.savefig("widened_curve_check.png", dpi=180)
plt.close()

print("\nSaved: widened_path.csv")
print("Saved: widened_curve_check.png")
