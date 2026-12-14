import csv
import math
from pathlib import Path

import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import (
    gaussian_filter1d,
    distance_transform_edt,
    map_coordinates
)

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# ================= CONFIG =================

SOURCE = Path("racing_line_v5_constant.csv")
OUTPUT = Path("racing_line_v7_constant.csv")

MAP_YAML = Path(__file__).resolve().parents[2] / "maps/my_map.yaml"

START = 255
END = 350

CHECK_START = 270
CHECK_END = 346

WHEELBASE = 0.33
MAX_STEER = 0.5236

CURVATURE_LIMIT = math.tan(MAX_STEER) / WHEELBASE
TARGET_CURVATURE = 1.40

MAX_SHIFT = 0.35

# ================= LOAD CSV =================

with SOURCE.open() as f:
    rows = list(csv.reader(f))

header = []
data = []

for row in rows:
    try:
        float(row[1])
        float(row[2])
        data.append(row)
    except (ValueError, IndexError):
        header.append(row)

original = np.array([
    [float(row[1]), float(row[2])]
    for row in data
])

assert len(original) == 360
assert all(len(row) >= 5 for row in data)
assert all(
    abs(float(row[4]) - 0.40) < 1e-6
    for row in data
)

n = len(original)

# ================= LOAD MAP =================

with MAP_YAML.open() as f:
    meta = yaml.safe_load(f)

resolution = float(meta["resolution"])
ox, oy, oyaw = meta["origin"]

assert abs(oyaw) < 1e-6, "Rotated map unsupported"

image_path = Path(meta["image"])

if not image_path.is_absolute():
    image_path = MAP_YAML.parent / image_path

image = np.array(
    Image.open(image_path).convert("L"),
    dtype=float
)

if int(meta.get("negate", 0)):
    occupancy = image / 255.0
else:
    occupancy = 1.0 - image / 255.0

free = occupancy < float(meta.get("free_thresh", 0.196))

# Unknown cells are treated as occupied.
distance = distance_transform_edt(free) * resolution

height, width = image.shape

def clearance(points):
    col = (points[:, 0] - ox) / resolution - 0.5
    row = height - 0.5 - (points[:, 1] - oy) / resolution

    values = map_coordinates(
        distance,
        [row, col],
        order=1,
        mode="constant",
        cval=0.0
    )

    return np.maximum(
        0.0,
        values - resolution * math.sqrt(2)
    )

def dense_path(points):
    result = []

    for a, b in zip(points[:-1], points[1:]):
        count = max(
            2,
            int(math.ceil(np.linalg.norm(b-a) / 0.025)) + 1
        )

        for t in np.linspace(0, 1, count):
            result.append(a + t * (b-a))

    return np.array(result)

def minimum_clearance(points):
    return float(
        clearance(dense_path(points)).min()
    )

# ================= CURVATURE =================

def curvature(points, step=3):
    result = np.zeros(len(points))

    for i in range(step, len(points)-step):

        a = points[i-step]
        b = points[i]
        c = points[i+step]

        ab = np.linalg.norm(b-a)
        bc = np.linalg.norm(c-b)
        ac = np.linalg.norm(c-a)

        u = b-a
        v = c-a

        cross = abs(u[0]*v[1] - u[1]*v[0])

        result[i] = (
            2*cross / max(ab*bc*ac, 1e-9)
        )

    return result

def path_length(points):
    return float(
        np.linalg.norm(
            np.diff(points, axis=0), axis=1
        ).sum()
    )

# ================= BASELINE =================

region = slice(START-3, END+4)
check = slice(CHECK_START, CHECK_END)

original_k = curvature(original)

baseline_clearance = minimum_clearance(
    original[region]
)

baseline_length = path_length(
    original[region]
)

print("===== ORIGINAL =====")
print(f"S curvature: {original_k[check].max():.3f}")
print(f"Clearance: {baseline_clearance:.3f} m")
print(f"Length: {baseline_length:.3f} m")

# Smooth transition into and out of edited area.
weight = np.zeros(n)

t = np.linspace(0, 1, END-START+1)
weight[START:END+1] = np.sin(np.pi*t)**2

# ================= SEARCH =================

best = None
best_score = float("inf")
tested = 0
accepted = 0

for sigma in np.arange(1.0, 12.1, 0.5):

    smooth = gaussian_filter1d(
        original,
        sigma=sigma,
        axis=0,
        mode="nearest"
    )

    for strength in np.arange(0.1, 1.01, 0.1):

        tested += 1

        candidate = (
            original
            + (smooth-original)
            * weight[:, None]
            * strength
        )

        shift = np.linalg.norm(
            candidate-original,
            axis=1
        ).max()

        if shift > MAX_SHIFT:
            continue

        local = candidate[region]

        length = path_length(local)

        if length < baseline_length * 0.98:
            continue

        clear = minimum_clearance(local)

        if clear < baseline_clearance - 1e-6:
            continue

        k = curvature(candidate)

        local_k = float(k[check].max())

        # Also check transitions at both ends.
        if k[region].max() > original_k[region].max() + 1e-6:
            continue

        accepted += 1

        score = local_k + 0.05*shift

        if score < best_score:
            best_score = score

            best = (
                candidate.copy(),
                sigma,
                strength,
                float(shift),
                clear,
                local_k
            )

print(f"Tested: {tested}")
print(f"Accepted: {accepted}")

if best is None:
    raise SystemExit(
        "STOP: No candidate preserves clearance"
    )

candidate, sigma, strength, shift, clear, local_k = best

new_k = curvature(candidate)

print("===== BEST CANDIDATE =====")
print(f"Sigma: {sigma:.2f}")
print(f"Strength: {strength:.2f}")
print(f"Max shift: {shift:.3f} m")
print(f"Clearance before: {baseline_clearance:.3f} m")
print(f"Clearance after:  {clear:.3f} m")
print(f"S curvature before: {original_k[check].max():.3f}")
print(f"S curvature after:  {local_k:.3f}")
print(f"Vehicle limit: {CURVATURE_LIMIT:.3f}")

# ================= PLOT =================

fig, axes = plt.subplots(1, 2, figsize=(15, 8))

ax = axes[0]

ax.imshow(
    image,
    cmap="gray",
    origin="upper",
    extent=[
        ox,
        ox + width*resolution,
        oy,
        oy + height*resolution
    ]
)

ax.plot(
    original[:, 0],
    original[:, 1],
    color="orange",
    linewidth=2,
    label="V5"
)

ax.plot(
    candidate[:, 0],
    candidate[:, 1],
    color="cyan",
    linewidth=1.5,
    label="V7 candidate"
)

ax.set_xlim(
    original[region, 0].min()-0.8,
    original[region, 0].max()+0.8
)

ax.set_ylim(
    original[region, 1].min()-0.8,
    original[region, 1].max()+0.8
)

ax.set_aspect("equal")
ax.legend()
ax.set_title("S-Curve Racing Line")

ax = axes[1]

indices = np.arange(START-3, END+4)

ax.plot(indices, original_k[region], label="V5")
ax.plot(indices, new_k[region], label="V7 candidate")

ax.axhline(
    CURVATURE_LIMIT,
    color="red",
    linestyle="--",
    label="Vehicle limit"
)

ax.axhline(
    TARGET_CURVATURE,
    color="green",
    linestyle="--",
    label="Target"
)

ax.set_xlabel("Waypoint index")
ax.set_ylabel("Curvature (1/m)")
ax.grid(True)
ax.legend()

fig.tight_layout()
fig.savefig("racing_line_v7_check.png", dpi=150)

# Do not export an unqualified candidate.
if local_k > TARGET_CURVATURE:
    raise SystemExit(
        "STOP: Curvature target not reached. "
        "Review plot before further optimization."
    )

# ================= SAVE CSV =================

for i in range(START-1, END+2):

    delta = candidate[i+1] - candidate[i-1]

    yaw = math.atan2(delta[1], delta[0])

    data[i][1] = f"{candidate[i, 0]:.8f}"
    data[i][2] = f"{candidate[i, 1]:.8f}"
    data[i][3] = f"{yaw:.8f}"

with OUTPUT.open("w", newline="") as f:

    writer = csv.writer(f)
    writer.writerows(header)
    writer.writerows(data)

print("===== SUCCESS =====")
print(f"Saved: {OUTPUT}")
print("Speed: 0.400 m/s")
print("Original V5 preserved")
print("START-GOAL unchanged")
print("Plot: racing_line_v7_check.png")

