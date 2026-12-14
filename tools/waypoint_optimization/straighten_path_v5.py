import csv
import yaml
import numpy as np
import matplotlib.pyplot as plt

from pathlib import Path
from PIL import Image
from scipy.ndimage import distance_transform_edt, map_coordinates

# Load original map.
map_file = Path(__file__).resolve().parents[2] / "maps/my_map.yaml"

with open(map_file) as f:
    cfg = yaml.safe_load(f)

res = float(cfg["resolution"])
ox, oy, angle = cfg["origin"]

if abs(angle) > 1e-6:
    raise SystemExit("STOP: Rotated map.")

img = np.array(
    Image.open(map_file.parent / cfg["image"]).convert("L")
)

h, w = img.shape

prob = img.astype(float) / 255.0

if not cfg.get("negate", 0):
    prob = 1.0 - prob

free = prob < cfg["free_thresh"]

dm = distance_transform_edt(
    np.pad(free, 1, constant_values=False)
)[1:-1, 1:-1] * res

dm = np.maximum(dm-res*np.sqrt(2), 0)

# Load best 9-lap trajectory.
with open("best_9lap_path.csv") as f:
    rows = list(csv.DictReader(f))

xy = np.array([
    [float(r["x"]), float(r["y"])]
    for r in rows
])

yaw = np.array([
    float(r["yaw_rad"]) for r in rows
])

n = len(xy)

if n != 360:
    raise SystemExit("STOP: Expected 360 waypoints.")

idx = np.arange(n)

def clearance(p):
    col = (p[:, 0]-ox)/res - 0.5
    row = h-0.5-(p[:, 1]-oy)/res

    return map_coordinates(
        dm, [row, col],
        order=1,
        mode="constant",
        cval=0
    )

def sample_path(p):
    samples = []

    for a, b in zip(p[:-1], p[1:]):
        length = np.linalg.norm(b-a)

        samples.append(np.linspace(
            a, b,
            max(2, int(np.ceil(length/0.01))+1)
        ))

    return np.vstack(samples)

def curvature(p):
    a = p[1:-1]-p[:-2]
    b = p[2:]-p[1:-1]

    cross = np.abs(
        a[:, 0]*b[:, 1]-a[:, 1]*b[:, 0]
    )

    den = (
        np.linalg.norm(a, axis=1) *
        np.linalg.norm(b, axis=1) *
        np.linalg.norm(a+b, axis=1)
    )

    return 2*cross/np.maximum(den, 1e-9)

def smoothstep(t):
    t = np.clip(t, 0, 1)
    return t**3*(10-15*t+6*t*t)

def evaluate(p):
    k = curvature(p)

    return np.array([
        clearance(sample_path(p)).min(),
        clearance(sample_path(p[24:122])).min(),
        k[23:121].max(),
        k.max(),
        np.linalg.norm(
            np.diff(p, axis=0), axis=1
        ).sum()
    ])

old = evaluate(xy)

print("===== ORIGINAL =====")
print("Global clearance:", old[0])
print("Local clearance:", old[1])
print("Local curvature:", old[2])
print("Path length:", old[4])

best = None
best_score = -np.inf

# Search alternative straight sections.
for start in [35, 40, 45]:

    for end in [95, 100, 105]:

        dy = xy[end, 1]-xy[start, 1]

        if abs(dy) < 1e-6:
            continue

        # Straight line x(y).
        line_x = xy[start, 0] + (
            xy[:, 1]-xy[start, 1]
        ) * (
            xy[end, 0]-xy[start, 0]
        ) / dy

        weight = (
            smoothstep((idx-25)/(start-25)) *
            smoothstep((120-idx)/(120-end))
        )

        for offset in np.arange(-0.30, 0.31, 0.05):

            for strength in [0.50, 0.75, 1.00]:

                candidate = xy.copy()

                candidate[:, 0] += (
                    strength * weight *
                    (line_x+offset-xy[:, 0])
                )

                result = evaluate(candidate)

                safe = (
                    result[0] >= old[0]-1e-6
                    and result[1] >= old[1]-1e-6
                    and result[2] <= old[2]
                    and result[3] <= old[3]
                )

                if not safe:
                    continue

                core_curvature = curvature(
                    candidate[start:end+1]
                ).mean()

                score = (
                    -core_curvature
                    + 0.20*(old[4]-result[4])
                    + 0.20*result[1]
                )

                if score > best_score:
                    best_score = score

                    best = (
                        candidate, result,
                        start, end,
                        offset, strength
                    )

if best is None:
    raise SystemExit("STOP: No safe straight line found.")

new_xy, result, start, end, offset, strength = best

# Update waypoint heading.
def wrap(a):
    return (a+np.pi)%(2*np.pi)-np.pi

d0 = np.gradient(xy, axis=0)
d1 = np.gradient(new_xy, axis=0)

heading0 = np.arctan2(d0[:, 1], d0[:, 0])
heading1 = np.arctan2(d1[:, 1], d1[:, 0])

new_yaw = yaw.copy()

delta = wrap(heading1-heading0)
changed = np.abs(delta) > 1e-10

new_yaw[changed] = wrap(
    yaw[changed]+delta[changed]
)

with open("racing_line_v5.csv", "w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(["index", "x", "y", "yaw_rad"])

    for i, (p, a) in enumerate(zip(new_xy, new_yaw)):
        writer.writerow([i, p[0], p[1], a])

print("\n===== SELECTED PATH =====")
print("Straight section:", start, "->", end)
print("Offset:", round(offset, 3), "m")
print("Straightening strength:", strength)
print("Waypoints:", n)

labels = [
    "Global clearance",
    "Local clearance",
    "Local curvature",
    "Global curvature",
    "Path length"
]

for label, before, after in zip(labels, old, result):
    print(f"{label}: {before:.3f} -> {after:.3f}")

# Compare original and new paths.
plt.figure(figsize=(9, 12))

plt.imshow(
    img, cmap="gray",
    extent=[ox, ox+w*res, oy, oy+h*res],
    origin="upper"
)

plt.plot(
    xy[:, 0], xy[:, 1],
    "r--", linewidth=2,
    label="Original 9-lap path"
)

plt.plot(
    new_xy[:, 0], new_xy[:, 1],
    "b-", linewidth=2,
    label="Racing line V5"
)

plt.plot(
    new_xy[start:end+1, 0],
    new_xy[start:end+1, 1],
    color="limegreen",
    linewidth=3,
    label="Straight section"
)

for i in range(25, 121, 5):
    plt.text(
        new_xy[i, 0],
        new_xy[i, 1],
        str(i), fontsize=8
    )

region = np.vstack([
    xy[25:121], new_xy[25:121]
])

plt.xlim(
    region[:, 0].min()-1.5,
    region[:, 0].max()+1.5
)

plt.ylim(
    region[:, 1].min()-0.5,
    region[:, 1].max()+0.5
)

plt.gca().set_aspect("equal")
plt.grid(alpha=0.2)
plt.legend()
plt.xlabel("X (m)")
plt.ylabel("Y (m)")
plt.title("Track 2 - Racing Line V5")
plt.tight_layout()
plt.savefig("racing_line_v5_check.png", dpi=180)
plt.close()

print("Saved: racing_line_v5.csv")
print("Saved: racing_line_v5_check.png")
