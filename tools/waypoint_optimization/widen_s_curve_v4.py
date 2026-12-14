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
    raise SystemExit("STOP: Rotated map origin.")

img = np.array(
    Image.open(map_file.parent / cfg["image"]).convert("L")
)

h, w = img.shape

prob = img.astype(float) / 255.0

if not cfg.get("negate", 0):
    prob = 1.0 - prob

free = prob < cfg["free_thresh"]

dist_map = distance_transform_edt(
    np.pad(free, 1, constant_values=False)
)[1:-1, 1:-1] * res

dist_map = np.maximum(
    dist_map - res*np.sqrt(2), 0
)

# Load best existing path.
with open("best_8lap_path.csv") as f:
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

def smoothstep(t):
    t = np.clip(t, 0, 1)
    return t**3 * (10 - 15*t + 6*t*t)

def bump(start, rise, fall, end):
    return (
        smoothstep((idx-start)/(rise-start)) *
        smoothstep((end-idx)/(end-fall))
    )

def clearance(p):
    col = (p[:, 0]-ox)/res - 0.5
    row = h - 0.5 - (p[:, 1]-oy)/res

    return map_coordinates(
        dist_map,
        [row, col],
        order=1,
        mode="constant",
        cval=0
    )

def sample_path(p):
    result = []

    for a, b in zip(p[:-1], p[1:]):
        length = np.linalg.norm(b-a)
        count = max(2, int(np.ceil(length/0.01))+1)

        result.append(
            np.linspace(a, b, count)
        )

    return np.vstack(result)

def curvature(p):
    a = p[1:-1] - p[:-2]
    b = p[2:] - p[1:-1]

    cross = np.abs(
        a[:, 0]*b[:, 1] -
        a[:, 1]*b[:, 0]
    )

    den = (
        np.linalg.norm(a, axis=1) *
        np.linalg.norm(b, axis=1) *
        np.linalg.norm(a+b, axis=1)
    )

    return 2*cross / np.maximum(den, 1e-9)

def evaluate(p):
    k = curvature(p)

    return np.array([
        clearance(sample_path(p)).min(),
        clearance(sample_path(p[280:296])).min(),
        clearance(sample_path(p[305:321])).min(),
        k[257:346].max(),
        k.max()
    ])

old = evaluate(xy)

print("===== ORIGINAL =====")
print("Global clearance:", round(old[0], 3))
print("Upper clearance:", round(old[1], 3))
print("Lower clearance:", round(old[2], 3))
print("Local curvature:", round(old[3], 3))
print("Global curvature:", round(old[4], 3))

best = None
best_score = -np.inf

shifts = np.arange(0.05, 0.51, 0.05)

# Try several smooth transition lengths.
for transition in [15, 20, 25]:

    upper = bump(
        280-transition, 280,
        295, 295+transition
    )

    lower = bump(
        305-transition, 305,
        320, min(345, 320+transition)
    )

    for right in shifts:
        for left in shifts:

            candidate = xy.copy()

            candidate[:, 0] += (
                right*upper - left*lower
            )

            result = evaluate(candidate)

            safe = (
                result[0] >= old[0]-1e-6
                and result[1] > old[1]+0.005
                and result[2] > old[2]+0.005
                and result[3] <= old[3]*1.02
                and result[4] <= old[4]*1.02
            )

            if not safe:
                continue

            score = (
                min(
                    result[1]-old[1],
                    result[2]-old[2]
                )
                + 0.5*(
                    result[1]+result[2]
                    -old[1]-old[2]
                )
                - 0.05*(result[3]-old[3])
            )

            if score > best_score:
                best_score = score
                best = (
                    right, left, transition,
                    candidate, result
                )

if best is None:
    print("STOP: No suitable candidate.")
    raise SystemExit(1)

right, left, transition, new_xy, result = best

# Update waypoint yaw.
def wrap(a):
    return (a+np.pi)%(2*np.pi)-np.pi

d0 = np.gradient(xy, axis=0)
d1 = np.gradient(new_xy, axis=0)

heading0 = np.arctan2(d0[:, 1], d0[:, 0])
heading1 = np.arctan2(d1[:, 1], d1[:, 0])

new_yaw = yaw.copy()

changed = np.abs(
    wrap(heading1-heading0)
) > 1e-10

new_yaw[changed] = wrap(
    yaw[changed] +
    wrap(heading1-heading0)[changed]
)

with open("widened_v4_path.csv", "w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(["index", "x", "y", "yaw_rad"])

    for i, (p, a) in enumerate(zip(new_xy, new_yaw)):
        writer.writerow([i, p[0], p[1], a])

print("\n===== SELECTED PATH =====")
print("Upper shift amplitude:", round(right, 3), "m")
print("Lower shift amplitude:", round(left, 3), "m")
print("Transition:", transition, "waypoints")
print("Waypoints:", n)

labels = [
    "Global clearance",
    "Upper clearance",
    "Lower clearance",
    "Local curvature",
    "Global curvature"
]

for label, before, after in zip(labels, old, result):
    print(f"{label}: {before:.3f} -> {after:.3f}")

plt.figure(figsize=(9, 12))

plt.imshow(
    img,
    cmap="gray",
    extent=[ox, ox+w*res, oy, oy+h*res],
    origin="upper"
)

plt.plot(
    xy[:, 0], xy[:, 1],
    "r--", linewidth=2,
    label="Original 8-lap path"
)

plt.plot(
    new_xy[:, 0], new_xy[:, 1],
    "b-", linewidth=2,
    label="Widened V4 path"
)

for i in range(255, 346, 5):
    plt.text(
        new_xy[i, 0], new_xy[i, 1],
        str(i), fontsize=8
    )

region = new_xy[255:346]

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
plt.xlabel("X (m)")
plt.ylabel("Y (m)")
plt.legend()
plt.title("Track 2 - Widened S Curve V4")
plt.tight_layout()
plt.savefig("widened_v4_check.png", dpi=180)
plt.close()

print("Saved: widened_v4_path.csv")
print("Saved: widened_v4_check.png")
