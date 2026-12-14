from pathlib import Path

# Reuse the verified map and path functions from V7.
source = Path("optimize_s_curve_v7.py").read_text()

marker = "# ================= SEARCH ================="

if marker not in source:
    raise SystemExit("STOP: V7 search marker not found")

exec(source.split(marker, 1)[0])

from scipy.optimize import least_squares

OUTPUT = Path("racing_line_v10_constant.csv")

START = 255
END = 356

TARGET_CURVATURE = 1.40
VEHICLE_LIMIT = math.tan(MAX_STEER) / WHEELBASE
MAX_SHIFT = 0.35

region = slice(START-3, END+4)

baseline_clearance = minimum_clearance(original[region])

indices = np.arange(START+1, END)

print("===== V10 OPTIMIZATION =====")
print(f"Editable points: {len(indices)}")
print(f"Required clearance: {baseline_clearance:.3f} m")
print(f"Vehicle limit: {VEHICLE_LIMIT:.3f} 1/m")

# Optimize each waypoint in both x and y.

def unpack(z):
    points = original.copy()

    points[indices] += z.reshape(-1, 2)

    return points

def local_curvature(points, step):
    i = np.arange(START-3, min(END+4, len(original)-3))

    a = points[i-step]
    b = points[i]
    c = points[i+step]

    u = b-a
    v = c-a

    ab = np.linalg.norm(u, axis=1)
    bc = np.linalg.norm(c-b, axis=1)
    ac = np.linalg.norm(v, axis=1)

    cross = np.abs(
        u[:, 0]*v[:, 1] - u[:, 1]*v[:, 0]
    )

    return 2*cross / np.maximum(ab*bc*ac, 1e-9)

def sample_segments(points):
    local = points[region]

    a = local[:-1]
    b = local[1:]

    t = np.linspace(0.0, 1.0, 16)

    return (
        a[:, None, :]
        + t[None, :, None]
        * (b-a)[:, None, :]
    ).reshape(-1, 2)

def residual(z):
    points = unpack(z)

    k1 = local_curvature(points, 1)
    k2 = local_curvature(points, 2)
    k3 = local_curvature(points, 3)

    samples = sample_segments(points)

    clear = clearance(samples)

    shift = np.linalg.norm(
        points[indices]-original[indices],
        axis=1
    )

    local = points[region]

    smoothness = (
        local[2:]
        - 2*local[1:-1]
        + local[:-2]
    )

    spacing = np.linalg.norm(
        np.diff(local, axis=0),
        axis=1
    )

    spacing_error = np.diff(spacing)

    return np.concatenate([
        20.0*spacing_error,
        100.0*np.maximum(k1-TARGET_CURVATURE, 0),
        80.0*np.maximum(k2-TARGET_CURVATURE, 0),
        60.0*np.maximum(k3-TARGET_CURVATURE, 0),

        1500.0*np.maximum(
            baseline_clearance-clear, 0
        ),

        1500.0*np.maximum(
            shift-MAX_SHIFT, 0
        ),

        10.0*smoothness.ravel(),

        0.5*z
    ])

z0 = np.zeros(len(indices)*2)

result = least_squares(
    residual,
    z0,
    bounds=(-MAX_SHIFT, MAX_SHIFT),
    max_nfev=500,
    verbose=2,
    ftol=1e-6,
    xtol=1e-6
)

candidate = unpack(result.x)

# ================= VALIDATION =================

k1 = local_curvature(candidate, 1)
k2 = local_curvature(candidate, 2)
k3 = local_curvature(candidate, 3)

clear = minimum_clearance(candidate[region])

shift = np.linalg.norm(
    candidate-original,
    axis=1
).max()

old_length = path_length(original[region])
new_length = path_length(candidate[region])

worst_k = max(k1.max(), k2.max(), k3.max())

print("\n===== V10 RESULT =====")
print(f"Curvature step 1: {k1.max():.3f}")
print(f"Curvature step 2: {k2.max():.3f}")
print(f"Curvature step 3: {k3.max():.3f}")
print(f"Worst curvature: {worst_k:.3f}")

print("\n===== CURVATURE PEAK LOCATIONS =====")

ii = np.arange(START-3, min(END+4, len(original)-3))

for step, values in [(1, k1), (2, k2), (3, k3)]:

    print(f"--- STEP {step} ---")

    for j in np.argsort(values)[-10:][::-1]:

        idx = int(ii[j])

        editable = START < idx < END

        print(
            f"idx={idx:3d} | "
            f"curvature={values[j]:.3f} | "
            f"editable={editable} | "
            f"x={candidate[idx,0]:.3f} | "
            f"y={candidate[idx,1]:.3f}"
        )

print(f"Vehicle limit: {VEHICLE_LIMIT:.3f}")
print(f"Clearance before: {baseline_clearance:.3f} m")
print(f"Clearance after: {clear:.3f} m")
print(f"Max shift: {shift:.3f} m")
print(f"Length before: {old_length:.3f} m")
print(f"Length after: {new_length:.3f} m")

# ================= PLOT =================

fig, axes = plt.subplots(1, 2, figsize=(15, 8))

ax = axes[0]

ax.imshow(
    image,
    cmap="gray",
    origin="upper",
    extent=[
        ox,
        ox+width*resolution,
        oy,
        oy+height*resolution
    ]
)

ax.plot(
    original[:, 0],
    original[:, 1],
    color="orange",
    label="V5 original"
)

ax.plot(
    candidate[:, 0],
    candidate[:, 1],
    color="cyan",
    label="V10 optimized"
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

ax = axes[1]

ii = np.arange(START-3, min(END+4, len(original)-3))

ax.plot(
    ii,
    curvature(original)[ii],
    label="V5 step 3"
)

ax.plot(ii, k3, label="V10 step 3")
ax.plot(ii, k1, alpha=0.6, label="V10 step 1")

ax.axhline(
    VEHICLE_LIMIT,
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

ax.grid(True)
ax.legend()

fig.tight_layout()
fig.savefig("racing_line_v10_check.png", dpi=150)

# ================= SAFETY GATE =================

errors = []

if clear < baseline_clearance - 1e-6:
    errors.append("Clearance decreased")

if shift > MAX_SHIFT + 1e-6:
    errors.append("Waypoint shift exceeded limit")

if new_length < old_length*0.98:
    errors.append("Path shortened excessively")

if worst_k > VEHICLE_LIMIT:
    errors.append("Curvature exceeds vehicle limit")

if errors:
    for error in errors:
        print("REJECT:", error)

    raise SystemExit(
        "STOP: Candidate not exported"
    )

# ================= EXPORT =================

for i in range(START-1, END+2):

    delta = candidate[i+1]-candidate[i-1]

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
print("Speed preserved: 0.400 m/s")
print("START-GOAL unchanged")
print("Original V5 preserved")

