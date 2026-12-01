
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
import sys

# Load CSV
filename = sys.argv[1] if len(sys.argv) > 1 else "build/feature_status.csv"
df = pd.read_csv(filename)

# Identify positions outside the camera's field of view
invalid = df[
    (df["px"] < 0) |
    (df["px"] >= 640) |
    (df["py"] < 0) |
    (df["py"] >= 480) |
    (~np.isfinite(df["px"])) |
    (~np.isfinite(df["py"]))
]

print("\nOut-of-bounds observations:", len(invalid))
print("Affected features:", invalid["id"].nunique())

print(
    invalid[["id", "timestamp", "px", "py", "ux", "uy"]]
    .head(20)
    .to_string(index=False)
)

# Exclude tracks containing invalid positions
invalid_ids = invalid["id"].unique()

print(f"Excluding {len(invalid_ids)} invalid feature tracks")

df = df[~df["id"].isin(invalid_ids)].copy()

# Plot settings
MIN_SAMPLES = 2
MIN_LIFETIME = 0.0  # Seconds
ZOOM_OUT = 1.10

# Sort observations chronologically for each feature
df = df.sort_values(["id", "timestamp"])

lifetimes = []
distances = []

for feature_id, group in df.groupby("id"):

    if len(group) < MIN_SAMPLES:
        continue

    timestamps = group["timestamp"].to_numpy()
    x = group["px"].to_numpy()
    y = group["py"].to_numpy()

    # Tracking duration (microseconds to seconds)
    lifetime = (timestamps[-1] - timestamps[0]) / 1e6

    if lifetime <= MIN_LIFETIME:
        continue

    # Total cumulative distance traveled in pixels
    dx = np.diff(x)
    dy = np.diff(y)

    distance = np.sum(np.sqrt(dx**2 + dy**2))

    if not np.isfinite(distance):
        continue

    lifetimes.append(lifetime)
    distances.append(distance)

lifetimes = np.array(lifetimes)
distances = np.array(distances)

if len(lifetimes) < 2 or np.ptp(lifetimes) == 0:
    raise ValueError("Not enough distinct tracking durations for regression.")

# Linear least-squares regression
slope, intercept = np.polyfit(lifetimes, distances, 1)

x_fit = np.linspace(0, lifetimes.max(), 200)
y_fit = slope * x_fit + intercept

# Calculate R-squared
predicted = slope * lifetimes + intercept

ss_res = np.sum((distances - predicted)**2)
ss_tot = np.sum((distances - distances.mean())**2)

r_squared = 1 - ss_res / ss_tot if ss_tot > 0 else np.nan

# Plot
fig, ax = plt.subplots(figsize=(10, 6))

ax.scatter(
    lifetimes,
    distances,
    s=18,
    alpha=0.45,
    label="Individual features"
)

ax.plot(
    x_fit,
    y_fit,
    color="red",
    linewidth=2,
    label=(
        f"Linear fit: y = {slope:.2f}x {intercept:+.2f}\n"
        f"$R^2$ = {r_squared:.3f}"
    )
)

ax.set_xlabel("Feature Tracking Duration (s)")
ax.set_ylabel("Total Distance Tracked (pixels)")
ax.set_title(
    f"Feature Tracking Distance vs. Duration\n"
    f"{len(lifetimes)} Features Analyzed, "
    f"{len(invalid_ids)} Out-of-Bounds Tracks Excluded"
)

# Zoom out to show the full distribution
ax.set_xlim(0, lifetimes.max() * ZOOM_OUT)
ax.set_ylim(
    min(0, y_fit.min()),
    max(distances.max(), y_fit.max(), 1) * ZOOM_OUT
)

ax.grid(True, alpha=0.25)
ax.legend()

plt.tight_layout()

# Print statistics
print("\nFeature Tracking Statistics")
print("---------------------------")
print(f"Features analyzed:       {len(lifetimes)}")
print(f"Mean lifetime:           {lifetimes.mean():.3f} s")
print(f"Median lifetime:         {np.median(lifetimes):.3f} s")
print(f"Maximum lifetime:        {lifetimes.max():.3f} s")
print(f"Mean distance:           {distances.mean():.2f} px")
print(f"Median distance:         {np.median(distances):.2f} px")
print(f"Maximum distance:        {distances.max():.2f} px")
print(f"Trend line slope:        {slope:.2f} px/s")
print(f"Trend line intercept:    {intercept:.2f} px")
print(f"R-squared:               {r_squared:.4f}")

plt.show()
