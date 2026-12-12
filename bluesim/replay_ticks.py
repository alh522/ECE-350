# AI-GENERATED (Claude Opus 5.5, 2026-11-30) -- appendix entry [N]
"""
replay_ticks.py -- animate one or more pid_path_new runs from their tick logs.

Run from the bluesim folder:
    python3 replay_ticks.py <ticks file> [<ticks file> ...] [speedup=4] [out=name.gif]

    no out=   -> plays in a window (screen-record it with Cmd+Shift+5)
    out=x.gif -> saves an animated GIF into logfiles/ (drag it into PowerPoint)
    speedup=4 -> playback speed: 4 = four times real time (default)

Left: the robots seen from above, the reference path dashed, each robot's trail.
Right: the forward-speed (caudal) command over time.
The last file given is drawn in the accent colour; the others in greys.
Each robot stops (marked x) when it reaches the goal, like in the simulation.
"""
import sys
import os
import numpy as np

args = [a for a in sys.argv[1:] if "=" not in a]
opts = dict(a.split("=", 1) for a in sys.argv[1:] if "=" in a)
OUT = opts.get("out")
SPEEDUP = float(opts.get("speedup", 4))

import matplotlib
if OUT:
    matplotlib.use("Agg")      # no window needed when saving to a file
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Polygon, Circle

ACCENT, GREYS, INK = "#C2511F", ["#9CA3AF", "#4B5563"], "#1F2328"
DT = 0.2          # one control tick in the simulation [s]
ROBOT = 130       # drawn robot length [mm]


def reference_path(name):
    """Same three paths as make_path() in pid_path_new.py, in mm."""
    if name == "straight":
        return np.array([[-2000, 0], [2000, 0]], dtype=float)
    if name == "curve":
        a = np.radians(np.linspace(-135, -45, 31))
        return np.column_stack([2500 * np.cos(a), 2500 * np.sin(a)])
    if name == "zigzag":
        return np.array([[-1400, -700], [0, -700], [0, 700], [1400, 700]], dtype=float)
    return None


def parse_name(path):
    """pidpath_<tag>_<path>_<ctrl>_<speed>_<noise>_..._s<seed>_ticks.csv"""
    parts = os.path.basename(path).replace("_ticks.csv", "").split("_")
    if len(parts) >= 6:
        speed = "adaptive speed" if parts[4] == "adaptive" else "speed " + parts[4]
        return parts[2], "{}, {}".format(parts[3].upper().replace("P", "P-only") if parts[3] == "p" else parts[3].upper(), speed)
    return None, os.path.basename(path)


def load(f):
    d = np.genfromtxt(f, delimiter=",", names=True)
    hit = np.where(d["reached"] > 0.5)[0]
    if len(hit) > 0:
        d = d[: hit[0] + 1]           # stop at the goal, like the scoring does
    return d, len(hit) > 0


if not args:
    print(__doc__)
    sys.exit(1)

runs = []
for i, f in enumerate(args):
    d, reached = load(f)
    path_name, label = parse_name(f)
    colour = ACCENT if i == len(args) - 1 else GREYS[i % len(GREYS)]
    runs.append(dict(d=d, reached=reached, path=path_name, label=label, colour=colour))

ref = reference_path(runs[0]["path"])
n_frames = max(len(r["d"]) for r in runs) + 15      # hold the last frame ~3 s
t_end = max(r["d"]["t_s"][-1] for r in runs)

fig, (ax, axs) = plt.subplots(1, 2, figsize=(12, 6), gridspec_kw={"width_ratios": [1.6, 1]})
fig.patch.set_facecolor("white")

# --- left: top-down view ---
allx = np.concatenate([r["d"]["x_mm"] for r in runs] + ([ref[:, 0]] if ref is not None else []))
ally = np.concatenate([r["d"]["y_mm"] for r in runs] + ([ref[:, 1]] if ref is not None else []))
pad = 350
ax.set_xlim(allx.min() - pad, allx.max() + pad)
ax.set_ylim(ally.min() - pad, ally.max() + pad)
ax.set_aspect("equal")
ax.add_patch(Circle((0, 0), 3000, fill=False, color="#D1D5DB", lw=1))      # tank wall
if ref is not None:
    ax.plot(ref[:, 0], ref[:, 1], "--", color=INK, lw=1.5, alpha=0.6, label="reference path")
ax.set_xlabel("x [mm]")
ax.set_ylabel("y [mm]")
for side in ("top", "right"):
    ax.spines[side].set_visible(False)
clock = ax.text(0.02, 0.97, "", transform=ax.transAxes, fontsize=13, va="top", color=INK)

# --- right: speed command ---
axs.set_xlim(0, t_end + 2)
axs.set_ylim(0, max(0.35, max(r["d"]["caudal"].max() for r in runs) + 0.05))
axs.set_xlabel("time [s]")
axs.set_title("Forward-speed command", fontsize=12, color=INK)
for side in ("top", "right"):
    axs.spines[side].set_visible(False)
axs.grid(alpha=0.3)

for r in runs:
    r["trail"], = ax.plot([], [], color=r["colour"], lw=2, label=r["label"])
    r["body"] = Polygon(np.zeros((3, 2)), closed=True, color=r["colour"], zorder=5)
    ax.add_patch(r["body"])
    r["goal"], = ax.plot([], [], "x", color=r["colour"], ms=10, mew=2.5, zorder=6)
    r["speed"], = axs.plot([], [], color=r["colour"], lw=2)
ax.legend(loc="lower right", fontsize=10, frameon=False)
fig.tight_layout()


def robot_shape(x, y, phi):
    """A small arrow-head triangle pointing along the heading."""
    pts = np.array([[ROBOT, 0], [-ROBOT * 0.5, ROBOT * 0.4], [-ROBOT * 0.5, -ROBOT * 0.4]])
    c, s = np.cos(phi), np.sin(phi)
    return pts @ np.array([[c, s], [-s, c]]) + [x, y]


def update(frame):
    t = 0.0
    for r in runs:
        d = r["d"]
        k = min(frame, len(d) - 1)
        t = max(t, d["t_s"][k])
        r["trail"].set_data(d["x_mm"][: k + 1], d["y_mm"][: k + 1])
        r["body"].set_xy(robot_shape(d["x_mm"][k], d["y_mm"][k], d["phi_rad"][k]))
        r["speed"].set_data(d["t_s"][: k + 1], d["caudal"][: k + 1])
        if r["reached"] and frame >= len(d) - 1:
            r["goal"].set_data([d["x_mm"][-1]], [d["y_mm"][-1]])
    clock.set_text("t = {:.1f} s".format(t))
    return []


anim = FuncAnimation(fig, update, frames=n_frames, interval=1000 * DT / SPEEDUP, blit=False, repeat=False)

if OUT:
    out_path = os.path.join("logfiles", OUT)
    anim.save(out_path, writer=PillowWriter(fps=int(round(SPEEDUP / DT))))
    print("saved", out_path)
else:
    plt.show()
# END AI-GENERATED
