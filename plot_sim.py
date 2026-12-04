import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

OUT_DIR = "graphs"

EUCLIDEAN = dict(color="#2a78d6", linestyle="-", linewidth=1.0)
MANHATTAN = dict(color="#eb6834", linestyle="--", linewidth=1.5)

plt.rcParams.update({
    "font.size": 8,
    "axes.titlesize": 9,
    "axes.labelsize": 8,
    "legend.fontsize": 7,
    "figure.titlesize": 10,
    "axes.grid": True,
    "grid.alpha": 0.35,
})

MAP = "room"
GOALS = [(2.5, 2.1), (5.2, -0.7)]

RUNS = [
    ("data/sim_euclidean/robotPose.csv", "Euclidean", EUCLIDEAN),
    ("data/sim_manhattan/robotPose.csv", "Manhattan", MANHATTAN),
]


def save(fig, name):
    fig.savefig(os.path.join(OUT_DIR, name + ".png"), dpi=200)
    plt.close(fig)
    print("saved", name + ".png")


def main():
    os.makedirs(OUT_DIR, exist_ok=True)

    img = np.array(Image.open(MAP + ".pgm"))
    with open(MAP + ".yaml") as f:
        for line in f:
            if line.startswith("resolution"):
                res = float(line.split(":")[1])
            if line.startswith("origin"):
                ox, oy = [float(v) for v in line.split("[")[1].split(",")[:2]]

    h, w = img.shape
    extent = [ox, ox + w * res, oy, oy + h * res]

    fig, ax = plt.subplots(figsize=(6, 5), constrained_layout=True)
    ax.imshow(img, cmap="gray", extent=extent)
    for path, label, style in RUNS:
        pose = np.loadtxt(path, delimiter=",", skiprows=1, usecols=(0, 1))
        ax.plot(pose[:, 0], pose[:, 1], label=label, **style)
    ax.plot(0, 0, "ko", markersize=4, label="Start")
    for i, (gx, gy) in enumerate(GOALS):
        ax.plot(gx, gy, "kx", markersize=6, markeredgewidth=1.5,
                label="Goal" if i == 0 else None)
        ax.text(gx + 0.1, gy + 0.1, f"Goal {i + 1}")

    ax.set_xlim(-1, 7)
    ax.set_ylim(-3, 3.7)
    ax.set_title("Euclidean vs Manhattan (simulation)")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.legend(loc="best", framealpha=0.9)
    save(fig, "heuristics")


if __name__ == "__main__":
    main()
