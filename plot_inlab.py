import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

OUT_DIR = "graphs"

ODOM = dict(color="#2a78d6", linestyle="-", linewidth=1.0)

plt.rcParams.update({
    "font.size": 8,
    "axes.titlesize": 9,
    "axes.labelsize": 8,
    "legend.fontsize": 7,
    "figure.titlesize": 10,
    "axes.grid": True,
    "grid.alpha": 0.35,
})

MAP = "data/lab_euclidean/room"
GOALS = [(2.55, 2.10), (0.15, 0.00), (5.25, -0.75)]

RUN = "data/lab_euclidean/robotPose.csv"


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

    pose = np.loadtxt(RUN, delimiter=",", skiprows=1, usecols=(0, 1))

    fig, ax = plt.subplots(figsize=(6, 5), constrained_layout=True)
    ax.imshow(img, cmap="gray", extent=extent)
    ax.plot(pose[:, 0], pose[:, 1], label="Robot path (odometry)", **ODOM)
    ax.plot(pose[0, 0], pose[0, 1], "ko", markersize=4, label="Start")
    for i, (gx, gy) in enumerate(GOALS):
        ax.plot(gx, gy, "kx", markersize=6, markeredgewidth=1.5,
                label="Goal" if i == 0 else None)
        ax.text(gx + 0.1, gy + 0.1, f"Goal {i + 1}")

    ax.set_xlim(-1, 7)
    ax.set_ylim(-3, 3.7)
    ax.set_title("In-lab run (Euclidean)")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.legend(loc="best", framealpha=0.9)
    save(fig, "lab_run")


if __name__ == "__main__":
    main()
