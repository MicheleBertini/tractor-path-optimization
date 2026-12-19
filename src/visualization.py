"""Static map of the selected trajectory by operating mode."""

import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.lines import Line2D
import numpy as np
from src.state import OperatingMode as Mode


def save_map(field, path, headland, filename):
    colors = {
        Mode.WORKING: "#15745e",
        Mode.TURNING: "#335ec1",
        Mode.MOVING: "#963986",
        Mode.REVERSING: "#c8610f",
    }
    fig, ax = plt.subplots(figsize=(8, 8.5), facecolor="#fbfaf4")
    ax.set(
        aspect="equal",
        xlim=(0, field.width),
        ylim=(0, field.height),
        xlabel="East (m)",
        ylabel="North (m)",
        facecolor="#eff5ed",
    )
    for start in [0, field.height - headland]:
        ax.axhspan(start, start + headland, color="#f7ead3")
    points = np.array([s.position for s in path])
    segments = np.stack([points[:-1], points[1:]], axis=1)
    handles = []
    for mode, color in colors.items():
        style = "dashed" if mode == Mode.REVERSING else "solid"
        mask = [s.mode == mode for s in path[:-1]]
        ax.add_collection(
            LineCollection(
                segments[mask],
                colors=color,
                linewidths=1.6 if mode == Mode.WORKING else 1.1,
                linestyles=style,
            )
        )
        handles.append(Line2D([], [], color=color, label=mode.value, lw=2, ls=style))
    ax.scatter(
        *field.entrance, marker="v", color="#112936", clip_on=False, zorder=5, s=85
    )
    ax.set_title(
        f"Selected route   /   {headland:g} m headlands",
        loc="left",
        weight="bold",
        fontsize=17,
        pad=18,
    )
    ax.legend(
        handles=handles,
        ncol=4,
        loc="upper center",
        bbox_to_anchor=(0.5, -0.1),
        frameon=False,
    )
    fig.savefig(filename, dpi=155, bbox_inches="tight", pad_inches=0.35)
    plt.close(fig)
