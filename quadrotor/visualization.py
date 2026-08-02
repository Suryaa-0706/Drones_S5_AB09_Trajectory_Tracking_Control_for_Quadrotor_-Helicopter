"""Plotting helpers for simulation outputs."""

from __future__ import annotations

from typing import Dict, List


def plot_position(history: List[Dict[str, object]]) -> None:
    try:
        import matplotlib.pyplot as plt
    except ImportError as exc:
        raise ImportError("matplotlib is required for visualization") from exc

    t = [row["t"] for row in history]
    x = [row["state"]["x"] for row in history]
    y = [row["state"]["y"] for row in history]
    z = [row["state"]["z"] for row in history]

    xr = [row["reference"]["position"][0] for row in history]
    yr = [row["reference"]["position"][1] for row in history]
    zr = [row["reference"]["position"][2] for row in history]

    fig, axs = plt.subplots(3, 1, sharex=True, figsize=(8, 8))
    for ax, s, r, lbl in [(axs[0], x, xr, "x"), (axs[1], y, yr, "y"), (axs[2], z, zr, "z")]:
        ax.plot(t, s, label=f"{lbl}")
        ax.plot(t, r, "--", label=f"{lbl}_ref")
        ax.legend()
        ax.grid(True)
    axs[-1].set_xlabel("Time [s]")
    plt.tight_layout()
    plt.show()
