"""Helper functions for plots."""

from collections.abc import Sequence
from pathlib import Path
from typing import Any

import numpy as np
from cycler import cycler
from numpy.typing import ArrayLike


# %%
def set_style(latex: bool = False) -> None:
    """
    Configure matplotlib for screen viewing or for LaTeX documents.

    The plotting functions of motulator use this style, and it can be set before drawing
    other figures in the same style (e.g., in related packages).

    Parameters
    ----------
    latex : bool, optional
        Use the style for LaTeX documents instead of the style for screen viewing,
        defaults to False.

    """
    import matplotlib.pyplot as plt

    plt.style.use("default")
    plt.rcParams.update(
        {
            "axes.prop_cycle": cycler("color", ["b", "r", "m", "c"]),
            "lines.linewidth": 1,
            "axes.grid": True,
            "axes3d.grid": True,
            "text.usetex": latex,
            "figure.constrained_layout.use": not latex,
        }
    )
    if latex:
        plt.rcParams.update(
            {
                "text.latex.preamble": r"\usepackage{newtxtext}\usepackage{newtxmath}",
                "font.family": "serif",
                "font.serif": ["Liberation Serif"],
                "mathtext.fontset": "dejavuserif",
                "font.size": 8,
                "axes.labelsize": 8,
                "legend.fontsize": 8,
                "xtick.labelsize": 8,
                "ytick.labelsize": 8,
                "figure.figsize": [3.5, 2.5],
                # Fixed margins
                "figure.subplot.left": 0.18,
                "figure.subplot.right": 0.95,
                "figure.subplot.bottom": 0.18,
                "figure.subplot.top": 0.95,
            }
        )


def setup_time_series_plot(latex: bool) -> tuple[float, float]:
    """Set the style and return the figure size (width, height) for time series."""
    import matplotlib.pyplot as plt

    set_style(latex)
    width, height = plt.rcParams["figure.figsize"]
    return width, height * (2.2 if latex else 1.8)


def setup_map_plot(latex: bool) -> tuple[float, float]:
    """Set the style and return the figure size (width, height) for 3D map plots."""
    import matplotlib.pyplot as plt

    set_style(latex)
    width, height = plt.rcParams["figure.figsize"]
    if latex:
        plt.rcParams.update({"savefig.pad_inches": 0.3})
        return 1.4 * width, 1.4 * height
    return width, height


# %%
def has_signal(ctrl: Any, group: str, name: str) -> bool:
    """Check if the controller signal has values other than zero and NaN."""
    x = getattr(getattr(ctrl, group, None), name, 0)
    return bool(np.any(np.nan_to_num(x)))


def configure_axes(
    axes: list,
    t_lims: tuple[float, float] | None,
    t_ticks: ArrayLike | None,
    y_lims: Sequence[tuple[float, float] | None] | None,
    y_ticks: Sequence[ArrayLike | None] | None,
) -> None:
    """Set the common x limits and ticks and the y limits and ticks of each axis."""
    for ax in axes:
        if t_lims is not None:
            ax.set_xlim(t_lims)
        if t_ticks is not None:
            ax.set_xticks(t_ticks)

    if y_lims is not None:
        for ax, ylim in zip(axes, y_lims, strict=False):
            if ylim is not None:
                ax.set_ylim(ylim)

    if y_ticks is not None:
        for ax, ytick in zip(axes, y_ticks, strict=False):
            if ytick is not None:
                ax.set_yticks(ytick)


# %%
def save_and_show(save_path: str | Path | None = None, **savefig_kwargs) -> None:
    """Save the figure to `save_path` with `savefig_kwargs`, if given, and show it."""
    import matplotlib.pyplot as plt

    if save_path is not None:
        save_path = Path(save_path)
        save_path.parent.mkdir(parents=True, exist_ok=True)
        plt.savefig(save_path, **{"bbox_inches": "tight", **savefig_kwargs})
    plt.show()
