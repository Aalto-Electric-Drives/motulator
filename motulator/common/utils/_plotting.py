"""Helper functions for plots."""

from collections.abc import Sequence
from typing import TYPE_CHECKING, Any, cast

import numpy as np
from cycler import cycler

if TYPE_CHECKING:
    from matplotlib.axes import Axes
    from mpl_toolkits.mplot3d.axes3d import Axes3D


# %%
def set_style(latex: bool = False) -> None:
    """
    Configure matplotlib for screen viewing or for LaTeX documents.

    The plotting functions of motulator create their figures in the style for screen
    viewing, or in the style for LaTeX documents after it has been set with this
    function. The style can also be set before drawing other figures (e.g., in related
    packages).

    Parameters
    ----------
    latex : bool, optional
        Use the style for LaTeX documents instead of the style for screen viewing,
        defaults to False. This style requires a working LaTeX installation.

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


def _reset_style() -> bool:
    """Set the style again, keeping the choice of the LaTeX style, which is returned."""
    import matplotlib.pyplot as plt

    latex = bool(plt.rcParams["text.usetex"])
    set_style(latex)
    return latex


def new_axes(
    nrows: int = 1, height: float = 1.0, time_series: bool = False
) -> list["Axes"]:
    """
    Create a figure and return its axes, which are in rows and share the x-axis.

    The height of the figure is relative to the default height, or to the height of the
    time-series figures if `time_series` is True.

    """
    import matplotlib.pyplot as plt

    latex = _reset_style()
    width, default_height = plt.rcParams["figure.figsize"]
    if time_series:
        height *= 2.2 if latex else 1.8
    fig, axes = plt.subplots(
        nrows, 1, figsize=(width, height * default_height), sharex=True, squeeze=False
    )
    fig.align_ylabels()
    return list(axes[:, 0])


def set_t_lims(
    axes: Sequence["Axes"], t: np.ndarray, t_lims: tuple[float, float] | None = None
) -> None:
    """
    Set the limits of the time axes.

    By default, the automatic scaling is used without margins, covering the time
    instants `t` and the other plots on the axes.

    """
    for ax in axes:
        ax.update_datalim([(t[0], 0), (t[-1], 0)], updatey=False)
        ax.margins(x=0)
        if t_lims is not None:
            ax.set_xlim(t_lims)


def new_map_axes() -> "Axes3D":
    """Create a figure and return its 3D axes."""
    import matplotlib.pyplot as plt

    scale = 1.4 if _reset_style() else 1.0
    width, height = plt.rcParams["figure.figsize"]
    _, ax = plt.subplots(
        figsize=(scale * width, scale * height), subplot_kw={"projection": "3d"}
    )
    return cast("Axes3D", ax)


# %%
def has_signal(ctrl: Any, group: str, name: str) -> bool:
    """Check if the controller signal has values other than zero and NaN."""
    x = getattr(getattr(ctrl, group, None), name, 0)
    return bool(np.any(np.nan_to_num(x)))
