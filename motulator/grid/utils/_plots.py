"""Plotting functions for grid converters."""

from collections.abc import Sequence
from typing import TYPE_CHECKING

import numpy as np

from motulator.common.model._simulation import SimulationResults
from motulator.common.utils._plotting import has_signal, new_axes, set_t_lims
from motulator.common.utils._utils import BaseValues, complex2abc

if TYPE_CHECKING:
    from matplotlib.axes import Axes


# %%
def _plot_powers(ax, ctrl, mdl, base: BaseValues) -> None:
    """Plot active and reactive powers."""
    # Calculate powers
    p_g = 1.5 * np.real(mdl.ac_filter.e_g_ab * np.conj(mdl.ac_filter.i_g_ab))
    q_g = 1.5 * np.imag(mdl.ac_filter.e_g_ab * np.conj(mdl.ac_filter.i_g_ab))

    ax.plot(
        ctrl.t,
        ctrl.ref.p_g / base.p,
        "--",
        label=r"$p_\mathrm{g}^\mathrm{ref}$",
        ds="steps-post",
    )
    ax.plot(mdl.t, p_g / base.p, label=r"$p_\mathrm{g}$")

    if has_signal(ctrl, "ref", "q_g"):
        ax.plot(
            ctrl.t,
            ctrl.ref.q_g / base.p,
            "--",
            label=r"$q_\mathrm{g}^\mathrm{ref}$",
            ds="steps-post",
        )
    ax.plot(mdl.t, q_g / base.p, label=r"$q_\mathrm{g}$")
    ax.legend()


def _plot_currents(ax, ctrl, base: BaseValues) -> None:
    """Plot converter currents."""
    ax.plot(
        ctrl.t,
        np.real(ctrl.ref.i_c / base.i),
        "--",
        label=r"$i_\mathrm{cd}^\mathrm{ref}$",
        ds="steps-post",
    )
    ax.plot(
        ctrl.t,
        np.real(ctrl.fbk.i_c / base.i),
        label=r"$i_\mathrm{cd}$",
        ds="steps-post",
    )
    ax.plot(
        ctrl.t,
        np.imag(ctrl.ref.i_c / base.i),
        "--",
        label=r"$i_\mathrm{cq}^\mathrm{ref}$",
        ds="steps-post",
    )
    ax.plot(
        ctrl.t,
        np.imag(ctrl.fbk.i_c / base.i),
        label=r"$i_\mathrm{cq}$",
        ds="steps-post",
    )
    ax.legend()


def _plot_voltages(ax, ctrl, mdl, base: BaseValues) -> None:
    """Plot voltages."""
    ax.plot(
        ctrl.t,
        np.abs(ctrl.fbk.u_c / base.u),
        label=r"$\hat{u}_\mathrm{c}$",
        ds="steps-post",
    )

    if has_signal(ctrl, "ref", "v_c"):
        ax.plot(
            ctrl.t,
            np.abs(ctrl.ref.v_c / base.u),
            label=r"$v_\mathrm{c}^\mathrm{ref}$",
            ds="steps-post",
        )

    if hasattr(ctrl.fbk, "v_c"):
        ax.plot(
            ctrl.t,
            np.abs(ctrl.fbk.v_c / base.u),
            label=r"$\hat{v}_\mathrm{c}$",
            ds="steps-post",
        )

    if has_signal(ctrl, "ref", "u_dc"):
        ax.plot(
            ctrl.t,
            ctrl.ref.u_dc / np.sqrt(3) / base.u,
            "--",
            label=r"$u_\mathrm{dc}^\mathrm{ref}/\sqrt{3}$",
            ds="steps-post",
        )

    ax.plot(
        ctrl.t,
        ctrl.fbk.u_dc / np.sqrt(3) / base.u,
        "--",
        label=r"$u_\mathrm{dc}/\sqrt{3}$",
        ds="steps-post",
    )
    ax.plot(mdl.t, np.abs(mdl.ac_source.e_g_ab / base.u), "--", label=r"$e_\mathrm{g}$")

    ax.set_ylim(bottom=0, auto=None)
    ax.legend()


def plot_control_signals(
    res: SimulationResults,
    base: BaseValues | None = None,
    t_lims: tuple[float, float] | None = None,
    axes: Sequence["Axes"] | None = None,
) -> list["Axes"]:
    """
    Plot control signals and converter voltages.

    The powers, the converter current components in the controller coordinates, and the
    voltage magnitudes are plotted. A control system is required.

    Parameters
    ----------
    res : ~motulator.common.model.SimulationResults
        Simulation results.
    base : BaseValues, optional
        Base values for scaling the waveforms. If not given, the waveforms are plotted
        in SI units.
    t_lims : tuple[float, float], optional
        Time axis limits. If None, uses full time range.
    axes : Sequence[~matplotlib.axes.Axes], optional
        Three axes to plot on. If not given, a new figure is created.

    Returns
    -------
    list[~matplotlib.axes.Axes]
        Axes of the subplots.

    """
    pu = base is not None
    base = base if base is not None else BaseValues.unity()
    ax1, ax2, ax3 = new_axes(3, time_series=True) if axes is None else axes
    _plot_powers(ax1, res.ctrl, res.mdl, base)
    _plot_currents(ax2, res.ctrl, base)
    _plot_voltages(ax3, res.ctrl, res.mdl, base)
    ax1.set_ylabel(f"Power ({'p.u.' if pu else 'W'})")
    ax2.set_ylabel(f"Current ({'p.u.' if pu else 'A'})")
    ax3.set_ylabel(f"Voltage ({'p.u.' if pu else 'V'})")
    set_t_lims([ax1, ax2, ax3], res.mdl.t, t_lims)
    ax3.set_xlabel("Time (s)")
    return [ax1, ax2, ax3]


# %%
def _plot_three_phase_voltages(
    ax, mdl, base: BaseValues, plot_pcc_voltage: bool
) -> None:
    """Plot three-phase voltages."""
    if plot_pcc_voltage:
        u_g_abc = complex2abc(mdl.ac_filter.u_g_ab).T
        ax.plot(
            mdl.t,
            u_g_abc / base.u,
            label=[r"$u_\mathrm{ga}$", r"$u_\mathrm{gb}$", r"$u_\mathrm{gc}$"],
        )
    else:
        e_g_abc = complex2abc(mdl.ac_source.e_g_ab).T
        ax.plot(
            mdl.t,
            e_g_abc / base.u,
            label=[r"$e_\mathrm{ga}$", r"$e_\mathrm{gb}$", r"$e_\mathrm{gc}$"],
        )
    ax.legend()


def _plot_three_phase_currents(ax, mdl, base: BaseValues) -> None:
    """Plot three-phase currents."""
    i_g_abc = complex2abc(mdl.ac_filter.i_g_ab).T
    ax.plot(
        mdl.t,
        i_g_abc / base.i,
        label=[r"$i_\mathrm{ga}$", r"$i_\mathrm{gb}$", r"$i_\mathrm{gc}$"],
    )
    ax.legend()


def _plot_phase_angles(ax, mdl, ctrl) -> None:
    """Plot phase angles."""
    ax.plot(mdl.t, 180 / np.pi * mdl.ac_source.theta_g, label=r"$\theta_\mathrm{g}$")
    ax.plot(
        ctrl.t,
        180 / np.pi * ctrl.fbk.theta_c,
        "--",
        label=r"$\theta_\mathrm{c}$",
        ds="steps-post",
    )
    ax.legend()
    ax.set_ylim(-180, 180)
    ax.set_yticks([-180, -90, 0, 90, 180])


def plot_grid_waveforms(
    res: SimulationResults,
    base: BaseValues | None = None,
    t_lims: tuple[float, float] | None = None,
    plot_pcc_voltage: bool = True,
    axes: Sequence["Axes"] | None = None,
) -> list["Axes"]:
    """
    Plot grid waveforms and phase angles.

    The phase angles are the grid voltage angle and the angle `fbk.theta_c` of the
    coordinates of the post-processed controller signals. For the observer-based
    grid-forming controllers, these coordinates are aligned with the estimated
    quasi-static converter voltage `v_c` (or its positive-sequence component). Without a
    control system, e.g., for a diode bridge, the phase angles are not plotted.

    Parameters
    ----------
    res : ~motulator.common.model.SimulationResults
        Simulation results.
    base : BaseValues, optional
        Base values for scaling the waveforms. If not given, the waveforms are plotted
        in SI units.
    t_lims : tuple[float, float], optional
        Time axis limits. If None, uses full time range.
    plot_pcc_voltage : bool, optional
        If True, plot the phase voltage waveforms at the point of common coupling (PCC).
        Otherwise, plot the grid voltage waveforms, defaults to True.
    axes : Sequence[~matplotlib.axes.Axes], optional
        Three axes to plot on, or two without a control system. If not given, a new
        figure is created.

    Returns
    -------
    list[~matplotlib.axes.Axes]
        Axes of the subplots.

    """
    pu = base is not None
    base = base if base is not None else BaseValues.unity()
    # Without a control system, the phase angles are not plotted
    n = 2 if res.ctrl is None else 3
    axes = new_axes(n, n / 3, time_series=True) if axes is None else list(axes)
    if len(axes) != n:
        raise ValueError(f"{n} axes must be given")
    _plot_three_phase_voltages(axes[0], res.mdl, base, plot_pcc_voltage)
    _plot_three_phase_currents(axes[1], res.mdl, base)
    axes[0].set_ylabel(f"Voltage ({'p.u.' if pu else 'V'})")
    axes[1].set_ylabel(f"Current ({'p.u.' if pu else 'A'})")
    if res.ctrl is not None:
        _plot_phase_angles(axes[2], res.mdl, res.ctrl)
        axes[2].set_ylabel("Angle (deg)")
    set_t_lims(axes, res.mdl.t, t_lims)
    axes[-1].set_xlabel("Time (s)")
    return axes
