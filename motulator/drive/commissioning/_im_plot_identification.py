"""Plots of the standstill identification of induction machines."""

from collections.abc import Callable, Sequence
from typing import TYPE_CHECKING

import numpy as np

from motulator.common.model._simulation import SimulationResults
from motulator.common.utils._plotting import new_axes, set_t_lims
from motulator.common.utils._utils import BaseValues
from motulator.drive.commissioning._im_identification import (
    FluxIntegrationData,
    LeakageData,
)
from motulator.drive.utils._im_saturation import StatorInductance
from motulator.drive.utils._parameters import CageImpedance

if TYPE_CHECKING:
    from matplotlib.axes import Axes


def _label(symbol: str, unit: str, pu: bool) -> str:
    return f"{symbol} ({'p.u.' if pu else unit})"


def plot_single_axis_tests(
    res: SimulationResults,
    base: BaseValues | None = None,
    axes: Sequence["Axes"] | None = None,
) -> list["Axes"]:
    """
    Plot the voltage reference and the current along the axis of the single-axis tests.

    Parameters
    ----------
    res : ~motulator.common.model.SimulationResults
        Simulation results of the tests.
    base : ~motulator.drive.utils.BaseValues, optional
        Base values for scaling the waveforms. If not given, the waveforms are plotted
        in SI units.
    axes : Sequence[~matplotlib.axes.Axes], optional
        Two axes to plot on. If not given, a new figure is created.

    Returns
    -------
    list[~matplotlib.axes.Axes]
        Axes of the subplots.

    """
    pu = base is not None
    base = base if base is not None else BaseValues.unity()
    new = axes is None
    ax1, ax2 = new_axes(2, 0.6, time_series=True) if axes is None else axes
    ctrl = res.ctrl
    u, i = np.real(ctrl.ref.u_s) / base.u, np.real(ctrl.fbk.i_s) / base.i
    ax1.plot(ctrl.t, u, ds="steps-post")
    ax2.plot(ctrl.t, i, ds="steps-post")
    if new:
        # Symmetric limits
        for ax, x in ((ax1, u), (ax2, i)):
            lim = 1.1 * np.max(np.abs(x))
            ax.set_ylim(-lim, lim)
    set_t_lims([ax1, ax2], ctrl.t)
    ax1.set_ylabel(_label("Voltage reference", "V", pu))
    ax2.set_ylabel(_label("Current", "A", pu))
    ax2.set_xlabel("Time (s)")
    return [ax1, ax2]


def plot_stator_inductance(
    data: FluxIntegrationData,
    L_s: StatorInductance,
    base: BaseValues | None = None,
    L_s_act: StatorInductance | None = None,
    ax: "Axes | None" = None,
) -> "Axes":
    """
    Plot the flux linkage as a function of the magnetizing current.

    The results of the flux-integration tests are plotted as points and the fitted
    model as a line.

    Parameters
    ----------
    data : FluxIntegrationData
        Results of the flux-integration tests.
    L_s : StatorInductance
        Fitted stator inductance.
    base : ~motulator.drive.utils.BaseValues, optional
        Base values for scaling. If not given, SI units are used.
    L_s_act : StatorInductance, optional
        Actual stator inductance, plotted for comparison if given.
    ax : ~matplotlib.axes.Axes, optional
        Axes to plot on. If not given, a new figure is created.

    Returns
    -------
    ~matplotlib.axes.Axes
        Axes of the plot.

    """
    pu = base is not None
    base = base if base is not None else BaseValues.unity()
    new = ax is None
    ax = new_axes()[0] if ax is None else ax
    i_max = np.max(data.i_s)
    i = np.linspace(0, i_max, 200)
    models = [(L_s, "-", "Fitted")]
    if L_s_act is not None:
        models.append((L_s_act, "--", "Actual"))
    for model, style, label in models:
        ax.plot(i / base.i, model.flux(i) / base.psi, style, label=label)
    ax.plot(data.i_s / base.i, data.psi_s / base.psi, "o", mfc="none", label="Tests")
    if new:
        ax.set_xlim(0, i_max / base.i)
        ax.set_ylim(0, None)
    ax.set_xlabel(_label(r"$i_\mathrm{m}$", "A", pu))
    ax.set_ylabel(_label(r"$\psi_\mathrm{s}$", "Vs", pu))
    ax.legend(loc="lower right")
    return ax


def plot_leakage_inductance(
    leak: LeakageData,
    base: BaseValues | None = None,
    L_ell_act: Callable[[np.ndarray], np.ndarray] | None = None,
    ax: "Axes | None" = None,
) -> "Axes":
    """
    Plot the leakage inductance as a function of the rotor current amplitude.

    The equivalent leakage inductances of the sinusoidal steps, see `get_leakage_data`,
    are plotted as points.

    Parameters
    ----------
    leak : LeakageData
        Leakage inductances of the sinusoidal steps.
    base : ~motulator.drive.utils.BaseValues, optional
        Base values for scaling. If not given, SI units are used.
    L_ell_act : Callable[[ndarray], ndarray], optional
        Actual chord leakage inductance (H), i.e., the ratio of the leakage flux linkage
        to the rotor current, as a function of the leakage flux linkage magnitude (Vs)
        at the DC bias. If given, it is plotted for comparison as a function of the
        rotor current magnitude.
    ax : ~matplotlib.axes.Axes, optional
        Axes to plot on. If not given, a new figure is created.

    Returns
    -------
    ~matplotlib.axes.Axes
        Axes of the plot.

    """
    pu = base is not None
    base = base if base is not None else BaseValues.unity()
    new = ax is None
    ax = new_axes()[0] if ax is None else ax
    i_max = 1.05 * np.max(leak.i_r)
    if L_ell_act is not None:
        # The flux range covers the rotor currents of the tests if L_ell_act decreases
        psi = np.linspace(0, i_max * L_ell_act(np.zeros(1))[0], 200)
        L = L_ell_act(psi)
        k = psi / L <= i_max
        ax.plot(
            psi[k] / L[k] / base.i, L[k] / base.L, "--", c="C1", label="Actual chord"
        )
    ax.plot(
        leak.i_r / base.i, leak.L_ell / base.L, "o", c="C2", mfc="none", label="Tests"
    )
    if new:
        ax.set_xlim(0, i_max / base.i)
    ax.set_xlabel(_label("Rotor current amplitude", "A", pu))
    ax.set_ylabel(_label("Leakage inductance", "H", pu))
    ax.legend(loc="upper right")
    return ax


def plot_rotor_impedance(
    f: np.ndarray,
    Z_0: np.ndarray,
    cage: CageImpedance,
    L_ell: float,
    base: BaseValues | None = None,
    cage_act: CageImpedance | None = None,
    L_ell_act: float | None = None,
    axes: Sequence["Axes"] | None = None,
) -> list["Axes"]:
    """
    Plot the rotor-branch impedance as a function of the frequency.

    The resistive part and the inductance, i.e., the reactive part divided by the
    angular frequency, of the rotor-branch impedances computed from the tests are
    plotted as points, and those of the fitted model as lines.

    Parameters
    ----------
    f : ndarray
        Frequencies (Hz) of the steps.
    Z_0 : ndarray
        Rotor-branch impedances (Ω) of the steps, see `rotor_branch_impedance`.
    cage : CageImpedance
        Fitted cage impedance.
    L_ell : float
        Fitted leakage inductance (H).
    base : ~motulator.drive.utils.BaseValues, optional
        Base values for scaling. If not given, SI units are used.
    cage_act : CageImpedance, optional
        Actual cage impedance, plotted for comparison together with `L_ell_act`.
    L_ell_act : float, optional
        Actual leakage inductance (H), given together with `cage_act`.
    axes : Sequence[~matplotlib.axes.Axes], optional
        Two axes to plot on. If not given, a new figure is created.

    Returns
    -------
    list[~matplotlib.axes.Axes]
        Axes of the subplots.

    """
    if (cage_act is None) != (L_ell_act is None):
        raise ValueError("cage_act and L_ell_act must be given together")
    pu = base is not None
    base = base if base is not None else BaseValues.unity()
    new = axes is None
    ax1, ax2 = new_axes(2, 0.6, time_series=True) if axes is None else axes
    f_max = np.max(f)
    f_fine = np.linspace(0, f_max, 200)[1:]
    w = 2 * np.pi * f_fine
    models = [(cage, L_ell, "-", "Fitted")]
    if cage_act is not None and L_ell_act is not None:
        models.append((cage_act, L_ell_act, "--", "Actual"))
    for model, L, style, label in models:
        Z = model.Z(1j * w) + 1j * w * L
        ax1.plot(f_fine, np.real(Z) / base.Z, style, label=label)
        ax2.plot(f_fine, np.imag(Z) / w / base.L, style, label=label)
    ax1.plot(f, np.real(Z_0) / base.Z, "o", mfc="none", label="Tests")
    ax2.plot(f, np.imag(Z_0) / (2 * np.pi * f) / base.L, "o", mfc="none", label="Tests")
    for ax in (ax1, ax2):
        ax.legend(loc="center left", bbox_to_anchor=(1, 0.5))
        if new:
            ax.set_xlim(0, f_max)
    ax1.set_ylabel(_label("Resistance", r"$\Omega$", pu))
    ax2.set_ylabel(_label("Inductance", "H", pu))
    ax2.set_xlabel("Frequency (Hz)")
    return [ax1, ax2]
