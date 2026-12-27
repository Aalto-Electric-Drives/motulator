"""Plots of the standstill identification of synchronous machines."""

from collections.abc import Callable, Sequence
from typing import TYPE_CHECKING

import numpy as np

from motulator.common.model._simulation import SimulationResults
from motulator.common.utils._plotting import new_axes, set_t_lims
from motulator.common.utils._utils import BaseValues, wrap
from motulator.drive.commissioning._sm_identification import PulseTestData
from motulator.drive.utils._sm_flux_maps import MagneticModel
from motulator.drive.utils._sm_plot_flux_maps import plot_map

if TYPE_CHECKING:
    from matplotlib.axes import Axes
    from mpl_toolkits.mplot3d.axes3d import Axes3D


def plot_pulse_tests(
    res: SimulationResults,
    data: PulseTestData,
    base: BaseValues | None = None,
    axes: Sequence["Axes"] | None = None,
) -> list["Axes"]:
    """
    Plot the waveforms of the pulse tests.

    The voltage references and the currents are plotted in the coordinates of the
    tests, and the flux linkages of the samples in the coordinates of `data`, which are
    rotor coordinates if the rotor movement is compensated for. The electrical rotor
    angle of the samples is compared with that of the system model, both relative to
    the coordinates of the tests. The complete cycles are shaded.

    Parameters
    ----------
    res : ~motulator.common.model.SimulationResults
        Simulation results of the tests.
    data : PulseTestData
        Samples of the tests, see `get_pulse_test_data`.
    base : ~motulator.drive.utils.BaseValues, optional
        Base values for scaling the waveforms. If not given, the waveforms are plotted
        in SI units.
    axes : Sequence[~matplotlib.axes.Axes], optional
        Four axes to plot on. If not given, a new figure is created.

    Returns
    -------
    list[~matplotlib.axes.Axes]
        Axes of the subplots.

    """
    pu = base is not None
    base = base if base is not None else BaseValues.unity()
    new = axes is None
    axes = new_axes(4, 0.8, time_series=True) if axes is None else list(axes)
    ctrl, mdl = res.ctrl, res.mdl

    # Samples, with the lines broken between the tests
    k = np.flatnonzero(np.diff(data.test)) + 1
    t, psi_s, theta_m = (
        np.insert(x, k, np.nan) for x in (data.t, data.psi_s_dq, data.theta_m)
    )
    panels = [
        (
            f"Voltage ({'p.u.' if pu else 'V'})",
            ctrl.t,
            ctrl.ref.u_s / base.u,
            (r"$u_\mathrm{d}^\mathrm{ref}$", r"$u_\mathrm{q}^\mathrm{ref}$"),
        ),
        (
            f"Current ({'p.u.' if pu else 'A'})",
            ctrl.t,
            ctrl.fbk.i_s / base.i,
            (r"$i_\mathrm{d}$", r"$i_\mathrm{q}$"),
        ),
        (
            f"Flux linkage ({'p.u.' if pu else 'Vs'})",
            t,
            psi_s / base.psi,
            (r"$\hat{\psi}_\mathrm{d}$", r"$\hat{\psi}_\mathrm{q}$"),
        ),
    ]
    *axes_dq, ax_angle = axes
    for ax, (ylabel, t_x, x, (label_d, label_q)) in zip(axes_dq, panels, strict=True):
        ax.plot(t_x, x.real, ds="steps-post", label=label_d)
        ax.plot(t_x, x.imag, ds="steps-post", label=label_q)
        ax.set_ylabel(ylabel)

    # Rotor angle of the system model and of the samples in the coordinates of the
    # tests, symmetric limits
    k_mdl = mdl.t >= ctrl.t[0]
    t_mdl, theta_mdl = mdl.t[k_mdl], mdl.machine.theta_m[k_mdl]
    theta_c = ctrl.fbk.theta_c[0]  # Constant angle of the coordinates of the tests
    theta_mdl = np.degrees(wrap(theta_mdl - theta_c))
    theta_m = np.degrees(wrap(theta_m - theta_c))
    ax_angle.plot(t_mdl, theta_mdl, label=r"$\vartheta_\mathrm{m}$")
    ax_angle.plot(
        t, theta_m, "--", ds="steps-post", label=r"$\hat{\vartheta}_\mathrm{m}$"
    )
    if new:
        lim = 1.2 * max(np.max(np.abs(theta_mdl)), np.nanmax(np.abs(theta_m)), 1.0)
        ax_angle.set_ylim(-lim, lim)
    ax_angle.set_ylabel("Angle (deg)")

    for ax in axes:
        for n in np.unique(data.test):
            t_n = data.t[data.test == n]
            ax.axvspan(t_n[0], t_n[-1], color="0.9")
        ax.legend(loc="center left", bbox_to_anchor=(1, 0.5))
    set_t_lims(axes, t_mdl)
    ax_angle.set_xlabel("Time (s)")
    return axes


def plot_flux_map_comparison(
    flux_map: Callable[[complex | np.ndarray], complex | np.ndarray],
    ref: MagneticModel,
    base: BaseValues | None = None,
    axes: Sequence["Axes3D"] | None = None,
) -> list["Axes3D"]:
    """
    Compare a flux map with reference data.

    The d and q components of the flux map are plotted as surfaces over the current
    range of the reference data, with the constant-current loci at the currents of the
    reference data, which are shown as points. The points lie at the intersections of
    the loci if the flux map agrees with the reference data.

    Parameters
    ----------
    flux_map : Callable[[complex | ndarray], complex | ndarray]
        Flux linkage (Vs) as a function of the current (A).
    ref : MagneticModel
        Reference flux map on a rectilinear grid of the current, ascending along the
        axes.
    base : ~motulator.drive.utils.BaseValues, optional
        Base values for scaling the maps. If not given, the maps are plotted in SI
        units.
    axes : Sequence[~mpl_toolkits.mplot3d.axes3d.Axes3D], optional
        3D axes to plot on, one for each component. If not given, new figures are
        created.

    Returns
    -------
    list[~mpl_toolkits.mplot3d.axes3d.Axes3D]
        Axes of the components.

    """
    i_d, i_q = np.real(ref.i_s_dq[:, 0]), np.imag(ref.i_s_dq[0, :])
    d, q = np.meshgrid(
        np.linspace(i_d[0], i_d[-1], 64),
        np.linspace(i_q[0], i_q[-1], 64),
        indexing="ij",
    )
    i_s_dq = d + 1j * q
    surface = MagneticModel(i_s_dq, np.asarray(flux_map(i_s_dq)), flux_map)
    i_base = 1.0 if base is None else base.i
    loci = (i_d / i_base, i_q / i_base)
    ax_d, ax_q = axes if axes is not None else (None, None)
    return [
        plot_map(surface, "d", base, raw_data=ref, current_loci=loci, ax=ax_d),
        plot_map(surface, "q", base, raw_data=ref, current_loci=loci, ax=ax_q),
    ]
