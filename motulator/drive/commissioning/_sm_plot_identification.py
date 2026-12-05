"""Plots of the standstill identification of synchronous machines."""

from collections.abc import Callable
from pathlib import Path

import numpy as np

from motulator.common.model._simulation import SimulationResults
from motulator.common.utils._plotting import save_and_show, setup_time_series_plot
from motulator.common.utils._utils import BaseValues, wrap
from motulator.drive.commissioning._sm_identification import PulseTestData
from motulator.drive.utils._sm_flux_maps import MagneticModel
from motulator.drive.utils._sm_plot_flux_maps import plot_map


def plot_pulse_tests(
    res: SimulationResults,
    data: PulseTestData,
    base: BaseValues | None = None,
    latex: bool = False,
    save_path: str | Path | None = None,
    **savefig_kwargs,
) -> None:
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
    latex : bool, optional
        Use LaTeX fonts for the labels. Enabling this option requires a working LaTeX
        installation, defaults to False.
    save_path : str | Path, optional
        Path to save the figure. If None, the figure is not saved.
    **savefig_kwargs
        Additional keyword arguments passed to plt.savefig().

    """
    import matplotlib.pyplot as plt

    pu = base is not None
    base = base if base is not None else BaseValues.unity()
    width, height = setup_time_series_plot(latex)
    fig, axes = plt.subplots(4, 1, figsize=(width, 0.8 * height), sharex=True)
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
    for ax, (ylabel, t_x, x, (label_d, label_q)) in zip(axes[:3], panels, strict=True):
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
    axes[3].plot(t_mdl, theta_mdl, label=r"$\vartheta_\mathrm{m}$")
    axes[3].plot(
        t, theta_m, "--", ds="steps-post", label=r"$\hat{\vartheta}_\mathrm{m}$"
    )
    lim = 1.2 * max(np.max(np.abs(theta_mdl)), np.nanmax(np.abs(theta_m)), 1.0)
    axes[3].set_ylim(-lim, lim)
    axes[3].set_ylabel("Angle (deg)")

    for ax in axes:
        for n in np.unique(data.test):
            t_n = data.t[data.test == n]
            ax.axvspan(t_n[0], t_n[-1], color="0.9")
        ax.legend(loc="center left", bbox_to_anchor=(1, 0.5))
    axes[-1].set_xlim(t_mdl[0], t_mdl[-1])
    axes[-1].set_xlabel("Time (s)")
    fig.align_ylabels()
    save_and_show(save_path, **savefig_kwargs)


def plot_flux_map_comparison(
    flux_map: Callable[[complex | np.ndarray], complex | np.ndarray],
    ref: MagneticModel,
    base: BaseValues | None = None,
    latex: bool = False,
) -> None:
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
    latex : bool, optional
        Use LaTeX fonts for the labels. Enabling this option requires a working LaTeX
        installation, defaults to False.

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
    for component in ("d", "q"):
        plot_map(surface, component, base, raw_data=ref, current_loci=loci, latex=latex)
