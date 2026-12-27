"""Tests for the utility functions."""

from math import pi

import matplotlib.pyplot as plt
import numpy as np
import pytest
from helpers import ipmsm_cvc, ipmsm_par, sm_drive

from motulator.common.model import SimulationResults
from motulator.common.utils import harmonics, set_style
from motulator.drive import model, utils


def test_harmonics_of_sawtooth() -> None:
    """The mean and the harmonics of a sawtooth wave, given by its steps only, equal its
    Fourier coefficients."""
    t = np.array([0, 0.02, 0.02, 0.04, 0.04, 0.047])
    x = np.array([-1.0, 1.0, -1.0, 1.0, -1.0, -0.3])
    n = np.arange(8)
    c = np.where(n > 0, 1j / (pi * np.maximum(n, 1)), 0)
    np.testing.assert_allclose(harmonics(t, x, 50, n), c, atol=1e-12)


def test_harmonics_of_space_vector() -> None:
    """The harmonics of a space vector with unevenly spaced samples are its components
    rotating in the positive and negative directions."""
    w = 2 * pi * 50
    t = np.sort(np.random.default_rng(1).uniform(0, 0.05, 20_000))
    x = 0.3 + 2 * np.exp(1j * (w * t + 0.4)) + 0.5 * np.exp(-5j * w * t)
    c = [0.3, 2 * np.exp(0.4j), 0.5, 0]
    np.testing.assert_allclose(harmonics(t, x, 50, [0, 1, -5, 7]), c, atol=1e-4)
    assert harmonics(t, x.real, 50, 0) == pytest.approx(0.3, abs=1e-4)


def test_harmonics_of_invalid_signals() -> None:
    """A signal shorter than the period, a frequency that is not positive, and time
    instants in descending order are errors."""
    t, x = np.array([0, 0.01, 0.02]), np.ones(3)
    cases = ((t, 20, "shorter"), (t, -50, "positive"), (t, 0, "positive"))
    for t_k, f, match in (*cases, (t[::-1], 50, "ascending")):
        with pytest.raises(ValueError, match=match):
            harmonics(t_k, x, f, 1)


def _simulate(t_stop: float) -> SimulationResults:
    """Simulate a drive for plotting."""
    ctrl = ipmsm_cvc()
    ctrl.set_speed_ref(lambda t: 10.0)
    return model.Simulation(sm_drive(), ctrl).simulate(t_stop=t_stop)


def test_plot_axes() -> None:
    """The plotting functions return their axes, plot on the given axes, and keep the
    style for LaTeX documents."""
    res = _simulate(0.01)
    with plt.rc_context():
        plt.switch_backend("Agg")
        axes = utils.plot(res)
        assert len(axes) == 5 and not plt.rcParams["text.usetex"]
        n_lines = len(axes[0].lines)
        assert utils.plot(res, subplots=["speed"], axes=axes[:1]) == axes[:1]
        assert len(axes[0].lines) == 2 * n_lines
        set_style(latex=True)
        utils.plot_stator_waveforms(res)
        assert plt.rcParams["text.usetex"]
        plt.close("all")


def test_plot_limits() -> None:
    """Plots of two simulations on the same axes or on shared axes show both of them
    completely. The given time limits and the limits of the given axes are kept."""
    res_a, res_b = _simulate(0.02), _simulate(0.01)
    with plt.rc_context():
        plt.switch_backend("Agg")
        axes = utils.plot(res_a, subplots=["speed"])
        utils.plot(res_b, subplots=["speed"], axes=axes)
        assert axes[0].get_xlim() == pytest.approx((0, 0.02))
        # Signals of the control system only, in the opposite order
        _, axes = plt.subplots(1, 2, sharex=True)
        for ax, res in zip(axes, (res_b, res_a), strict=True):
            utils.plot(res, subplots=["current"], axes=[ax])
        assert axes[0].get_xlim() == pytest.approx((0, 0.02))
        axes = utils.plot(res_a, subplots=["speed"], t_lims=(0.005, 0.015))
        utils.plot(res_b, subplots=["speed"], axes=axes)
        assert axes[0].get_xlim() == pytest.approx((0.005, 0.015))
        axes = utils.MachineCharacteristics(ipmsm_par(), 10.0).plot_current_vs_torque()
        x_lims = axes[0].get_xlim()
        utils.MachineCharacteristics(ipmsm_par(), 5.0).plot_current_vs_torque(axes)
        assert axes[0].get_xlim() == x_lims
        plt.close("all")
