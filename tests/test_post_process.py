"""
Tests for the post-processing of the controller time series.

Some controllers transform their post-processed signals to other coordinates and update
the angle `fbk.theta_c` of the coordinates accordingly. The tests check that the
stationary signals, `exp(1j*fbk.theta_c)` times each complex signal, are unchanged.

"""

from collections.abc import Callable
from copy import deepcopy
from math import pi
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest
from helpers import im_par

from motulator.common.control import ControlSystem, TimeSeries
from motulator.drive.control._base import Measurements
from motulator.drive.control._common import References as DriveReferences
from motulator.drive.control._im_observers import (
    SpeedFluxObserver,
    to_rotor_flux_coordinates,
)
from motulator.grid import control
from motulator.grid.control._common import References as GridReferences
from motulator.grid.control._gfm_observer import transform_to_v_c_coordinates
from motulator.grid.control._gfm_sequence_observer import (
    SequenceObserver,
    SequenceReferences,
)

# Angles of the coordinates, which wrap around +-pi after the transformation
THETA_C = np.array([0.0, 3.1, -3.1, 1.2, -2.0])
# Complex signals, including zero
X = np.array([0j, 2 + 3j, 1 - 2j, -2 + 1j, 3j])
# Vectors with which the new coordinates are aligned, including zero
ALIGN = np.array([0j, np.exp(0.8j), np.exp(-0.9j), 2 * np.exp(2j), np.exp(-2.5j)])
# Feedback signals of an induction machine drive
FBK_IM = SpeedFluxObserver(im_par()).compute_output(0j, Measurements(0j, u_dc=540))
# Feedback signals of the grid-forming controllers
MEAS_G = control.Measurements(0j, 0j, u_dc=650)
FBK_DO = control.DisturbanceObserver(
    control.GridConverterPars(L=3e-3, u_nom=325), T_s=250e-6
).compute_output(0j, MEAS_G)
FBK_SEQ = SequenceObserver(
    325, 2 * pi * 50, L=3e-3, w_o=2 * pi * 50, zeta_o=1, T_s=250e-6
).compute_output(0j, MEAS_G)


def time_series(fbk: Any, ref: Any, align: str) -> TimeSeries:
    """Time series with the default signals, except for the complex signals."""

    def group(signals: Any, **given: np.ndarray) -> SimpleNamespace:
        values = {
            name: np.array([value] * len(X)) for name, value in vars(signals).items()
        }
        values |= {
            name: X
            for name, value in vars(signals).items()
            if isinstance(value, complex)
        }
        return SimpleNamespace(**(values | given))

    return TimeSeries(
        t=np.arange(len(X)),
        fbk=group(fbk, theta_c=THETA_C, **{align: ALIGN}),
        ref=group(ref),
    )


def sequence_post_process(ts: TimeSeries) -> None:
    """Post-process with the sequence-observer-based grid-forming controller."""
    control.SequenceObserverBasedGridController(
        i_max=30, i_d_max=25, L=3e-3, u_nom=325, w_nom=2 * pi * 50, T_s=250e-6
    ).post_process(ts)


CASES: dict[str, tuple[Any, Any, str, Callable[[TimeSeries], None]]] = {
    "im_rotor_flux": (FBK_IM, DriveReferences(), "psi_r", to_rotor_flux_coordinates),
    "gfm_v_c": (FBK_DO, GridReferences(), "v_c", transform_to_v_c_coordinates),
    "gfm_sequence_v_cp": (FBK_SEQ, SequenceReferences(), "v_cp", sequence_post_process),
}


@pytest.mark.parametrize("case", CASES)
def test_transformation_keeps_stationary_signals(case: str) -> None:
    """All complex signals are rotated consistently with the updated angle."""
    fbk, ref, align, post_process = CASES[case]
    ts = time_series(fbk, ref, align)
    ts_new = deepcopy(ts)
    post_process(ts_new)

    theta_c, theta_c_new = ts.fbk.theta_c, ts_new.fbk.theta_c
    assert np.all(np.abs(theta_c_new) <= pi)
    assert theta_c_new != pytest.approx(theta_c)  # The coordinates changed
    for group, group_new in ((ts.fbk, ts_new.fbk), (ts.ref, ts_new.ref)):
        for name, x in vars(group).items():
            if np.iscomplexobj(x):
                x_new = vars(group_new)[name]
                assert np.exp(1j * theta_c_new) * x_new == pytest.approx(
                    np.exp(1j * theta_c) * x
                ), name


@pytest.mark.parametrize("case", CASES)
def test_missing_references(case: str) -> None:
    """The references that are not given are NaN, except for the gate enable."""
    _, ref, _, _ = CASES[case]
    given = [name for name, value in vars(ref).items() if not np.isnan(value).any()]
    assert given == ["enabled"]


def test_own_signals() -> None:
    """
    Saved arrays are copies.

    The coordinate transformation rotates arrays of space vectors but not signals in
    stationary coordinates.

    """
    ctrl, signals = ControlSystem(), SimpleNamespace(x=np.zeros(2))
    ctrl.save(0.0, own=signals)
    signals.x[:] = 1.0
    ctrl.save(1e-4, own=signals)
    assert ctrl.post_process().own.x.tolist() == [[0, 0], [1, 1]]

    ts = time_series(FBK_IM, DriveReferences(), "psi_r")
    ts.fbk.own, ts.fbk.own_ab = np.column_stack([X, 2 * X]), X
    to_rotor_flux_coordinates(ts)
    assert ts.fbk.own == pytest.approx(np.column_stack([ts.fbk.i_s, 2 * ts.fbk.i_s]))
    assert ts.fbk.own_ab == pytest.approx(X)


def test_varying_signals() -> None:
    """
    A signal is NaN at the timesteps in which it is not given.

    This applies to numbers, arrays, and sequences, and the time series can be
    post-processed also between the timesteps.

    """
    ctrl = ControlSystem()
    ctrl.save(0.0, own=SimpleNamespace(x=1.0))
    ctrl.save(1.0, own=SimpleNamespace(x=2.0, y=3j, z=np.array([4.0, 5.0])))
    for _ in range(2):  # The repeated post-processing does not change the signals
        assert ctrl.post_process().own.x.tolist() == [1, 2]
    ctrl.save(2.0, own=SimpleNamespace(y=6j, d_abc=(0.1, 0.2, 0.3)))
    ctrl.save(3.0, other=SimpleNamespace(x=7.0))
    ts, nan = ctrl.post_process(), np.nan
    np.testing.assert_array_equal(ts.own.x, [1, 2, nan, nan])
    np.testing.assert_array_equal(ts.own.y, [nan, 3j, 6j, nan])
    np.testing.assert_array_equal(ts.own.z, [[nan] * 2, [4, 5], [nan] * 2, [nan] * 2])
    d_abc = [[nan] * 3, [nan] * 3, [0.1, 0.2, 0.3], [nan] * 3]
    np.testing.assert_array_equal(ts.own.d_abc, d_abc)
    np.testing.assert_array_equal(ts.other.x, [nan, nan, nan, 7])
