"""Plots of the standstill identification of the voltage error of the converter."""

from typing import TYPE_CHECKING

import numpy as np

from motulator.common.utils._plotting import new_axes
from motulator.common.utils._utils import BaseValues
from motulator.drive.commissioning._converter_identification import (
    ConverterVoltageError,
    DCStepData,
)

if TYPE_CHECKING:
    from matplotlib.axes import Axes


def plot_converter_voltage_error(
    data: DCStepData,
    R_s: float,
    err: ConverterVoltageError,
    base: BaseValues | None = None,
    err_act: ConverterVoltageError | None = None,
    ax: "Axes | None" = None,
) -> "Axes":
    """
    Plot the voltage error of the converter as a function of the DC current.

    The components of the DC voltages along the current minus the resistive voltage
    drops are plotted as points and the same component of the fitted voltage error as a
    line. This component differs from the voltage error of a phase.

    Parameters
    ----------
    data : DCStepData
        DC values of the current steps.
    R_s : float
        Fitted stator resistance (Ω).
    err : ConverterVoltageError
        Fitted voltage error of the converter.
    base : ~motulator.drive.utils.BaseValues, optional
        Base values for scaling. If not given, SI units are used.
    err_act : ConverterVoltageError, optional
        Actual voltage error of the converter, plotted for comparison if given.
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
    i_dc = np.abs(data.i_s)
    exp_j_theta = data.i_s[-1] / i_dc[-1]  # Direction of the axis of the tests
    i_max = 1.05 * np.max(i_dc)
    i = np.linspace(0, i_max, 500)
    models = [(err, "-", "Fitted")]
    if err_act is not None:
        models.append((err_act, "--", "Actual"))
    for model, style, label in models:
        u = np.real(model.voltage(i * exp_j_theta) * np.conj(exp_j_theta))
        ax.plot(i / base.i, u / base.u, style, label=label)
    u = np.real((data.u_s - R_s * data.i_s) * np.conj(exp_j_theta))
    ax.plot(i_dc / base.i, u / base.u, "o", mfc="none", label="Tests")
    if new:
        ax.set_xlim(0, i_max / base.i)
        ax.set_ylim(0, None)
    ax.set_xlabel(f"DC current ({'p.u.' if pu else 'A'})")
    ax.set_ylabel(f"Voltage error ({'p.u.' if pu else 'V'})")
    ax.legend(loc="lower right")
    return ax
