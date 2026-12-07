"""Plots of the standstill identification of the voltage error of the converter."""

from pathlib import Path

import numpy as np

from motulator.common.utils._plotting import save_and_show, set_style
from motulator.common.utils._utils import BaseValues
from motulator.drive.commissioning._converter_identification import (
    ConverterVoltageError,
    DCStepData,
)


def plot_converter_voltage_error(
    data: DCStepData,
    R_s: float,
    err: ConverterVoltageError,
    base: BaseValues | None = None,
    err_act: ConverterVoltageError | None = None,
    latex: bool = False,
    save_path: str | Path | None = None,
    **savefig_kwargs,
) -> None:
    """
    Plot the voltage error of the converter as a function of the DC current.

    The components of the DC voltages along the current minus the resistive voltage
    drops are plotted as points and the same component of the fitted voltage error as a
    line. This component differs from the voltage error of a phase. E.g., along an axis
    perpendicular to the axis of a phase, it approaches ``2/sqrt(3)*u_delta`` at high
    currents.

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
    set_style(latex)
    _, ax = plt.subplots()
    i_dc = np.abs(data.i_s)
    T = data.i_s[-1] / i_dc[-1]  # Direction of the axis of the tests
    i_max = 1.05 * np.max(i_dc)
    i = np.linspace(0, i_max, 500)
    models = [(err, "-", "Fitted")]
    if err_act is not None:
        models.append((err_act, "--", "Actual"))
    for model, style, label in models:
        u = np.real(model.voltage(i * T) * np.conj(T))
        ax.plot(i / base.i, u / base.u, style, label=label)
    u = np.real((data.u_s - R_s * data.i_s) * np.conj(T))
    ax.plot(i_dc / base.i, u / base.u, "o", mfc="none", label="Tests")
    ax.set_xlim(0, i_max / base.i)
    ax.set_ylim(0, None)
    ax.set_xlabel(f"DC current ({'p.u.' if pu else 'A'})")
    ax.set_ylabel(f"Voltage error ({'p.u.' if pu else 'V'})")
    ax.legend(loc="lower right")
    save_and_show(save_path, **savefig_kwargs)
