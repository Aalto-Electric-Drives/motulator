"""Switching-cycle averaged model of the dead time."""

from collections.abc import Callable, Sequence
from dataclasses import dataclass

import numpy as np


def averaged_gate_signals(
    d_abc: Sequence[float] | np.ndarray, t_d: float, T_half: float
) -> tuple[np.ndarray, np.ndarray]:
    """On-time fraction of the upper switch and the blanking fraction, see `ZOH`."""
    d = np.asarray(d_abc, dtype=float)
    delta = np.where((d > 0) & (d < 1), t_d / (2 * T_half), 0.0)
    q_hi = np.maximum(d - delta, 0)
    q_lo = np.maximum(1 - d - delta, 0)
    return q_hi, 1 - q_hi - q_lo


def _capacitive(x: np.ndarray) -> np.ndarray:
    """Current direction of a leg whose output capacitance the current charges."""
    x_abs = np.abs(x)
    return np.sign(x) * np.where(x_abs < 1, x_abs / 2, 1 - 0.5 / np.maximum(x_abs, 1))


@dataclass
class SmoothSign:
    """
    Smooth current-direction function of a converter leg.

    The direction is ``shape(i/i_th)``, where `i` is the phase current and `i_th` is the
    threshold current. By default, the phase current charges the output capacitance of
    the leg during the dead time, which reduces the effect of the dead time at low
    currents [#Bed2015]_. Then, ``shape(x)`` is ``x/2`` if ``abs(x) < 1`` and
    ``np.sign(x)*(1 - 1/(2*abs(x)))`` otherwise. The threshold current charges the
    capacitance just within the dead time, i.e., ``i_th = 2*C*u_dc/t_d``, where `C` is
    the output capacitance of one switch (the output capacitances of the two switches of
    the leg are in parallel), `u_dc` is the DC-bus voltage, and `t_d` is the dead time.
    This function can be given to `VoltageSourceConverter` and to
    `InverterNonlinearity`.

    Parameters
    ----------
    i_th : float
        Positive threshold current (A).
    shape : Callable[[ndarray], ndarray], optional
        Direction as a function of the phase current divided by `i_th`, an odd function
        that approaches 1 at high currents, e.g., ``lambda x: 2/np.pi*np.arctan(x)``
        [#Hin2010]_. Defaults to the function given above.

    References
    ----------
    .. [#Bed2015] Bedetti, Calligaro, Petrella, "Self-commissioning of inverter
       dead-time compensation by multiple linear regression based on a physical model,"
       IEEE Trans. Ind. Appl., 2015, https://doi.org/10.1109/TIA.2015.2436882

    .. [#Hin2010] Hinkkanen, Harnefors, Luomi, "Reduced-order flux observers with
       stator-resistance adaptation for speed-sensorless induction motor drives," IEEE
       Trans. Power Electron., 2010, https://doi.org/10.1109/TPEL.2009.2039650

    """

    i_th: float
    shape: Callable[[np.ndarray], np.ndarray] | None = None

    def __post_init__(self) -> None:
        if not self.i_th > 0:
            raise ValueError("The threshold current must be positive")

    def __call__(self, i_abc: np.ndarray) -> np.ndarray:
        """
        Compute the current directions.

        Parameters
        ----------
        i_abc : ndarray
            Phase currents (A).

        Returns
        -------
        ndarray
            Current directions in the range [-1, 1].

        """
        shape = self.shape if self.shape is not None else _capacitive
        return shape(i_abc / self.i_th)
