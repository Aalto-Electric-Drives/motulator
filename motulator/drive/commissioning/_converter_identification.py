"""Standstill identification of the voltage error of the converter."""

from collections.abc import Callable
from dataclasses import dataclass

import numpy as np
from scipy.optimize import fminbound, nnls

from motulator.common.control._base import TimeSeries
from motulator.common.utils._dead_time import SmoothSign
from motulator.common.utils._utils import abc2complex, complex2abc
from motulator.drive.commissioning._im_identification import _count_magnitudes
from motulator.drive.commissioning._single_axis_test import _average_directions, _steps


# %%
@dataclass
class DCStepData:
    """
    DC values of the current steps, one for each current magnitude.

    Parameters
    ----------
    i_s : ndarray
        DC stator current (A) in stationary coordinates, in the positive direction of
        the axis of the tests.
    u_s : ndarray
        DC stator voltage (V) in stationary coordinates at the DC current.

    """

    i_s: np.ndarray
    u_s: np.ndarray


@dataclass
class ConverterVoltageError:
    """
    Voltage error of the converter as a function of the phase currents.

    The dead time, the switching delays, and the threshold voltage of the power
    semiconductor devices reduce the voltage of a phase by ``u_delta*sign(i)``, where
    `i` is the phase current and `sign` is the current-direction function, see
    `SmoothSign`. The voltage error holds at the switching frequency and the DC-bus
    voltage at which it is identified. This model is a duty-ratio error, which can be
    given to `PWM` for the compensation. The compensation is too large in a leg that is
    clamped to a DC rail, as in discontinuous PWM and in overmodulation, since the dead
    time causes no voltage error in such a leg.

    Parameters
    ----------
    u_delta : float
        Voltage error (V) of a phase that is approached at high currents.
    sign : ~motulator.common.utils.SmoothSign
        Current-direction function.

    """

    u_delta: float
    sign: SmoothSign

    def __call__(
        self, i_abc: np.ndarray, d_abc: np.ndarray, u_dc: float, T_half: float
    ) -> np.ndarray:
        """
        Compute the duty-ratio error.

        The voltage error of each phase is divided by the DC-bus voltage. The duty
        ratios and the half carrier period are not used.

        Parameters
        ----------
        i_abc : ndarray, shape (3,)
            Phase currents (A).
        d_abc : ndarray, shape (3,)
            Duty ratios.
        u_dc : float
            DC-bus voltage (V).
        T_half : float
            Half carrier period (s).

        Returns
        -------
        ndarray, shape (3,)
            Duty-ratio errors.

        """
        return self.u_delta * self.sign(i_abc) / u_dc

    def voltage(self, i_s: complex | np.ndarray) -> complex | np.ndarray:
        """
        Compute the space vector of the voltage error.

        Parameters
        ----------
        i_s : complex | ndarray
            Stator current (A) in stationary coordinates.

        Returns
        -------
        complex | ndarray
            Voltage error (V) in stationary coordinates.

        """
        return self.u_delta * abc2complex(self.sign(complex2abc(i_s)))


# %%
def get_dc_step_data(ts: TimeSeries) -> DCStepData:
    """
    Compute the DC values of the current steps.

    The DC current and the DC voltage of a current step with a nonzero reference are the
    means over the second half of the step. The step must be long enough for the voltage
    to settle before its second half, e.g., about seven rotor time constants in the case
    of an induction machine, and the DC current must be within 10% of its reference. For
    each current magnitude, the results are averaged over the steps of each direction
    and then over the directions, the signs of the negative results being reversed,
    which mitigates the effect of an offset of the current measurement.

    Parameters
    ----------
    ts : TimeSeries
        Time series of the control system, see `StandstillTestControlSystem`.

    Returns
    -------
    DCStepData
        DC currents and DC voltages in the order of the current magnitudes.

    """
    i_ref, f = np.real(ts.ref.i_s), ts.ref.f
    u_s, i_s = ts.fbk.u_s_zoh, ts.fbk.i_s
    results = []
    for n, k in enumerate(_steps(ts)):
        if f[k[0]] or not i_ref[k[0]]:
            continue
        k_2 = k[k.size // 2 :]
        u_dc, i_dc = np.mean(u_s[k_2]), np.mean(i_s[k_2])
        if not abs(i_dc - i_ref[k[0]]) <= 0.1 * abs(i_ref[k[0]]):
            raise ValueError(f"The current of step {n} did not reach its reference")
        results.append((i_ref[k[0]], (i_dc, u_dc)))
    if not results:
        raise ValueError("No current steps with a nonzero reference were run")
    # From the coordinates of the tests to stationary coordinates
    i_dc, u_dc = np.exp(1j * ts.fbk.theta_c[0]) * _average_directions(results).T
    return DCStepData(i_dc, u_dc)


def fit_converter_voltage_error(
    i_s: np.ndarray,
    u_s: np.ndarray,
    shape: Callable[[np.ndarray], np.ndarray] | None = None,
) -> tuple[float, ConverterVoltageError]:
    """
    Fit the stator resistance and the voltage error of the converter to the DC values.

    The DC voltage is modeled as the resistive voltage drop ``R_s*i_s`` plus the voltage
    error of the converter, see `ConverterVoltageError` and [#Bed2015]_. For a given
    threshold current of the current-direction function, the resistance `R_s` and the
    voltage error `u_delta` are solved by means of nonnegative least squares, and the
    threshold current giving the smallest residual is selected. The resistance includes
    the on-state resistance of the power semiconductor devices.

    The currents should span from below the threshold current, where only the sum of the
    resistance and of the slope of the voltage error is observable, to high currents,
    where the voltage error approaches `u_delta`. An error is raised if the measurements
    do not identify the threshold current, i.e., if a range of threshold currents fits
    them equally well. This is the case, e.g., if the DC voltages are proportional to
    the currents, or if the current direction is constant at all the phase currents,
    as with a saturating `shape` above the threshold current.

    Parameters
    ----------
    i_s : ndarray
        DC stator currents (A) in stationary coordinates, see `get_dc_step_data`.
    u_s : ndarray
        DC stator voltages (V) in stationary coordinates, computed from the duty ratios
        without the compensation for the voltage error.
    shape : Callable[[ndarray], ndarray], optional
        Current direction as a function of the phase current divided by the threshold
        current, see `SmoothSign`. If not given, its default is used.

    Returns
    -------
    R_s : float
        Stator resistance (Ω).
    err : ConverterVoltageError
        Voltage error of the converter.

    References
    ----------
    .. [#Bed2015] Bedetti, Calligaro, Petrella, "Self-commissioning of inverter
       dead-time compensation by multiple linear regression based on a physical model,"
       IEEE Trans. Ind. Appl., 2015, https://doi.org/10.1109/TIA.2015.2436882

    """
    if _count_magnitudes(i_s) < 3:
        raise ValueError("Currents of at least three different magnitudes are needed")
    i_abc = complex2abc(i_s)
    u = np.concatenate([np.real(u_s), np.imag(u_s)])

    def fit(x: float) -> tuple[float, float, ConverterVoltageError]:
        sign = SmoothSign(float(np.exp(x)), shape)
        X = np.column_stack([i_s, abc2complex(sign(i_abc))])
        (R_s, u_delta), residual = nnls(np.concatenate([np.real(X), np.imag(X)]), u)
        return residual, float(R_s), ConverterVoltageError(float(u_delta), sign)

    # The residual may have several local minima, which are located on a grid and then
    # refined between the neighboring grid points. The grid extends above the largest
    # phase current, where the current directions may be linear in the currents.
    i_max = np.max(np.abs(i_abc))
    x = np.linspace(np.log(1e-4 * i_max), np.log(1e2 * i_max), 150)
    r = np.concatenate([[np.inf], [fit(x_k)[0] for x_k in x], [np.inf]])
    candidates = []
    for k in np.flatnonzero((r[1:-1] < r[:-2]) & (r[1:-1] <= r[2:])):
        x_1, x_2 = x[max(k - 1, 0)], x[min(k + 1, x.size - 1)]
        candidates += [x[k], fminbound(lambda x: fit(x)[0], x_1, x_2)]
    r_min, R_s, err = min(map(fit, candidates), key=lambda result: result[0])
    # The threshold current is identified if no other grid point fits nearly as well
    if np.sum(r[1:-1] <= r_min + 1e-6 * np.linalg.norm(u)) > 1:
        raise ValueError("The measurements do not identify the threshold current")
    return R_s, err
