"""Helper functions and classes."""

from collections.abc import Callable
from dataclasses import dataclass
from math import inf, pi
from typing import Any

import numpy as np


# %%
def abc2complex(u: Any) -> Any:
    """
    Transform three-phase quantities to a complex space vector.

    Parameters
    ----------
    u : array_like, shape (3,)
        Phase quantities.

    Returns
    -------
    complex
        Complex space vector (peak-value scaling).

    Examples
    --------
    >>> from motulator.common.utils import abc2complex
    >>> y = abc2complex([1, 2, 3])
    >>> y
    (-1-0.5773502691896258j)

    """
    return (2 / 3) * u[0] - (u[1] + u[2]) / 3 + 1j * (u[1] - u[2]) / np.sqrt(3)


# %%
def complex2abc(u: Any) -> np.ndarray:
    """
    Transform a complex space vector to three-phase quantities.

    Parameters
    ----------
    u : complex
        Complex space vector (peak-value scaling).

    Returns
    -------
    ndarray, shape (3,)
        Phase quantities.

    Examples
    --------
    >>> from motulator.common.utils import complex2abc
    >>> y = complex2abc(1-.5j)
    >>> y
    array([ 1.       , -0.9330127, -0.0669873])

    """
    return np.array(
        [
            u.real,
            0.5 * (-u.real + np.sqrt(3) * u.imag),
            0.5 * (-u.real - np.sqrt(3) * u.imag),
        ]
    )


# %%
def line2complex(u: Any) -> Any:
    """
    Transform two line-to-line quantities to a complex space vector.

    Parameters
    ----------
    u : array_like, shape (2,)
        Line-to-line quantities `u_ab` and `u_bc`, e.g., measured voltages.

    Returns
    -------
    complex
        Complex space vector (peak-value scaling), without the zero sequence.

    Examples
    --------
    >>> from motulator.common.utils import line2complex
    >>> y = line2complex([2, -1])
    >>> y
    (1-0.5773502691896258j)

    """
    return (2 * u[0] + u[1]) / 3 + 1j * u[1] / np.sqrt(3)


# %%
def complex2line(u: Any) -> np.ndarray:
    """
    Transform a complex space vector to two line-to-line quantities.

    Parameters
    ----------
    u : complex
        Complex space vector (peak-value scaling).

    Returns
    -------
    ndarray, shape (2,)
        Line-to-line quantities `u_ab` and `u_bc`.

    Examples
    --------
    >>> from motulator.common.utils import complex2line
    >>> y = complex2line(1-.5j)
    >>> y
    array([ 1.9330127, -0.8660254])

    """
    u_abc = complex2abc(u)
    return np.array([u_abc[0] - u_abc[1], u_abc[1] - u_abc[2]])


# %%
class SequenceGenerator:
    """
    Sequence generator.

    The time array must be increasing. The output values are interpolated between the
    data points.

    Parameters
    ----------
    times : ndarray
        Time values.
    values : ndarray
        Output values.
    periodic : bool, optional
        Repeat the sequence with the period ``times[-1] - times[0]``, defaults to False.

    """

    def __init__(self, times: Any, values: Any, periodic: bool = False) -> None:
        self.times = times
        self.values = values
        self._period = times[-1] - times[0] if periodic else None

    def __call__(self, t: float) -> Any:
        """Interpolate the output."""
        return np.interp(t, self.times, self.values, period=self._period)


# %%
def wrap(theta: Any) -> Any:
    """
    Wrap an angle into the range [-pi, pi).

    Parameters
    ----------
    theta : float | ndarray
        Angle (rad).

    Returns
    -------
    float | ndarray
        Wrapped angle (rad).

    """
    return (theta + pi) % (2 * pi) - pi


# %%
@dataclass
class NominalValues:
    """
    Nominal values.

    Parameters
    ----------
    U : float
        Voltage (V, rms, line-to-line).
    I : float
        Current (A, rms).
    f : float
        Frequency (Hz).
    P : float
        Power (W).
    tau : float, optional
        Torque (Nm), defaults to 0.

    """

    U: float
    I: float  # noqa: E741
    f: float
    P: float
    tau: float = 0.0


# %%
@dataclass
class BaseValues:
    """
    Base values.

    Parameters
    ----------
    u : float
        Voltage (V, peak, line-to-neutral).
    i : float
        Current (A, peak).
    w : float
        Angular frequency (rad/s).
    psi : float
        Flux linkage (Vs).
    p : float
        Power (W).
    Z : float
        Impedance (Ω).
    L : float
        Inductance (H).
    C : float
        Capacitance (F).
    tau : float, optional
        Torque (Nm), defaults to 0.
    n_p : int, optional
        Number of pole pairs, defaults to 0.
    w_M : float, optional
        Mechanical angular frequency (rad/s), defaults to 0.

    """

    u: float
    i: float
    w: float
    psi: float
    p: float
    Z: float
    L: float
    C: float
    tau: float = 0.0
    n_p: int = 0
    w_M: float = 0.0

    @classmethod
    def from_nominal(cls, nom: NominalValues, n_p: int | None = None) -> "BaseValues":
        """
        Compute base values from nominal values.

        Parameters
        ----------
        nom : NominalValues
            Nominal values.
        n_p : int, optional
            Number of pole pairs. Defaults to None, in which case the mechanical base
            values are not computed.

        Returns
        -------
        BaseValues
            Base values.

        Notes
        -----
        The nominal torque is smaller than the base torque, since the base power equals
        the nominal apparent power and the power factor and efficiency are less than
        unity.

        """
        u = np.sqrt(2 / 3) * nom.U
        i = np.sqrt(2) * nom.I
        w = 2 * np.pi * nom.f
        psi = u / w
        p = 1.5 * u * i
        Z = u / i
        L = Z / w
        C = 1 / (Z * w)

        if n_p is None:
            return cls(u=u, i=i, w=w, psi=psi, p=p, Z=Z, L=L, C=C)
        tau = n_p * p / w
        w_M = w / n_p
        return cls(
            u=u, i=i, w=w, psi=psi, p=p, Z=Z, L=L, C=C, tau=tau, n_p=n_p, w_M=w_M
        )

    @classmethod
    def unity(cls) -> "BaseValues":
        """Create base values with all values set to 1."""
        return cls(u=1, i=1, w=1, psi=1, p=1, Z=1, L=1, C=1, tau=1, n_p=1, w_M=1)


# %%
def get_value(u: Any | Callable[[Any], Any], x: Any) -> Any:
    """
    Evaluate a quantity given either as a value or as a function.

    Parameters
    ----------
    u : Any | Callable[[Any], Any]
        Value or function, e.g., a load torque as a function of time.
    x : Any
        Argument of the function.

    Returns
    -------
    Any
        `u(x)` if `u` is callable, otherwise `u`.

    """
    return u(x) if callable(u) else u


# %%
def clip(value: float, min_value: float, max_value: float) -> float:
    """
    Limit a value to a range.

    Parameters
    ----------
    value : float
        Value.
    min_value : float
        Lower limit.
    max_value : float
        Upper limit.

    Returns
    -------
    float
        Limited value.

    """
    return max(min(value, max_value), min_value)


# %%
def sign(x: float) -> int:
    """Return the sign of x: -1 for negative, 0 for zero, 1 for positive."""
    return -1 if x < 0 else (1 if x > 0 else 0)


# %%
def harmonics(t: Any, x: Any, f: float, n: Any) -> Any:
    """
    Compute the mean and the harmonics of a signal over its last period.

    The Fourier coefficient of the order `n` is the mean of `x*exp(-2j*pi*n*f*t)` over
    the last period `1/f`, the signal `x` being interpolated linearly between its
    samples, which can be unevenly spaced. The order 0 gives the mean of the signal.
    For a real signal, the amplitude of the harmonic `n > 0` is twice the magnitude of
    the coefficient. For a space vector, the coefficient is the complex amplitude of
    the component rotating at the angular speed `2*pi*n*f`.

    Parameters
    ----------
    t : ndarray, shape (N,)
        Time instants (s) in ascending order.
    x : ndarray, shape (N,)
        Signal.
    f : float
        Fundamental frequency (Hz), positive.
    n : int | array_like
        Orders of the harmonics.

    Returns
    -------
    float | complex | ndarray
        Fourier coefficients of the given orders.

    Examples
    --------
    >>> import numpy as np
    >>> from motulator.common.utils import harmonics
    >>> t = np.linspace(0, 0.03, 3001)
    >>> x = 1 + 4 * np.cos(2 * np.pi * 50 * t)
    >>> np.abs(harmonics(t, x, 50, [0, 1, 2])).round(3)
    array([1., 2., 0.])

    """
    t, x = np.asarray(t), np.asarray(x)
    if not 0 < f < inf:
        raise ValueError("The fundamental frequency must be positive")
    if np.any(np.diff(t) < 0):
        raise ValueError("The time instants must be in ascending order")
    t_0 = t[-1] - 1 / f
    if t_0 < t[0] - 1e-9 / f:
        raise ValueError("The signal is shorter than the period")
    # Last period, starting from the interpolated value
    k = np.searchsorted(t, t_0, side="right")
    t, x = np.append(t_0, t[k:]), np.append(np.interp(t_0, t, x), x[k:])
    dt, dx = np.diff(t), np.diff(x)

    def coefficient(n: float) -> Any:
        if n == 0:
            return f * np.sum(dt * (x[:-1] + x[1:])) / 2
        # Exact integral of the piecewise linear signal times the exponential
        a = -2j * pi * n * f
        mid = np.exp(a * (t[:-1] + t[1:]) / 2) * np.sinc(n * f * dt)
        ends = x[-1] * np.exp(a * t[-1]) - x[0] * np.exp(a * t[0])
        return f * (ends - np.sum(dx * mid)) / a

    if np.ndim(n) == 0:
        return coefficient(n)
    return np.array([coefficient(k) for k in n])
