"""Standstill identification of the magnetic model of synchronous machines."""

from collections.abc import Sequence
from dataclasses import dataclass, replace
from itertools import product

import numpy as np
from scipy.integrate import cumulative_trapezoid
from scipy.optimize import least_squares, nnls

from motulator.common.control._base import TimeSeries
from motulator.drive.utils._sm_flux_maps import (
    SaturationModelPMSyRM,
    SaturationModelSyRM,
)


# %%
@dataclass
class PulseTestData:
    """
    Samples of the complete cycles of the pulse tests.

    Parameters
    ----------
    t : ndarray
        Sampling instants (s).
    i_s_dq : ndarray
        Stator current (A).
    psi_s_dq : ndarray
        Stator flux linkage (Vs).
    theta_m : ndarray
        Electrical rotor angle (rad), see `get_pulse_test_data`.
    test : ndarray
        Index of the test.
    R_s : float
        Equivalent resistance (Ω) used in computing the flux linkage.
    theta_m_end : float
        Electrical rotor angle (rad) at the end of the time series.

    """

    t: np.ndarray
    i_s_dq: np.ndarray
    psi_s_dq: np.ndarray
    theta_m: np.ndarray
    test: np.ndarray
    R_s: float
    theta_m_end: float


def _flux_at_zero_current(i: np.ndarray, psi: np.ndarray) -> float:
    """Flux linkage at the zero crossings of the current, the mean if no crossings."""
    k = np.flatnonzero(i[:-1] * i[1:] < 0)
    if k.size == 0:
        return float(np.mean(psi))
    psi_0 = psi[k] - i[k] * (psi[k + 1] - psi[k]) / (i[k + 1] - i[k])
    # Equal weights for the rising and falling crossings, which differ due to losses
    rising = i[k + 1] > i[k]
    return float(
        np.mean([np.mean(x) for x in (psi_0[rising], psi_0[~rising]) if x.size])
    )


def get_pulse_test_data(
    ts: TimeSeries, psi_f: float = 0.0, n_p: int | None = None, J: float | None = None
) -> PulseTestData:
    """
    Compute the current and flux linkage samples of the pulse tests.

    The flux linkage is the integral of the induced voltage from the beginning of each
    test [#Hin2017]_, where the current is zero and the flux linkage equals the PM-flux
    linkage. The voltage is constant over each sampling period, and the current is
    linear between the samples. Since each test also ends at zero current, the energy
    fed to the machine is dissipated, apart from the kinetic energy of the rotor. The
    resistance is solved from this energy balance. This equivalent resistance also
    covers the other losses, e.g., the core losses and the voltage errors of the
    converter, which the realized voltage does not include. It can be used in the
    control system, whose observer likewise uses the realized voltage.

    The integration offset of the q axis, and of the d axis if `psi_f` is zero, is
    removed such that the flux linkage is zero at the zero crossings of the current,
    since the characteristics of these axes are symmetric about the origin.

    The rotor is assumed to stay at the angle of the tests. If the inertia is given, the
    rotor angle is instead solved from the equation of motion of a free rotor without
    friction, the torque being computed from the current and the flux linkage, and the
    samples are transformed to rotor coordinates. The equation of motion is solved until
    the end of the time series, since after the tests, the current induced by the PMs of
    a rotating rotor produces torque. The rotor angle at the end of the time series can
    initialize the rotor angle estimate of the control system that takes over.

    Parameters
    ----------
    ts : TimeSeries
        Time series of the control system, see `StandstillTestControlSystem`.
    psi_f : float, optional
        PM-flux linkage (Vs), defaults to 0 (no PMs). It induces no voltage at
        standstill, so it has to be known.
    n_p : int, optional
        Number of pole pairs, needed with the inertia.
    J : float, optional
        Total moment of inertia (kgm²). If not given, the rotor is assumed to stay at
        the angle of the tests.

    Returns
    -------
    PulseTestData
        Samples of the complete cycles of the tests.

    """
    if J is not None and n_p is None:
        raise ValueError("n_p is needed with J")
    # Samples of each test, from its beginning to the end of its pause
    tests = [np.flatnonzero(ts.ref.test == n) for n in np.unique(ts.ref.test) if n >= 0]
    if not tests:
        raise ValueError("No tests were run")
    for n, k in enumerate(tests):
        if k[-1] + 1 == ts.ref.test.size:
            raise ValueError(f"Test {n} was not completed")
    T_s, u_s, i_s = ts.ref.T_s, ts.fbk.u_s_zoh, ts.fbk.i_s
    i_mean = 0.5 * (i_s + np.roll(i_s, -1))  # Mean current of each sampling period
    k = np.concatenate(tests)
    R_s = float(
        np.sum(T_s[k] * np.real(u_s[k] * np.conj(i_mean[k])))
        / np.sum(T_s[k] * np.abs(i_mean[k]) ** 2)
    )
    d_psi_s = T_s * (u_s - R_s * i_mean)
    delta, w_m = 0.0, 0.0  # Rotor angle in the coordinates of the tests and its speed
    data = []
    # The last test extends to the end of the time series, until which the rotor moves
    for k in [*tests[:-1], np.arange(tests[-1][0], ts.t.size)]:
        psi_s = psi_f * np.exp(1j * delta) + np.cumsum(d_psi_s[k]) - d_psi_s[k]
        theta = np.full(k.size, delta)
        if J is not None and n_p is not None:
            tau_M = 1.5 * n_p * np.imag(i_s[k] * np.conj(psi_s))
            w = w_m + cumulative_trapezoid(n_p * tau_M / J, ts.t[k], initial=0)
            theta = delta + cumulative_trapezoid(w, ts.t[k], initial=0)
            # At the end of the last sampling period, over which the speed is held
            delta, w_m = theta[-1] + T_s[k[-1]] * w[-1], w[-1]
        c = ts.ref.cycles[k]
        i_s_dq = (np.exp(-1j * theta) * i_s[k])[c]
        psi_s_dq = (np.exp(-1j * theta) * psi_s)[c]
        if psi_f == 0:
            psi_s_dq = psi_s_dq - _flux_at_zero_current(i_s_dq.real, psi_s_dq.real)
        psi_s_dq = psi_s_dq - 1j * _flux_at_zero_current(i_s_dq.imag, psi_s_dq.imag)
        theta_m = ts.fbk.theta_c[k][c] + theta[c]
        data.append((ts.t[k][c], i_s_dq, psi_s_dq, theta_m, ts.ref.test[k][c]))
    t, i_s_dq, psi_s_dq, theta_m, test = map(np.concatenate, zip(*data, strict=True))
    return PulseTestData(
        t=t,
        i_s_dq=i_s_dq,
        psi_s_dq=psi_s_dq,
        theta_m=theta_m,
        test=test,
        R_s=R_s,
        theta_m_end=float(ts.fbk.theta_c[-1] + delta),
    )


def _wrap(theta: float, period: float) -> float:
    """Wrap the angle into the range [-period/2, period/2)."""
    return float((theta + period / 2) % period - period / 2)


def estimate_d_axis(data: PulseTestData, pm: bool = False) -> float:
    """
    Estimate the direction of the d axis from the saliency.

    The tests excite two perpendicular axes, e.g., ``PulseTest(u_d=...)`` and
    ``PulseTest(u_q=...)``, with currents small enough that the characteristics are
    linear and that the torque leaves the rotor practically still, e.g., with current
    limits of a few percent of the base current for a rotor of low inertia. The inverse
    ``G`` of the incremental inductance matrix in the coordinates of the tests is fitted
    to the samples by means of linear least squares, ``i_s = G psi_s``. The direction of
    the minimum incremental inductance, i.e., the eigenvector of the larger eigenvalue
    of ``G``, is at the angle ``atan2(G[0, 1] + G[1, 0], G[0, 0] - G[1, 1])/2``
    [#Oga1998]_. The d axis is the direction of the maximum inductance in a SyRM and the
    direction of the minimum inductance in a machine with PMs along the d axis. The
    saliency determines the direction modulo π, which suffices for a SyRM. For a machine
    with PMs, see `resolve_pm_polarity`.

    Parameters
    ----------
    data : PulseTestData
        Samples of the tests, see `get_pulse_test_data`.
    pm : bool, optional
        The machine has PMs along the d axis, defaults to False.

    Returns
    -------
    float
        Angle (rad) of the d axis in the coordinates of the tests, in the range
        [-π/2, π/2).

    References
    ----------
    .. [#Oga1998] Ogasawara, Akagi, "An approach to real-time position estimation at
       zero and low speed for a PM motor based on saliency," IEEE Trans. Ind. Appl.,
       1998, https://doi.org/10.1109/28.658742

    """
    psi_s = np.column_stack([np.real(data.psi_s_dq), np.imag(data.psi_s_dq)])
    i_s = np.column_stack([np.real(data.i_s_dq), np.imag(data.i_s_dq)])
    G = np.linalg.lstsq(psi_s, i_s)[0].T
    theta = 0.5 * np.arctan2(G[0, 1] + G[1, 0], G[0, 0] - G[1, 1])
    return _wrap(theta if pm else theta + np.pi / 2, np.pi)


def resolve_pm_polarity(
    theta_1: float, theta_2: float, min_rotation: float = np.pi / 180
) -> float:
    """
    Resolve the direction of the PMs from the rotation of a free rotor.

    Between the two estimates of `estimate_d_axis`, the current is fed along the axis
    at ``theta_1 + pi/2`` as a positive and an equally long negative step, e.g., by
    means of `SingleAxisTestController`. The current is perpendicular to the estimated
    d axis, so the reluctance torque is zero at the start. If the d axis at `theta_1`
    points to the PMs, the PM torque turns the rotor in the positive direction,
    otherwise in the negative direction. The rotation should be small compared with
    π/2, e.g., a few degrees, but larger than the errors of the estimates.

    Parameters
    ----------
    theta_1 : float
        Angle (rad) of the d axis modulo π before the rotation.
    theta_2 : float
        Angle (rad) of the d axis modulo π after the rotation.
    min_rotation : float, optional
        Smallest magnitude of the rotation (rad) that resolves the direction, defaults
        to π/180.

    Returns
    -------
    float
        Angle (rad) of the d axis pointing to the PMs after the rotation, in the range
        [-π, π).

    """
    rotation = _wrap(theta_2 - theta_1, np.pi)
    if not abs(rotation) >= min_rotation:
        raise ValueError("The rotor did not rotate enough to resolve the direction")
    return _wrap(theta_2 if rotation > 0 else theta_2 + np.pi, 2 * np.pi)


def _fit(
    i_s_dq: np.ndarray, psi_s_dq: np.ndarray, exponents: Sequence[float]
) -> tuple[np.ndarray, float]:
    """Coefficients and the sum of the squared residuals for the given exponents."""
    S, T, U, V = exponents
    psi_d, psi_q = np.real(psi_s_dq), np.imag(psi_s_dq)
    abs_d, abs_q = np.abs(psi_d), np.abs(psi_q)
    zeros = np.zeros_like(psi_d)
    X_d = [
        psi_d,
        abs_d**S * psi_d,
        zeros,
        zeros,
        abs_d**U * abs_q ** (V + 2) * psi_d / (V + 2),
    ]
    X_q = [
        zeros,
        zeros,
        psi_q,
        abs_q**T * psi_q,
        abs_d ** (U + 2) * abs_q**V * psi_q / (U + 2),
    ]
    X = np.vstack([np.column_stack(X_d), np.column_stack(X_q)])
    a, residual = nnls(X, np.concatenate([np.real(i_s_dq), np.imag(i_s_dq)]))
    return a, residual**2


def fit_saturation_model(
    i_s_dq: np.ndarray,
    psi_s_dq: np.ndarray,
    S: Sequence[float] = (4, 5, 6, 7, 8),
    T: Sequence[float] = (1,),
    U: Sequence[float] = (1,),
    V: Sequence[float] = (0,),
) -> SaturationModelSyRM:
    """
    Fit the saturation model of SyRMs to current and flux linkage samples.

    The coefficients of `SaturationModelSyRM` are solved from all the samples by means
    of linear least squares for each candidate set of the exponents, and the set giving
    the smallest sum of the squared residuals is selected [#Hin2017]_. The coefficients
    are constrained to be nonnegative, so that the self-axis characteristics are
    monotonic.

    Parameters
    ----------
    i_s_dq : ndarray
        Stator current samples (A).
    psi_s_dq : ndarray
        Stator flux linkage samples (Vs).
    S : Sequence[float], optional
        Positive candidates for the exponent of the d-axis self-saturation, defaults to
        the integers from 4 to 8. The defaults suit SyRMs, whose d axis is the
        high-inductance axis.
    T : Sequence[float], optional
        Positive candidates for the exponent of the q-axis self-saturation, defaults to
        1.
    U : Sequence[float], optional
        Candidates for the first exponent of the cross-saturation, defaults to 1.
    V : Sequence[float], optional
        Candidates for the second exponent of the cross-saturation, defaults to 0.

    Returns
    -------
    SaturationModelSyRM
        Fitted model.

    """
    if min(*S, *T) <= 0:
        raise ValueError("The exponents S and T must be positive")
    i_s_dq, psi_s_dq = np.ravel(i_s_dq), np.ravel(psi_s_dq)
    fits = ((*_fit(i_s_dq, psi_s_dq, e), e) for e in product(S, T, U, V))
    a, _, e = min(fits, key=lambda fit: fit[1])
    coefs = dict(
        zip(("a_d0", "a_dd", "a_q0", "a_qq", "a_dq"), map(float, a), strict=True)
    )
    return SaturationModelSyRM(**coefs, **dict(zip("STUV", e, strict=True)))


def fit_pmsyrm_saturation_model(
    i_s_dq: np.ndarray, psi_s_dq: np.ndarray
) -> SaturationModelPMSyRM:
    """
    Fit the saturation model of PM-SyRMs to current and flux linkage samples.

    All the parameters of `SaturationModelPMSyRM`, including the exponents, are fitted
    to the samples by means of nonlinear least squares. The current errors are weighted
    by ``1/(abs(i_s_dq) + 0.1*i_max)``, where `i_max` is the largest current magnitude
    of the samples. The weighting emphasizes the samples at low currents, since
    sensorless control at light load is sensitive to the errors of the model at low
    currents.

    The parameters are constrained to be nonnegative. Furthermore, the exponents are at
    most 10, and `psi_n` is at most 1.5 times the maximum magnitude of the flux linkage
    samples. These upper bounds keep the fit away from steep bridge saturation far
    outside the range of the samples. The flux linkage samples include the PM-flux
    linkage (see `get_pulse_test_data`), and the current of the fitted model is
    approximately zero at it.

    Parameters
    ----------
    i_s_dq : ndarray
        Stator current samples (A).
    psi_s_dq : ndarray
        Stator flux linkage samples (Vs).

    Returns
    -------
    SaturationModelPMSyRM
        Fitted model.

    """
    if np.shape(i_s_dq) != np.shape(psi_s_dq):
        raise ValueError("The current and flux linkage samples must match")
    i_s_dq, psi_s_dq = np.ravel(i_s_dq), np.ravel(psi_s_dq)
    i_m, psi_m = float(np.max(np.abs(i_s_dq))), float(np.max(np.abs(psi_s_dq)))
    if not (i_m > 0 and psi_m > 0):
        raise ValueError("The samples must include nonzero currents and flux linkages")
    # The model is fitted to the samples normalized by their maximum magnitudes, so
    # that the initial guess suits machines of any size
    i, psi = i_s_dq / i_m, psi_s_dq / psi_m
    w = 1 / (np.abs(i) + 0.1)
    x_0 = {"a_d0": 1, "a_dd": 1, "a_q0": 1, "a_qq": 1, "a_dq": 1, "S": 2, "T": 2}
    x_0 |= {"U": 1, "V": 1, "psi_n": 1, "a_b": 1, "a_bp": 1, "W": 2, "k_q": 0.5}
    x_max = {name: 10 if name in "STUVW" else np.inf for name in x_0} | {"psi_n": 1.5}

    def model(x: np.ndarray) -> SaturationModelPMSyRM:
        return SaturationModelPMSyRM(**dict(zip(x_0, map(float, x), strict=True)))

    def residuals(x: np.ndarray) -> np.ndarray:
        e = w * (model(x)(psi) - i)
        return np.concatenate([np.real(e), np.imag(e)])

    bounds = (0, list(x_max.values()))
    sol = least_squares(
        residuals,
        list(x_0.values()),
        bounds=bounds,
        x_scale="jac",
        ftol=1e-10,
        xtol=1e-10,
        gtol=1e-10,
    )
    if not sol.success:
        raise RuntimeError(f"The fit did not converge: {sol.message}")
    fit = model(sol.x)

    def k(n: float) -> float:
        """Scaling of the coefficient of a current term of the flux power n + 1."""
        return i_m / psi_m ** (n + 1)

    return replace(
        fit,
        a_d0=fit.a_d0 * k(0),
        a_dd=fit.a_dd * k(fit.S),
        a_q0=fit.a_q0 * k(0),
        a_qq=fit.a_qq * k(fit.T),
        a_dq=fit.a_dq * k(fit.U + fit.V + 2),
        psi_n=fit.psi_n * psi_m,
        a_b=fit.a_b * k(fit.W),
        a_bp=fit.a_bp / psi_m**fit.W,
    )
