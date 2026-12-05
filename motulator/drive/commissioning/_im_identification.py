"""Standstill identification of the model of induction machines."""

from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np
from scipy.optimize import least_squares, nnls

from motulator.common.control._base import TimeSeries
from motulator.drive.utils._im_saturation import StatorInductance
from motulator.drive.utils._parameters import CageImpedance


# %%
@dataclass
class FluxIntegrationData:
    """
    Results of the flux-integration tests, one for each current magnitude.

    Parameters
    ----------
    i_s : ndarray
        DC current (A) in the positive direction.
    psi_s : ndarray
        Flux linkage (Vs) at the DC current.
    u_s : ndarray
        DC voltage (V) at the DC current.

    """

    i_s: np.ndarray
    psi_s: np.ndarray
    u_s: np.ndarray


@dataclass
class ImpedanceData:
    """
    Results of the sinusoidal steps.

    Parameters
    ----------
    f : ndarray
        Frequency (Hz).
    i_s : ndarray
        DC-bias current (A).
    i_1 : ndarray
        Amplitude (A) of the sinusoidal current.
    Z_s : ndarray
        Stator impedance (Ω), the voltage phasor divided by the current phasor.

    """

    f: np.ndarray
    i_s: np.ndarray
    i_1: np.ndarray
    Z_s: np.ndarray


@dataclass
class LeakageData:
    """
    Leakage inductances of the sinusoidal steps.

    Parameters
    ----------
    i_r : ndarray
        Amplitude (A) of the sinusoidal rotor current.
    L_ell : ndarray
        Leakage inductance (H).

    """

    i_r: np.ndarray
    L_ell: np.ndarray


def _steps(ts: TimeSeries) -> list[np.ndarray]:
    """Samples of each completed step."""
    steps = [np.flatnonzero(ts.ref.step == n) for n in np.unique(ts.ref.step) if n >= 0]
    for n, k in enumerate(steps):
        if k[-1] + 1 == ts.ref.step.size:
            raise ValueError(f"Step {n} was not completed")
    return steps


def get_flux_integration_data(ts: TimeSeries) -> FluxIntegrationData:
    """
    Compute the results of the flux-integration tests.

    A flux-integration test [#Mol2021]_ is a current step from zero, i.e., from the
    beginning of the tests or from a zero-current step, to a nonzero DC current that is
    not followed by a sinusoidal step, for which it would set the DC bias. Its duration
    is ``2*tau``, where the integration time `tau` is long enough for the flux linkage
    to settle. The integral gives the change of the flux linkage, so the flux linkage
    must be zero at the start of a test. A zero-current step before a test must thus be
    long enough for the flux linkage to decay, e.g., ``2*tau``. The first step is also
    evaluated as a test, so the tests must begin with such a step unless the flux
    linkage is zero at the beginning of the tests.

    The DC voltage and the DC current are the means over the second half of the step,
    where the voltage consists of the voltage drop caused by the resistance and the
    converter. The flux linkage at the DC current is the integral of the voltage minus
    the voltage drop over the first half, the voltage drop being proportional to the
    current, with the ratio of the DC voltage to the DC current. If the current reached
    the DC current immediately, the flux linkage would equal the integral of the voltage
    over the first half minus that over the second half, which is the robust
    flux-integration test [#Ert2019]_. The voltage of each sampling period is paired
    with the mean of the currents at its ends. The DC current of each test must be
    within 10% of its reference.

    For each current magnitude, the results are averaged over the tests of each
    direction and then over the directions, the signs of the negative results being
    reversed. Since an offset of the current measurement changes the results of both
    directions equally, tests in both directions mitigate its effect.

    Parameters
    ----------
    ts : TimeSeries
        Time series of the control system, see `StandstillTestControlSystem`.

    Returns
    -------
    FluxIntegrationData
        DC currents, flux linkages, and DC voltages in the order of the current
        magnitudes.

    References
    ----------
    .. [#Ert2019] Erturk, Akin, "A robust method for induction motor magnetizing curve
       identification at standstill," IEEE Access, 2019,
       https://doi.org/10.1109/ACCESS.2019.2912769

    """
    i_ref, f = np.real(ts.ref.i_s), ts.ref.f
    u_s, i_s = np.real(ts.fbk.u_s_zoh), np.real(ts.fbk.i_s)
    i_mean = 0.5 * (i_s + np.roll(i_s, -1))  # Mean current of each sampling period
    # Results of the positive and the negative tests for each current magnitude
    results: dict[float, tuple[list, list]] = {}
    steps = _steps(ts)
    for n, k in enumerate(steps):
        # The previous step, or the beginning of the tests, is at zero current
        from_zero = n == 0 or not (f[steps[n - 1][0]] or i_ref[steps[n - 1][0]])
        bias = n + 1 < len(steps) and f[steps[n + 1][0]]
        if not from_zero or bias or f[k[0]] or not i_ref[k[0]]:
            continue
        k_1, k_2 = k[: k.size // 2], k[k.size // 2 :]
        u_dc, i_dc = np.mean(u_s[k_2]), np.mean(i_s[k_2])
        if not abs(i_dc - i_ref[k[0]]) <= 0.1 * abs(i_ref[k[0]]):
            raise ValueError(f"The current of step {n} did not reach its reference")
        psi = np.sum(ts.ref.T_s[k_1] * (u_s[k_1] - u_dc / i_dc * i_mean[k_1]))
        sign = np.sign(i_ref[k[0]])
        results.setdefault(abs(i_ref[k[0]]), ([], []))[int(sign < 0)].append(
            (sign * i_dc, sign * psi, sign * u_dc)
        )
    if not results:
        raise ValueError("No flux-integration tests were run")
    data = [
        np.mean([np.mean(tests, axis=0) for tests in directions if tests], axis=0)
        for _, directions in sorted(results.items())
    ]
    return FluxIntegrationData(*np.array(data).T)


def get_impedance_data(ts: TimeSeries) -> ImpedanceData:
    """
    Compute the stator impedances of the sinusoidal steps.

    The voltage and current phasors are computed by means of the discrete Fourier
    transform over the samples marked for it, which span an integer number of periods.
    The voltage of each sampling period is paired with the mean of the currents at its
    ends, so that both represent the same interval. The magnitude of the current phasor
    must exceed three times the RMS value of its error caused by the measurement noise,
    which is estimated from the deviations of the current from the sinusoid.

    Parameters
    ----------
    ts : TimeSeries
        Time series of the control system, see `StandstillTestControlSystem`.

    Returns
    -------
    ImpedanceData
        Frequencies, DC-bias currents, current amplitudes, and stator impedances.

    """
    u_s, i_s = np.real(ts.fbk.u_s_zoh), np.real(ts.fbk.i_s)
    i_mean = 0.5 * (i_s + np.roll(i_s, -1))  # Mean current of each sampling period
    data = []
    for n, k_step in enumerate(_steps(ts)):
        f = ts.ref.f[k_step[0]]
        if not f:
            continue
        k = k_step[ts.ref.dft[k_step]]
        e = np.exp(-2j * np.pi * f * ts.t[k])
        i_dc = np.mean(i_mean[k])
        I_1 = 2 * np.mean((i_mean[k] - i_dc) * e)  # Current phasor
        # White noise of the RMS value sigma causes the error 2*sigma/sqrt(N) in RMS
        di = i_mean[k] - i_dc - np.real(I_1 * np.conj(e))
        if not abs(I_1) > 6 * np.sqrt(np.mean(di**2) / k.size):
            raise ValueError(f"The current of step {n} has no measurable sinusoid")
        data.append((f, i_dc, abs(I_1), 2 * np.mean(u_s[k] * e) / I_1))
    if not data:
        raise ValueError("No sinusoidal steps were run")
    return ImpedanceData(*map(np.array, zip(*data, strict=True)))


# %%
def _count_magnitudes(x: np.ndarray) -> int:
    """
    Count the largest number of magnitudes that differ from zero and from each other
    by more than 1% of the largest magnitude.

    """
    magnitudes = np.sort(np.abs(x))
    tol = 0.01 * magnitudes.max(initial=0)
    count, last = 0, 0.0
    for magnitude in magnitudes:
        if magnitude - last > tol:
            count, last = count + 1, magnitude
    return count


def fit_stator_resistance(i_s: np.ndarray, u_s: np.ndarray) -> float:
    """
    Fit the stator resistance to the DC voltages.

    The DC voltage is modeled as ``R_s*i_s + u_0*sign(i_s)``, where the constant `u_0`
    is the voltage error of the converter. This model holds above the lowest currents.
    The resistance is the slope of the voltage, i.e., the effective stator resistance
    seen by the control system, which includes the incremental resistance of the
    converter [#Mol2021]_. The slope requires currents of at least two magnitudes that
    differ by more than 1% of the largest one.

    Parameters
    ----------
    i_s : ndarray
        DC currents (A).
    u_s : ndarray
        DC voltages (V).

    Returns
    -------
    float
        Stator resistance (Ω).

    """
    if _count_magnitudes(i_s) < 2:
        raise ValueError("Currents of at least two different magnitudes are needed")
    X = np.column_stack([i_s, np.sign(i_s)])
    (R_s, _), *_ = np.linalg.lstsq(X, u_s)
    return float(R_s)


def fit_stator_inductance(
    i_s: np.ndarray, psi_s: np.ndarray, S: Sequence[float] = tuple(range(2, 13))
) -> StatorInductance:
    """
    Fit the saturable stator inductance to the flux linkages.

    The current ``psi_s/L_s(psi_s)`` of `StatorInductance` is linear in the
    coefficients ``1/L_su`` and ``1/(L_su*c**S)`` for a given exponent `S`. The
    coefficients are solved by means of nonnegative least squares for each candidate
    exponent, and the exponent giving the smallest sum of the squared residuals is
    selected. The coefficients require flux linkages of at least two magnitudes that
    differ by more than 1% of the largest one, and the selection of the exponent
    among several candidates requires at least three.

    Parameters
    ----------
    i_s : ndarray
        DC currents (A), i.e., magnetizing currents.
    psi_s : ndarray
        Flux linkages (Vs).
    S : Sequence[float], optional
        Positive candidates for the exponent, defaults to the integers from 2 to 12.

    Returns
    -------
    StatorInductance
        Fitted stator inductance.

    """
    if min(S) <= 0:
        raise ValueError("The exponents must be positive")
    n_min, n_word = (2, "two") if len(set(S)) == 1 else (3, "three")
    if _count_magnitudes(psi_s) < n_min:
        raise ValueError(
            f"Flux linkages of at least {n_word} different magnitudes are needed"
        )

    def fit(S: float) -> tuple[float, np.ndarray, float]:
        X = np.column_stack([psi_s, np.abs(psi_s) ** S * psi_s])
        a, residual = nnls(X, i_s)
        return residual, a, S

    _, (a, b), S_fit = min(map(fit, S), key=lambda x: x[0])
    if not a > 0:
        raise ValueError("The flux linkages do not determine the stator inductance")
    c = (a / b) ** (1 / S_fit) if b > 0 else np.inf
    return StatorInductance(L_su=1 / a, c=float(c), S=S_fit)


def rotor_branch_impedance(
    data: ImpedanceData, R_s: float, L_s: StatorInductance
) -> np.ndarray:
    """
    Compute the impedances of the rotor branch.

    The stator impedance is the stator resistance in series with the incremental stator
    inductance at the DC-bias flux linkage, which is in parallel with the rotor branch
    [#Mol2021]_. The rotor branch consists of the incremental leakage inductance in
    series with the cage impedance.

    Parameters
    ----------
    data : ImpedanceData
        Stator impedances.
    R_s : float
        Stator resistance (Ω), see `fit_stator_resistance`.
    L_s : StatorInductance
        Stator inductance, see `fit_stator_inductance`.

    Returns
    -------
    ndarray
        Impedances (Ω) of the rotor branch.

    """
    Z_m = 2j * np.pi * data.f * L_s.incremental(L_s.flux(data.i_s))
    return Z_m * (data.Z_s - R_s) / (Z_m + R_s - data.Z_s)


def _leakage_inductance(
    f: np.ndarray, Z_0: np.ndarray, cage: CageImpedance
) -> np.ndarray:
    """Leakage inductances (H) from the rotor-branch impedances minus the cage."""
    w = 2 * np.pi * f
    return np.imag(Z_0 - cage.Z(1j * w)) / w


def _ladder(x: np.ndarray) -> CageImpedance:
    """Ladder of the first order from the logarithms of R_0, R_1, and L_0."""
    R_0, R_1, L_0 = np.exp(x)
    return CageImpedance(R=[R_0, R_1], L=[L_0])


def fit_rotor_impedance(
    f: np.ndarray, Z_0: np.ndarray, order: int = 1
) -> tuple[CageImpedance, float]:
    """
    Fit the cage impedance and the leakage inductance to the rotor-branch impedances.

    The cage impedance is a resistance or a ladder circuit of the first order (see
    `CageImpedance`), whose parameters are fitted to the resistive parts of the
    rotor-branch impedances by means of least squares, nonlinear for the ladder. The
    leakage inductance is the mean of the remaining inductive parts [#Mol2021]_.

    Parameters
    ----------
    f : ndarray
        Positive frequencies (Hz), at least three different ones for the ladder.
    Z_0 : ndarray
        Rotor-branch impedances (Ω), see `rotor_branch_impedance`. Their resistive parts
        must be positive for the ladder and positive on average for the resistance.
    order : int, optional
        Order of the ladder, 0 (resistance) or 1, defaults to 1.

    Returns
    -------
    cage : CageImpedance
        Cage impedance.
    L_ell : float
        Leakage inductance (H).

    """
    if order not in (0, 1):
        raise ValueError("The order must be 0 or 1")
    if np.size(f) == 0 or np.any(f <= 0):
        raise ValueError("Positive frequencies are needed")
    if order == 1 and np.unique(f).size < 3:
        raise ValueError("At least three different frequencies are needed")
    w, R = 2 * np.pi * f, np.real(Z_0)
    if order == 0:
        if not np.mean(R) > 0:
            raise ValueError(
                "The mean resistive part of the impedances must be positive"
            )
        fit = CageImpedance(R=[float(np.mean(R))])
    else:
        if not np.min(R) > 0:
            raise ValueError("The resistive parts of the impedances must be positive")
        # The resistance increases from R_0 to R_0 + R_1 around the angular
        # frequency R_1/L_0
        R_0, R_1 = np.min(R), max(np.max(R) - np.min(R), 1e-3 * np.min(R))
        x_0 = np.log([R_0, R_1, R_1 / np.median(w)])
        sol = least_squares(lambda x: np.real(_ladder(x).Z(1j * w)) - R, x_0)
        fit = _ladder(sol.x)
    return fit, float(np.mean(_leakage_inductance(f, Z_0, fit)))


def get_leakage_data(
    data: ImpedanceData, R_s: float, L_s: StatorInductance, cage: CageImpedance
) -> LeakageData:
    """
    Compute the leakage inductances of the sinusoidal steps.

    The leakage inductance of each step is solved from the rotor-branch impedance by
    subtracting the cage impedance and dividing the imaginary part by the angular
    frequency [#Mol2020]_. A step of a small amplitude gives the incremental leakage
    inductance at the DC bias, and a step of a large amplitude the equivalent inductance
    of the fundamental component at the amplitude of the rotor current. The amplitude of
    the rotor current is solved from the amplitude of the stator current by the current
    division between the stator inductance and the rotor branch.

    Parameters
    ----------
    data : ImpedanceData
        Results of the sinusoidal steps.
    R_s : float
        Stator resistance (Ω), see `fit_stator_resistance`.
    L_s : StatorInductance
        Stator inductance, see `fit_stator_inductance`.
    cage : CageImpedance
        Cage impedance, see `fit_rotor_impedance`.

    Returns
    -------
    LeakageData
        Rotor current amplitudes and leakage inductances.

    References
    ----------
    .. [#Mol2020] Mölsä, Saarakkala, Hinkkanen, Arkkio, Routimo, "A dynamic model for
       saturated induction machines with closed rotor slots and deep bars," IEEE Trans.
       Energy Convers., 2020, https://doi.org/10.1109/TEC.2019.2950810

    """
    Z_0 = rotor_branch_impedance(data, R_s, L_s)
    i_r = np.abs((data.Z_s - R_s) / Z_0) * data.i_1
    return LeakageData(i_r, _leakage_inductance(data.f, Z_0, cage))
