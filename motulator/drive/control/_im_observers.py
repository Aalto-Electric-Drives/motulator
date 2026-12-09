"""Observers for induction machine drives."""

from cmath import exp
from collections.abc import Callable
from dataclasses import dataclass
from math import copysign, pi, sqrt

import numpy as np

from motulator.common.control._base import TimeSeries, rotate_coordinates
from motulator.common.utils._utils import get_value, wrap
from motulator.drive.control._common import SpeedObserver, hold_equivalent, matched_pole
from motulator.drive.utils._parameters import (
    BaseInductionMachineControlPars,
    CageImpedance,
)


# %%
@dataclass
class ObserverOutputs:
    """Feedback signals for the control system."""

    u_dc: float = 0.0  # DC-bus voltage
    i_s: complex = 0j  # Stator current
    # Stator voltage averaged over the previous and ongoing sampling periods, set by the
    # control system for the control laws
    u_s: complex = 0j
    u_s_zoh: complex = 0j  # Stator voltage averaged over the ongoing sampling period
    psi_s: complex = 0j  # Stator flux estimate
    psi_r: complex = 0j  # Rotor flux estimate of the Γ model
    tau_M: float = 0.0  # Electromagnetic torque estimate
    tau_L: float = 0.0  # Load torque estimate
    w_c: float = 0.0  # Angular speed of the coordinate system
    w_s: float = 0.0  # Stator angular frequency, w_s = w_m + w_r
    w_r: float = 0.0  # Slip angular frequency estimate
    w_m: float = 0.0  # Electrical angular rotor speed estimate
    w_M: float = 0.0  # Mechanical angular rotor speed estimate
    theta_c: float = 0.0  # Coordinate system angle
    e_o: complex = 0j  # Estimation error of the rotor flux rate of the Γ model
    eps: float = 0.0  # Mechanical rotor speed estimation error signal
    h: float = 0.0  # Weight of the external speed error signal
    R_s: float = 0.0  # Stator resistance estimate


# %%
class _RotorCage:
    """Rotor cage in its Foster form."""

    def __init__(self, cage: CageImpedance) -> None:
        self.R_0 = float(cage.R[0])
        self.L_0 = float(cage.L[0]) if cage.L.size else 0.0
        R, L = cage.foster_form()
        self._branches: list[tuple[float, float]] = list(
            zip(R.tolist(), L.tolist(), strict=True)
        )
        self._psi = [0j] * len(self._branches)

    def voltage(self, i_r: complex) -> complex:
        """Voltage across the cage."""
        return self.R_0 * i_r + sum(
            R * (i_r - psi / L)
            for (R, L), psi in zip(self._branches, self._psi, strict=True)
        )

    def flux(self, psi_r: complex) -> complex:
        """Cage flux, i.e., the rotor flux plus the branch fluxes."""
        return psi_r + sum(self._psi)

    def predict_flux(
        self, T_s: float, w: float, psi_r: complex, i_r: complex
    ) -> complex:
        """Predict the rotor flux and the branch states."""
        Phi, Gamma = hold_equivalent(T_s, w)
        # The DC resistance alone drives the cage flux.
        psi_c = Phi * self.flux(psi_r) - Gamma * self.R_0 * i_r
        for n, (R, L) in enumerate(self._branches):
            p = -R / L - 1j * w
            Phi_f = exp(p * T_s)
            self._psi[n] = Phi_f * self._psi[n] + (Phi_f - 1) / p * R * i_r
        return psi_c - sum(self._psi)


def _slip_frequency(psi_s: complex, psi_r: complex, u_c: complex) -> float:
    """Slip angular frequency from the torque dynamics."""
    # The torque is proportional to Im{psi_s*conj(psi_r)}. At a constant stator flux,
    # the rotor flux rates -u_c and 1j*w_r*psi_r change it equally.
    d = (psi_s * psi_r.conjugate()).real
    return (psi_s * u_c.conjugate()).imag / d if d > 0 else 0.0


def _real_roots(a: float, b: float, c: float) -> list[float]:
    """Real roots of ``a*x**2 + b*x + c``, also for ``a = 0``."""
    d = b**2 - 4 * a * c
    if d < 0:
        return []
    q = -0.5 * (b + copysign(sqrt(d), b))
    return ([c / q] if q else []) + ([q / a] if a else [])


# %%
@dataclass(kw_only=True)
class StatorResistanceAdaptation:
    """
    Stator resistance adaptation of the flux observer.

    The stator resistance estimate is adapted with the component of the estimation
    error along the rotor flux estimate [#Hin2010]_. The adaptation rate fades out near
    no load and toward the stator angular frequency `w_D`, and it is limited to the
    fraction `r` of the stability limit.

    Parameters
    ----------
    k_R : float, optional
        Adaptation rate relative to the slip angular frequency, defaults to 0.25.
    w_D : float, optional
        Stator angular frequency (rad/s) above which the adaptation is off, defaults to
        2*pi*12.5.
    r : float, optional
        Fraction of the stability limit, 0 < r < 1, defaults to 0.2.

    """

    k_R: float = 0.25
    w_D: float = 2 * pi * 12.5
    r: float = 0.2

    def __post_init__(self) -> None:
        if self.k_R < 0:
            raise ValueError("k_R must be nonnegative")
        if self.w_D <= 0:
            raise ValueError("w_D must be positive")
        if not 0 < self.r < 1:
            raise ValueError("r must be in the range (0, 1)")

    def _rate(self, alpha: float, w_m: float, w_s: float, k: complex) -> float:
        """
        Adaptation rate (1/s) at the operating point, where `k` is the observer gain
        acting on the error component along the rotor flux (``2*k_o1`` when sensorless).
        """
        w_r = w_s - w_m
        kappa = self.k_R * max(1 - abs(w_s) / self.w_D, 0.0) * abs(w_r)
        # Coefficients of the characteristic polynomial s**2 + b*s + c of the
        # estimation-error dynamics without the adaptation
        x = k * (alpha - 1j * w_m)
        b, c = x.real, w_s * (x.imag + w_s)
        if kappa == 0 or b <= 0 or c <= 0:
            return 0.0
        # Stable if kappa*w_s*w_r < 0 and A*kappa**2 + B*kappa + C > 0, i.e., up to the
        # nearest root of the quadratic on the side of this sign
        sign = -1.0 if w_s * w_r > 0 else 1.0
        A = alpha**2 + w_m * w_r
        B = alpha * (2 * w_s * w_r - c) - b * A
        C = alpha * b * c
        for root in _real_roots(A, B, C):
            if sign * root > 0:
                kappa = min(kappa, self.r * abs(root))
        return sign * kappa


class FluxObserver:
    """
    Reduced-order flux observer.

    The observer structure is similar to [#Hin2010]_. It is implemented in discrete time
    with hold-equivalent predictions, cf. [#Bot1993]_, [#Hin2018]_. The weight `h`
    selects between the model-based rotor speed error signal (`h = 0`, sensorless) and
    an external one (`h = 1`, e.g., from the speed measurement). In sensorless
    operation, the stator resistance estimate can be adapted.

    Parameters
    ----------
    par : BaseInductionMachineControlPars
        Machine model parameters.
    k_o : Callable[[float, float], complex]
        Observer gain as a function of the electrical angular speed of the rotor and the
        inverse rotor time constant at the operating point.
    R_s_adaptation : StatorResistanceAdaptation | None, optional
        Stator resistance adaptation, defaults to None, i.e., the stator resistance
        estimate is `par.R_s`.
    psi_r_min : float, optional
        Rotor flux magnitude (Vs) below which the stator resistance estimate is held,
        since the error signal of the adaptation is unreliable at a low flux, defaults
        to 0.

    References
    ----------
    .. [#Hin2010] Hinkkanen, Harnefors, Luomi, "Reduced-order flux observers with
       stator-resistance adaptation for speed-sensorless induction motor drives," IEEE
       Trans. Power Electron., 2010, https://doi.org/10.1109/TPEL.2009.2039650

    .. [#Bot1993] Bottura, Silvino, de Resende, "A flux observer for induction machines
       based on a time-variant discrete model," IEEE Trans. Ind. Appl., 1993,
       https://doi.org/10.1109/28.216543

    .. [#Hin2018] Hinkkanen, Saarakkala, Awan, Mölsä, Tuovinen, "Observers for
       sensorless synchronous motor drives: Framework for design and analysis," IEEE
       Trans. Ind. Appl., 2018, https://doi.org/10.1109/TIA.2018.2858753

    """

    def __init__(
        self,
        par: BaseInductionMachineControlPars,
        k_o: Callable[[float, float], complex],
        R_s_adaptation: StatorResistanceAdaptation | None = None,
        psi_r_min: float = 0.0,
    ) -> None:
        self.par = par.gamma_pars()
        self.k_o = k_o
        self.R_s_adaptation = R_s_adaptation
        self.psi_r_min = psi_r_min
        self._cage = _RotorCage(self.par.cage)
        self.psi_s: complex = 0j
        self.theta_c: float = 0.0
        self.R_s: float = par.R_s
        self._T_s: float = 0.0  # Previous sampling period
        self._psi_r_pred: complex = 0j  # Rotor flux predicted by the current model
        self._u_s_known: bool = True  # Voltage known over the previous sampling period
        # Corrected rotor current and rate of change of the stator resistance estimate,
        # for `update`
        self._i_r: complex = 0j
        self._d_R_s: float = 0.0

    def compute_output(
        self,
        u_s_ab: complex | None,
        i_s_ab: complex,
        w_M: float,
        eps_ext: float = 0.0,
        h: float = 0.0,
    ) -> ObserverOutputs:
        """
        Compute the feedback signals for the control system.

        Parameters
        ----------
        u_s_ab : complex | None
            Stator voltage (V) in stator coordinates, averaged over the ongoing sampling
            period, i.e., from this sampling instant to the next one. If None (unknown
            voltage, e.g., with blocked gates), the flux estimate follows the current
            model alone, also at the next sampling instant.
        i_s_ab : complex
            Stator current (A) in stator coordinates.
        w_M : float
            Rotor speed (mechanical rad/s), typically from the speed observer.
        eps_ext : float, optional
            External rotor speed error signal (mechanical rad/s), defaults to 0.
        h : float, optional
            Weight of `eps_ext` in the range [0, 1], defaults to 0, i.e., the
            model-based error signal is used exclusively.

        Returns
        -------
        out : ObserverOutputs
            Estimated feedback signals for the control system.

        """
        par = self.par

        rotation = exp(-1j * self.theta_c)
        out = ObserverOutputs(
            i_s=rotation * i_s_ab,
            theta_c=self.theta_c,
            w_M=w_M,
            w_m=par.n_p * w_M,
            R_s=self.R_s,
            h=h,
        )

        # Rotor flux predicted by the voltage model. The current model is used alone
        # during and immediately after an unknown voltage.
        psi_r = self._psi_r_pred
        if (u_s_ab is not None and self._u_s_known) or self._T_s == 0:
            psi_r = par.psi_r(out.i_s, self.psi_s)
        self._u_s_known = u_s_ab is not None

        # Difference between the rotor flux predictions of the current model and the
        # voltage model over the previous sampling period
        d_psi_r = self._psi_r_pred - psi_r
        # Rotor inductance, including the DC inductance of the cage, and the inverse
        # rotor time constant R_R/L_M of the inverse-Γ parameters at the operating point
        L_s = get_value(par.L_s, abs(self.psi_s))
        L_r = L_s + par.L_ell + self._cage.L_0
        alpha = self._cage.R_0 / L_r
        k_o1 = self.k_o(out.w_m, alpha)
        if self._T_s > 0:
            out.e_o = d_psi_r / self._T_s
            # The conjugate-error gain fades out with the model-based error signal.
            proj = psi_r / psi_r.conjugate() if abs(psi_r) > 0.0 else 0.0
            k_o2 = (1 - h) * k_o1 * proj
            # Correct the estimates toward the current model, which leaves the
            # uncorrected part of the difference
            d_psi_r -= k_o1 * d_psi_r + k_o2 * d_psi_r.conjugate()
        out.psi_r = self._psi_r_pred - d_psi_r
        # A rotor flux at the rounding-error level of the flux of the leakage inductance
        # is zero, e.g., when the magnetization starts at standstill.
        if abs(out.psi_r) <= 1e-8 * abs(par.L_ell * out.i_s):
            out.psi_r = 0j
        out.psi_s = par.psi_s(out.i_s, out.psi_r)
        self._i_r = (out.psi_r - out.psi_s) / par.L_ell

        # The cage flux changes at the rate -(R_0*i_r + 1j*w_r*psi_c) in these
        # coordinates. It gives the slip angular frequency without the transients of
        # the branches.
        out.w_r = _slip_frequency(
            out.psi_s, self._cage.flux(out.psi_r), self._cage.R_0 * self._i_r
        )
        out.w_c = out.w_s = out.w_m + out.w_r

        if u_s_ab is not None:
            out.u_s_zoh = rotation * u_s_ab
        else:
            # Voltage at which the stator flux follows the current model at a constant
            # stator current, for the control laws (the flux estimate follows the
            # current model while the voltage is unknown). From psi_s = gamma*(psi_r +
            # L_ell*i_s) with gamma frozen at the present stator flux magnitude, it is
            # exact for a constant L_s and approximate under saturation.
            d_psi_r = -self._cage.voltage(self._i_r) - 1j * out.w_r * out.psi_r
            gamma = 1 / (1 + par.L_ell / get_value(par.L_s, abs(out.psi_s)))
            out.u_s_zoh = out.R_s * out.i_s + 1j * out.w_c * out.psi_s + gamma * d_psi_r

        out.tau_M = 1.5 * par.n_p * (out.i_s * out.psi_s.conjugate()).imag
        # The error signals are taken along the same rotor flux as the gain k_o2.
        e_r = out.e_o / psi_r if abs(psi_r) > 0 else 0j
        eps_o = -e_r.imag / par.n_p
        out.eps = h * eps_ext + (1 - h) * eps_o
        self._d_R_s = 0.0
        if self.R_s_adaptation is not None and abs(out.psi_r) >= self.psi_r_min:
            kappa = (1 - h) * self.R_s_adaptation._rate(
                alpha, out.w_m, out.w_s, 2 * k_o1
            )
            # Magnetizing inductance of the inverse-Γ parameters at the operating point
            L_M = L_s**2 / L_r
            self._d_R_s = kappa * L_M * e_r.real

        return out

    def update(self, T_s: float, out: ObserverOutputs) -> None:
        """Update the state estimates."""
        self.R_s += self._T_s * self._d_R_s
        # Predict both fluxes to the next sampling instant.
        Phi, Gamma = hold_equivalent(T_s, out.w_c)
        self.psi_s = Phi * (out.psi_s + T_s * out.u_s_zoh) - Gamma * self.R_s * out.i_s
        self._psi_r_pred = self._cage.predict_flux(
            T_s, out.w_c - out.w_m, out.psi_r, self._i_r
        )
        self.theta_c = wrap(self.theta_c + T_s * out.w_c)
        self._T_s = T_s


# %%
class SpeedFluxObserver:
    """
    Flux observer with speed estimation.

    The rotor speed error signal is defined in :class:`FluxObserver`.

    Parameters
    ----------
    par : BaseInductionMachineControlPars
        Machine model parameters.
    alpha_o : float
        Speed estimation pole (rad/s).
    T_s : float
        Sampling period (s).
    k_o : Callable[[float, float], complex]
        Observer gain, see :class:`FluxObserver`.
    J : float | None, optional
        Inertia of the mechanical system (kgm²). Defaults to None, which means the
        mechanical system model is not used.
    R_s_adaptation : StatorResistanceAdaptation | None, optional
        Stator resistance adaptation, see :class:`FluxObserver`.
    psi_r_min : float, optional
        Rotor flux magnitude (Vs) below which the stator resistance estimate is held,
        see :class:`FluxObserver`.

    """

    def __init__(
        self,
        par: BaseInductionMachineControlPars,
        alpha_o: float,
        T_s: float,
        k_o: Callable[[float, float], complex],
        J: float | None = None,
        R_s_adaptation: StatorResistanceAdaptation | None = None,
        psi_r_min: float = 0.0,
    ) -> None:
        # Configure observer gains for critically damped dynamics
        alpha_o = matched_pole(alpha_o, T_s)
        if J is None:
            k_w = alpha_o
            k_tau = 0.0
        else:
            k_w = 2 * alpha_o
            k_tau = J * alpha_o**2
        self.speed_observer = SpeedObserver(k_w, k_tau, J)
        self.flux_observer = FluxObserver(par, k_o, R_s_adaptation, psi_r_min)

    @property
    def w_M(self) -> float:
        """Mechanical angular rotor speed estimate (rad/s), also an initial value."""
        return self.speed_observer.w_M

    @w_M.setter
    def w_M(self, value: float) -> None:
        self.speed_observer.w_M = value

    def compute_output(
        self,
        u_s_ab: complex | None,
        i_s_ab: complex,
        eps_ext: float = 0.0,
        h: float = 0.0,
    ) -> ObserverOutputs:
        """
        Compute feedback signals with speed estimation.

        Parameters
        ----------
        u_s_ab : complex | None
            Stator voltage (V) in stator coordinates, or None if unknown, see
            :class:`FluxObserver`.
        i_s_ab : complex
            Stator current (A) in stator coordinates.
        eps_ext : float, optional
            External rotor speed error signal (mechanical rad/s), defaults to 0.
        h : float, optional
            Weight of `eps_ext` in the range [0, 1], defaults to 0, i.e., the
            model-based error signal is used exclusively.

        Returns
        -------
        out : ObserverOutputs
            Estimated feedback signals for the control system.

        """
        w_M, tau_L = self.speed_observer.compute_output()
        out = self.flux_observer.compute_output(u_s_ab, i_s_ab, w_M, eps_ext, h)
        out.tau_L = tau_L
        return out

    def update(self, T_s: float, out: ObserverOutputs) -> None:
        """Update state observers."""
        self.speed_observer.update(T_s, out.eps, out.tau_M)
        self.flux_observer.update(T_s, out)


def compute_feedback(
    observer: SpeedFluxObserver,
    sensorless: bool,
    u_s_ab: complex | None,
    i_s_ab: complex,
    w_M_meas: float | None,
) -> ObserverOutputs:
    """
    Compute the feedback signals in sensorless or sensored mode.

    In sensored mode, the measured rotor speed gives the external speed error signal,
    which is used exclusively (`h = 1`).

    """
    if sensorless:
        return observer.compute_output(u_s_ab, i_s_ab)
    if w_M_meas is None:
        raise ValueError("Rotor speed must be provided in sensored mode")
    return observer.compute_output(u_s_ab, i_s_ab, w_M_meas - observer.w_M, 1.0)


def to_rotor_flux_coordinates(ts: TimeSeries) -> None:
    """Transform the controller time series to estimated rotor flux coordinates."""
    rotate_coordinates(ts, np.angle(ts.fbk.psi_r))


# %%
# The default gains are module-level functions, so that the observers can be pickled
# (e.g., for parallel simulations)
def sensorless_k_o(w_m: float, alpha: float) -> complex:
    return (0.5 * alpha + 0.2 * abs(w_m)) / (alpha - 1j * w_m)


def _sensored_k_o(w_m: float, alpha: float) -> complex:
    return 1.0 + 0.2 * abs(w_m) / (alpha - 1j * w_m)


def create_speed_flux_observer(
    par: BaseInductionMachineControlPars,
    alpha_o: float | None,
    T_s: float,
    k_o: Callable[[float, float], complex] | None,
    sensorless: bool,
    J: float | None,
    R_s_adaptation: StatorResistanceAdaptation | None,
    psi_s_nom: float,
) -> SpeedFluxObserver:
    """Create the observer, with the defaults of the controller configurations."""
    if alpha_o is None:
        alpha_o = 2 * pi * 60 if sensorless else 2 * pi * 400
        # With J, the double pole at alpha_o/2 keeps the speed gain about the same
        alpha_o = alpha_o if J is None else 0.5 * alpha_o
    if k_o is None:
        k_o = sensorless_k_o if sensorless else _sensored_k_o
    # The stator resistance adaptation is held below half of the rotor flux at no load
    # at the nominal stator flux (a tuning choice). In the Γ model, the rotor flux at no
    # load equals the stator flux.
    psi_r_min = 0.5 * psi_s_nom if R_s_adaptation is not None else 0.0
    return SpeedFluxObserver(par, alpha_o, T_s, k_o, J, R_s_adaptation, psi_r_min)
