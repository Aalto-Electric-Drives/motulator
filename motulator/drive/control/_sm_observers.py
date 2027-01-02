"""Observers for synchronous machine drives."""

from cmath import exp, phase
from collections.abc import Callable
from dataclasses import dataclass
from functools import partial
from math import nan, pi, sqrt

import numpy as np

from motulator.common.control._base import hold_equivalent
from motulator.common.utils._utils import wrap
from motulator.drive.control._base import Measurements
from motulator.drive.control._common import SpeedObserver, matched_pole
from motulator.drive.utils._parameters import (
    BaseSynchronousMachineControlPars,
    aux_flux,
)


@dataclass(kw_only=True)
class ObserverOutputs:
    """Feedback signals for the control system in estimated rotor coordinates."""

    i_s: complex  # Stator current
    u_s_zoh: complex  # Stator voltage averaged over the ongoing sampling period
    psi_s: complex  # Stator flux linkage estimate
    tau_M: float  # Electromagnetic torque estimate
    w_c: float  # Angular speed of the coordinate system
    w_m: float  # Electrical angular rotor speed estimate
    w_M: float  # Mechanical angular rotor speed estimate
    theta_c: float  # Coordinate system angle
    theta_m: float  # Electrical rotor angle estimate
    u_dc: float  # DC-bus voltage
    psi_f: float = nan  # PM-flux linkage estimate
    tau_L: float = 0.0  # Load torque estimate
    e_o: complex = 0j  # Flux estimation error signal
    eps: float = 0.0  # Mechanical position estimation error signal
    eps_f: float = 0.0  # PM-flux error signal
    psi_a: complex = 0j  # Auxiliary flux linkage
    h: float = 0.0  # Weight of the external position error signal
    caught: bool = False  # Estimates initialized by a flying start
    u_sd_inj: float = 0.0  # Injected d-axis voltage, added to the voltage reference
    # Realized stator voltage for the control laws (set by the control system)
    u_s: complex = complex(nan, nan)


# %%
class FluxObserver:
    """
    Observer for synchronous machines in estimated rotor coordinates.

    This observer estimates the stator flux linkage, the rotor angle, and optionally the
    PM-flux linkage [#Hin2018]_, [#Tuo2018]_. The observer gain decouples the electrical
    and mechanical dynamics. The rotor angle estimate is driven by the model-based
    position error signal, by an external one (e.g., from the measured rotor angle), or
    by their weighted sum, see `compute_output`. The magnetic saturation is taken into
    account by the flux map of the model.

    Parameters
    ----------
    par : BaseSynchronousMachineControlPars
        Machine model parameters.
    k_theta : float
        Rotor angle estimation gain (rad/s).
    k_o : Callable[[float], float]
        Observer gain (1/s) as a function of the electrical rotor angular speed (rad/s).
    k_f : Callable[[float], float]
        PM-flux estimation gain (V) as a function of the electrical rotor angular speed.
    c_q : float, optional
        Scaling factor of the q-axis flux linkage of the model in the internally
        computed position error signal, in the range 0 < c_q <= 1, defaults to 1. A
        value slightly below 1 gives a margin against an overestimated q-axis
        inductance.

    References
    ----------
    .. [#Hin2018] Hinkkanen, Saarakkala, Awan, Mölsä, Tuovinen, "Observers for
       sensorless synchronous motor drives: Framework for design and analysis," IEEE
       Trans. Ind. Appl., 2018, https://doi.org/10.1109/TIA.2018.2858753

    .. [#Tuo2018] Tuovinen, Awan, Kukkola, Saarakkala, Hinkkanen, "Permanent-magnet flux
       adaptation for sensorless synchronous motor drives," Proc. IEEE SLED, 2018,
       https://doi.org/10.1109/SLED.2018.8485899

    """

    def __init__(
        self,
        par: BaseSynchronousMachineControlPars,
        k_theta: float,
        k_o: Callable[[float], float],
        k_f: Callable[[float], float],
        c_q: float = 1.0,
    ) -> None:
        if not 0 < c_q <= 1:
            raise ValueError("c_q must be in the range 0 < c_q <= 1")
        self.par = par
        self.k_theta = k_theta
        self.k_o = k_o
        self.k_f = k_f
        self.c_q = c_q
        # States, the flux estimate starting from the flux map at zero current
        self.theta_m: float = 0.0
        self.psi_s: complex = complex(par.psi_s_dq(0j))
        self.psi_f: float = par.psi_f
        # Other memory variables
        self._T_s: float = 0.0  # Length of the previous sampling period

    def psi_s_dq(self, i_s: complex) -> complex:
        """Flux map of the model, shifted by the PM-flux estimate."""
        return complex(self.par.psi_s_dq(i_s)) + (self.psi_f - self.par.psi_f)

    def initialize(self, theta_m: float, i_s_ab: complex) -> None:
        """
        Initialize the rotor angle estimate and the flux estimate.

        Parameters
        ----------
        theta_m : float
            Electrical rotor angle (rad).
        i_s_ab : complex
            Stator current (A) in stator coordinates, which gives the flux estimate
            through the flux map.

        """
        self.theta_m = theta_m
        self.psi_s = self.psi_s_dq(exp(-1j * theta_m) * i_s_ab)

    def compute_output(
        self,
        u_s_ab: complex | None,
        meas: Measurements,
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
            model alone, and the internally computed error signals are zero.
        meas : Measurements
            Measured signals, of which `i_s_ab` and `u_dc` are used.
        w_M : float
            Mechanical rotor speed (rad/s), typically from the speed observer.
        eps_ext : float, optional
            External mechanical position error signal (rad), defaults to 0.
        h : float, optional
            Weight of `eps_ext` in the range [0, 1], defaults to 0, i.e., the
            model-based error signal is used exclusively.

        Returns
        -------
        out : ObserverOutputs
            Estimated feedback signals for the control system.

        """
        par = self.par
        w_m = par.n_p * w_M

        # Current vector in (estimated) rotor coordinates
        i_s = exp(-1j * self.theta_m) * meas.i_s_ab

        # Flux estimation error, zero if the voltage is unknown
        psi_s_dq = self.psi_s_dq(i_s)
        psi_s = psi_s_dq if u_s_ab is None else self.psi_s
        e_o = psi_s_dq - psi_s

        # Auxiliary flux
        psi_a = aux_flux(i_s, psi_s_dq, par.incr_ind_mat(i_s))

        # Error signals of the angle and PM-flux estimation, weighted by 1 - h
        eps, eps_f = h * eps_ext, 0.0
        if u_s_ab is not None and psi_a != 0:
            e_theta = e_o - 1j * (1 - self.c_q) * psi_s_dq.imag
            eps -= (1 - h) * (e_theta / psi_a).imag / par.n_p
            eps_f = -(1 - h) * (e_o / psi_a).real

        # Voltage vector in the observer coordinates, or the open-circuit voltage if
        # unknown, averaged over a period of the length of the previous one
        if u_s_ab is not None:
            u_s_zoh = exp(-1j * self.theta_m) * u_s_ab
        else:
            phi = 0.5 * w_m * self._T_s  # Half the rotation over the period
            emf = 1j * w_m * float(np.sinc(phi / pi)) * exp(1j * phi) * psi_s
            u_s_zoh = emf + par.R_s * i_s

        return ObserverOutputs(
            i_s=i_s,
            u_s_zoh=u_s_zoh,
            psi_s=psi_s,
            tau_M=1.5 * par.n_p * (i_s * psi_s.conjugate()).imag,
            w_c=w_m + self.k_theta * par.n_p * eps,
            w_m=w_m,
            w_M=w_M,
            # The coordinate system angle equals the estimated rotor angle
            theta_c=self.theta_m,
            theta_m=self.theta_m,
            u_dc=meas.u_dc,
            psi_f=self.psi_f,
            e_o=e_o,
            eps=eps,
            eps_f=eps_f,
            psi_a=psi_a,
            h=h,
        )

    def update(self, T_s: float, out: ObserverOutputs) -> None:
        """Update the state estimates."""
        par = self.par

        # The conjugate-error gain decouples the speed estimation error, so it is faded
        # out together with the model-based error signal
        k_o1 = self.k_o(out.w_m)
        if out.psi_a != 0:
            k_o2 = (1 - out.h) * (k_o1 * out.psi_a / out.psi_a.conjugate())
        else:
            k_o2 = (1 - out.h) * k_o1

        # Correct the flux estimate and predict it to the next sampling instant
        v_err = k_o1 * out.e_o + k_o2 * out.e_o.conjugate()
        psi_s = out.psi_s + T_s * v_err
        Phi, Gamma = hold_equivalent(T_s, out.w_c)
        self.psi_s = Phi * (psi_s + T_s * out.u_s_zoh) - Gamma * par.R_s * out.i_s
        self.theta_m = wrap(self.theta_m + T_s * out.w_c)
        self.psi_f += T_s * self.k_f(out.w_m) * out.eps_f
        self._T_s = T_s


# %%
class SpeedFluxObserver:
    """
    Flux observer with speed estimation.

    This observer estimates the stator flux linkage, the rotor angle, and the rotor
    speed. The flux linkage and the rotor angle are estimated as in
    :class:`FluxObserver`, and the rotor speed by :class:`SpeedObserver`.

    Parameters
    ----------
    par : BaseSynchronousMachineControlPars
        Machine model parameters.
    sensorless : bool, optional
        If False, the measured rotor angle is used, defaults to True.
    alpha_o : float | None, optional
        Speed estimation poles (rad/s). Defaults to 2*pi*50 if `sensorless` is True,
        otherwise 2*pi*400, divided by sqrt(3) if `J` is given.
    k_o : Callable[[float], float] | None, optional
        Observer gain (1/s) as a function of the electrical rotor angular speed (rad/s).
        If None, defaults to ``lambda w_m: 0.25*R_s*(1/L_d + 1/L_q) + 0.2*abs(w_m)`` if
        `sensorless` is True (incremental inductances at zero current), otherwise
        ``lambda w_m: 2*pi*15``.
    k_f : Callable[[float], float] | None, optional
        PM-flux estimation gain (V) as a function of the electrical rotor angular speed.
        If None, the gain is zero, i.e., the PM-flux linkage is not estimated.
    c_q : float, optional
        Scaling factor of the q-axis flux linkage of the model in the position error
        signal of sensorless operation, defaults to 1, see :class:`FluxObserver`.
    J : float | None, optional
        Inertia of the mechanical system (kgm²). Defaults to None, which means the
        mechanical system model is not used.
    T_s : float, optional
        Sampling period (s) of the controller, used in the gain selection, defaults to
        125e-6.

    """

    def __init__(
        self,
        par: BaseSynchronousMachineControlPars,
        sensorless: bool = True,
        alpha_o: float | None = None,
        k_o: Callable[[float], float] | None = None,
        k_f: Callable[[float], float] | None = None,
        c_q: float = 1.0,
        J: float | None = None,
        T_s: float = 125e-6,
    ) -> None:
        if k_o is None:
            k_o = default_sensorless_k_o(par) if sensorless else _sensored_k_o
        self.par = par
        self.sensorless = sensorless
        self.alpha_o = default_alpha_o(sensorless, J) if alpha_o is None else alpha_o
        self.k_o = k_o
        self.k_f = zero_k_f if k_f is None else k_f
        self.c_q = c_q
        self.J = J
        self.T_s = T_s

        # Configure observer gains for critically damped dynamics
        alpha_o = matched_pole(self.alpha_o, T_s)
        if J is None:
            k_theta = 2 * alpha_o
            k_w = alpha_o**2
            k_tau = 0.0
        else:
            k_theta = 3 * alpha_o
            k_w = 3 * alpha_o**2
            k_tau = J * alpha_o**3

        # Create component observers
        self.speed_observer = SpeedObserver(k_w, k_tau, J)
        self.flux_observer = FluxObserver(par, k_theta, k_o, self.k_f, c_q)
        # Current at the start of the latest sampling period with an unknown voltage
        self._i_s_ab: complex | None = None
        self._T_s: float = 0.0  # Length of the previous sampling period

    @property
    def w_M(self) -> float:
        """Mechanical angular rotor speed estimate (rad/s), also an initial value."""
        return self.speed_observer.w_M

    @w_M.setter
    def w_M(self, value: float) -> None:
        self.speed_observer.w_M = value

    def compute_output(
        self, u_s_ab: complex | None, meas: Measurements
    ) -> ObserverOutputs:
        """
        Compute the feedback signals for the control system.

        Parameters
        ----------
        u_s_ab : complex | None
            Stator voltage (V) in stator coordinates, or None if unknown, see
            :class:`FluxObserver`. When the voltage is known again, the estimates of a
            sensorless observer are initialized with a flying start, see `catch`.
        meas : Measurements
            Measured signals, including the rotor angle if `sensorless` is False.

        Returns
        -------
        out : ObserverOutputs
            Feedback signals for the control system.

        """
        fo, i_s_ab = self.flux_observer, meas.i_s_ab
        eps_ext, h, caught = 0.0, 0.0, False
        if self.sensorless:
            if u_s_ab is not None and self._i_s_ab is not None:
                delta_i_s_ab = i_s_ab - self._i_s_ab
                caught = self.catch(delta_i_s_ab, i_s_ab, self._T_s)
            self._i_s_ab = i_s_ab if u_s_ab is None else None
        elif meas.theta_M is None:
            raise ValueError("Rotor angle must be measured in sensored mode")
        else:  # The measured angle alone drives the angle estimate
            n_p = fo.par.n_p
            eps_ext, h = wrap(n_p * meas.theta_M - fo.theta_m) / n_p, 1.0
        w_M, tau_L = self.speed_observer.compute_output()
        out = fo.compute_output(u_s_ab, meas, w_M, eps_ext, h)
        out.tau_L, out.caught = tau_L, caught
        return out

    def update(self, T_s: float, out: ObserverOutputs) -> None:
        """Update the state estimates."""
        self.speed_observer.update(T_s, out.eps, out.tau_M)
        self.flux_observer.update(T_s, out)
        self._T_s = T_s

    def catch(self, delta_i_s_ab: complex, i_s_ab: complex, T_s: float) -> bool:
        """
        Initialize the estimates from the current response to a zero-voltage period.

        The back-EMF drives the current along the negative q axis of the rotor, which
        gives the rotor angle and the speed magnitude (a flying start, cf. [#Tan2009]_),
        the direction of rotation being taken from the speed estimate. The resistive
        voltage drop and the cross-coupling of the current are neglected.

        It is called by `compute_output` at the end of the first zero-voltage period
        after the release of the gates, see `VectorControlSystem`.

        Parameters
        ----------
        delta_i_s_ab : complex
            Change of the stator current (A) over the period, in stator coordinates.
        i_s_ab : complex
            Stator current (A) at the end of the period, in stator coordinates.
        T_s : float
            Length of the period (s).

        Returns
        -------
        bool
            True if the estimates were initialized, False if the back-EMF is too small
            (e.g., at standstill) or the machine has no magnets.

        References
        ----------
        .. [#Tan2009] Taniguchi, Mochiduki, Yamakawa, Wakao, Kondo, Yoneyama, "Starting
           procedure of rotational sensorless PMSM in the rotating condition," IEEE
           Trans. Ind. Appl., 2009, https://doi.org/10.1109/TIA.2008.2009496

        """
        fo = self.flux_observer
        par = fo.par
        L = par.incr_ind_mat(0j)
        L_d, L_q = L[0, 0], L[1, 1]
        e_s_ab = -L_q * delta_i_s_ab / T_s  # Back-EMF
        # The resistive decay of a residual current (the d-axis current through L_d)
        # must not be taken for the back-EMF
        i_max = max(abs(i_s_ab), abs(i_s_ab - delta_i_s_ab))
        if abs(e_s_ab) <= par.R_s * i_max * max(L_q / L_d, 1) or fo.psi_f <= 0:
            return False
        sign = 1.0 if self.w_M >= 0 else -1.0
        w_m = sign * abs(e_s_ab) / fo.psi_f
        # The response lags the rotor angle at the end of the period, since the back-EMF
        # rotates during the period
        theta_m = wrap(phase(e_s_ab) - sign * pi / 2 + w_m * T_s * L_q / (2 * L_d))
        self.w_M = w_m / par.n_p
        fo.initialize(theta_m, i_s_ab)
        return True


# The default gains are module-level functions, possibly with bound arguments, so that
# the observers can be pickled (e.g., for parallel simulations)
def _sensorless_k_o(sigma0: float, w_m: float, zeta_inf: float = 0.2) -> float:
    return sigma0 + zeta_inf * abs(w_m)


def _sensored_k_o(w_m: float, sigma: float = 2 * pi * 15) -> float:
    return sigma


def zero_k_f(w_m: float) -> float:
    return 0.0


def default_sensorless_k_o(
    par: BaseSynchronousMachineControlPars,
) -> Callable[[float], float]:
    """Default observer gain for sensorless drives."""
    # Poles at zero speed are located at s = 0 and s = -2*sigma0
    L_s0 = par.incr_ind_mat(0)
    sigma0 = 0.25 * par.R_s * (1 / L_s0[0, 0] + 1 / L_s0[1, 1])
    return partial(_sensorless_k_o, sigma0)


def default_alpha_o(sensorless: bool, J: float | None) -> float:
    """Default speed estimation poles (rad/s)."""
    alpha_o = 2 * pi * 50 if sensorless else 2 * pi * 400
    # With J, the triple pole at alpha_o/sqrt(3) keeps the speed gain about the same
    return alpha_o if J is None else alpha_o / sqrt(3)
