"""Observers for induction machine drives."""

from cmath import exp
from collections.abc import Callable
from dataclasses import dataclass
from math import pi

import numpy as np

from motulator.common.control._base import TimeSeries, rotate_coordinates
from motulator.common.utils._utils import wrap
from motulator.drive.control._common import SpeedObserver, hold_equivalent, matched_pole
from motulator.drive.utils._parameters import (
    BaseInductionMachineControlPars,
    mat_solve,
    mat_vec,
    perpendicular,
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
    psi_r: complex = 0j  # Rotor flux estimate, scaled as in the machine parameters
    tau_M: float = 0.0  # Electromagnetic torque estimate
    tau_L: float = 0.0  # Load torque estimate
    w_c: float = 0.0  # Angular speed of the coordinate system
    w_s: float = 0.0  # Stator angular frequency, w_s = w_m + w_r
    w_r: float = 0.0  # Slip angular frequency estimate
    w_m: float = 0.0  # Electrical angular rotor speed estimate
    w_M: float = 0.0  # Mechanical angular rotor speed estimate
    theta_c: float = 0.0  # Coordinate system angle
    e_o: complex = 0j  # Estimation error
    eps: float = 0.0  # Mechanical rotor speed estimation error signal
    h: float = 0.0  # Weight of the external speed error signal


# %%
class FluxObserver:
    """
    Reduced-order flux observer.

    This class implements a reduced-order flux observer for induction machines. The
    observer structure is similar to [#Hin2010]_. The voltage model gives the stator
    flux linkage and the current model the rotor flux linkage, related by the hybrid map
    of the machine at the measured stator current (see
    `BaseInductionMachineControlPars`). The current model includes the rotor cage. The
    magnetic saturation and the deep-bar effect are thus taken into account as modeled
    in the machine parameters. The observer operates in synchronous coordinates rotating
    at `w_c` (but not locked to any particular vector). The rotor speed error signal is
    either computed internally from the flux estimation error or supplied externally,
    e.g., from the speed measurement. The weight `h` of the external signal, given to
    `compute_output`, selects between these: `h = 0` gives purely model-based
    (sensorless) operation, `h = 1` relies on the external signal alone, and
    intermediate values blend the two. The conjugate-error observer gain follows the
    same weight.

    The flux estimate is corrected and predicted using a hold-equivalent discrete-time
    model, and the estimation error is the difference between the rotor flux predictions
    of the current model and the voltage model, cf. [#Bot1993]_, [#Hin2018]_. The cage
    is solved in its Foster form, whose branches are predicted exactly. The observer
    gain is evaluated with the inverse rotor time constant ``R_R/L_M`` of the inverse-Γ
    model parameters at the operating point.

    Parameters
    ----------
    par : BaseInductionMachineControlPars
        Machine model parameters.
    k_o : Callable[[float, float], complex]
        Observer gain as a function of the electrical angular speed of the rotor and the
        inverse rotor time constant at the operating point.

    Notes
    -----
    The pure voltage model corresponds to ``k_o = lambda w_m, alpha: 0``, resulting in
    the marginally stable estimation-error dynamics. The current model is obtained by
    setting ``k_o = lambda w_m, alpha: 1`` together with `h = 1`.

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
    ) -> None:
        self.par = par
        self.k_o = k_o
        cage = par.cage
        self._R_0 = float(cage.R[0])
        self._L_0 = float(cage.L[0]) if cage.L.size else 0.0
        # Branches of the Foster form, typically none or a few
        R_f, L_f = cage.foster_form()
        self._R_f: list[float] = R_f.tolist()
        self._L_f: list[float] = L_f.tolist()
        # States
        self.psi_s: complex = 0j
        self.theta_c: float = 0.0
        # Other memory variables
        self._T_s: float = 0.0
        self._psi_r_pred: complex = 0j  # Rotor flux predicted by the current model
        # Flux linkages of the inductances of the cage branches in the current model
        self._psi_f: list[complex] = [0j] * len(self._R_f)
        self._u_s_known: bool = True  # Voltage known over the previous sampling period
        # Hybrid map linearized at the sampling instant and the rotor current, for the
        # correction in `update`
        self._lin = par.linearize_hybrid_map(0j, 0j)
        self._i_r: complex = 0j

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

        # Initialize the output signals
        out = ObserverOutputs(psi_s=self.psi_s, theta_c=self.theta_c, h=h)

        # Current vector in synchronous coordinates
        out.i_s = exp(-1j * out.theta_c) * i_s_ab

        # Mechanical and electrical angular speeds of the rotor
        out.w_M = w_M
        out.w_m = par.n_p * w_M

        # Stator flux and rotor current of the current model at the measured current. If
        # the voltage of the ongoing or the previous sampling period is unknown, the
        # flux estimate follows the current model alone, so the estimation error is
        # zero.
        self._lin = lin = par.linearize_hybrid_map(out.i_s, self._psi_r_pred)
        psi_s, i_r, L_t, S, G_r = lin
        if (u_s_ab is None or not self._u_s_known) and self._T_s > 0:
            out.psi_s = psi_s
        self._u_s_known = u_s_ab is not None

        # Rotor flux estimate of the voltage model. The estimation error is the
        # difference between the rotor flux predictions of the current model and the
        # voltage model.
        d_psi_r = mat_solve(S, psi_s - out.psi_s)
        out.psi_r = self._psi_r_pred - d_psi_r
        if self._T_s > 0:
            out.e_o = d_psi_r / self._T_s
        self._i_r = i_r - mat_vec(G_r, d_psi_r)

        # Voltage across the cage
        u_c = self._R_0 * self._i_r + sum(
            R * (self._i_r - psi / L)
            for R, L, psi in zip(self._R_f, self._L_f, self._psi_f, strict=True)
        )

        # Slip angular frequency, at which the rotation of the rotor flux changes the
        # torque as the cage voltage does. At a constant stator flux, the rotor flux
        # changing at the rate v changes the stator current at the rate -inv(L_t)*S*v
        # and the torque per pole pair at the rate 3/2*imag(psi_s*conj(inv(L_t)*S*v)).
        d_tau_c, d_tau_r = (
            (out.psi_s * mat_solve(L_t, mat_vec(S, v)).conjugate()).imag
            for v in (-u_c, 1j * out.psi_r)
        )
        out.w_r = d_tau_c / d_tau_r if d_tau_r < 0 else 0.0

        # Angular speed of the coordinate system equals the stator angular frequency
        out.w_c = out.w_s = out.w_m + out.w_r

        # Voltage vector in the observer coordinates or, if unknown, the voltage of the
        # current model at a constant stator current. Then, the rotor flux changes at
        # the rate -(u_c + 1j*w_r*psi_r) in these coordinates and the stator flux at S
        # times it.
        if u_s_ab is not None:
            out.u_s_zoh = exp(-1j * out.theta_c) * u_s_ab
        else:
            d_psi_s = mat_vec(S, u_c + 1j * out.w_r * out.psi_r)
            out.u_s_zoh = par.R_s * out.i_s + 1j * out.w_c * out.psi_s - d_psi_s

        # Torque estimate
        out.tau_M = 1.5 * par.n_p * (out.i_s * out.psi_s.conjugate()).imag

        # Rotor speed error signal for the speed observer. The model-based part is faded
        # out as the external error signal takes over.
        eps_o = -(out.e_o / out.psi_r).imag / par.n_p if abs(out.psi_r) > 0 else 0.0
        out.eps = h * eps_ext + (1 - h) * eps_o

        return out

    def update(self, T_s: float, out: ObserverOutputs) -> None:
        """Update the state estimates."""
        par = self.par

        # Observer gains with the inverse rotor time constant R_R/L_M = R_0*G/(1 +
        # L_0*G) of the inverse-Γ parameters at the operating point, where G is the
        # partial derivative of the rotor current perpendicular to the rotor flux. The
        # conjugate-error gain decouples the speed estimation error, so it is faded out
        # together with the model-based error signal.
        lin = self._lin
        G = perpendicular(lin.G_r, out.psi_r)
        k_o1 = self.k_o(out.w_m, self._R_0 * G / (1 + self._L_0 * G))
        proj = out.psi_r / out.psi_r.conjugate() if abs(out.psi_r) > 0.0 else 0.0
        k_o2 = (1 - out.h) * k_o1 * proj

        # Correct the rotor flux estimate at the sampling instant, and the stator flux
        # and the rotor current with it according to the hybrid map. The estimation
        # error has accumulated over the previous sampling period, whose length scales
        # it.
        d_psi_r = self._T_s * (k_o1 * out.e_o + k_o2 * out.e_o.conjugate())
        psi_r = out.psi_r + d_psi_r
        psi_s = out.psi_s + mat_vec(lin.S, d_psi_r)
        i_r = self._i_r + mat_vec(lin.G_r, d_psi_r)

        # Predict the voltage model and the current model to the next sampling instant.
        # The stator voltage is constant in stator coordinates, while the other terms
        # are constant in the observer coordinates.
        Phi, Gamma = hold_equivalent(T_s, out.w_c)
        self.psi_s = Phi * (psi_s + T_s * out.u_s_zoh) - Gamma * par.R_s * out.i_s
        # The flux linkage behind the DC resistance of the cage, i.e., the rotor flux
        # plus the flux linkages of the cage branches, is driven by the voltage of the
        # DC resistance. The branches are first-order systems driven by the rotor
        # current.
        w = out.w_c - out.w_m
        Phi, Gamma = hold_equivalent(T_s, w)
        psi_c = Phi * (psi_r + sum(self._psi_f)) - Gamma * self._R_0 * i_r
        psi_f = []
        for R, L, psi in zip(self._R_f, self._L_f, self._psi_f, strict=True):
            p = -R / L - 1j * w  # Pole of the branch
            Phi_f = exp(p * T_s)
            psi_f.append(Phi_f * psi + (Phi_f - 1) / p * R * i_r)
        self._psi_r_pred = psi_c - sum(psi_f)
        self._psi_f = psi_f
        self.theta_c = wrap(self.theta_c + T_s * out.w_c)
        self._T_s = T_s


# %%
class SpeedFluxObserver:
    """
    Flux observer with speed estimation.

    This class implements a reduced-order flux observer for induction machines with
    speed estimation. If the inertia of the mechanical system is provided, the observer
    also estimates the load torque, to avoid the lag in the speed estimate. The rotor
    speed error signal is defined in :class:`FluxObserver`.

    Parameters
    ----------
    par : BaseInductionMachineControlPars
        Machine model parameters.
    alpha_o : float
        Speed estimation pole (rad/s).
    T_s : float
        Sampling period (s). The poles of the ideal sensored estimation-error dynamics
        are placed at ``exp(-alpha_o*T_s)``.
    k_o : Callable[[float, float], complex]
        Observer gain, see :class:`FluxObserver`.
    J : float | None, optional
        Inertia of the mechanical system (kgm²). Defaults to None, which means the
        mechanical system model is not used.

    """

    def __init__(
        self,
        par: BaseInductionMachineControlPars,
        alpha_o: float,
        T_s: float,
        k_o: Callable[[float, float], complex],
        J: float | None = None,
    ) -> None:
        # Configure observer gains for critically damped dynamics
        alpha_o = matched_pole(alpha_o, T_s)
        if J is None:
            k_w = alpha_o
            k_tau = 0.0
        else:
            k_w = 2 * alpha_o
            k_tau = J * alpha_o**2
        # Create component observers
        self.speed_observer = SpeedObserver(k_w, k_tau, J)
        self.flux_observer = FluxObserver(par, k_o)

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
) -> SpeedFluxObserver:
    """Create the observer, with the defaults of the controller configurations."""
    if alpha_o is None:
        alpha_o = 2 * pi * 60 if sensorless else 2 * pi * 400
        # With J, the double pole at alpha_o/2 keeps the speed gain about the same
        alpha_o = alpha_o if J is None else 0.5 * alpha_o
    if k_o is None:
        k_o = sensorless_k_o if sensorless else _sensored_k_o
    return SpeedFluxObserver(par, alpha_o, T_s, k_o, J)
