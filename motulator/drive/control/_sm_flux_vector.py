"""Flux-vector control of synchronous machine drives."""

from cmath import exp
from collections.abc import Callable
from math import pi

from motulator.common.control._base import ControlLaw, TimeSeries, check_sampling_period
from motulator.drive.control._base import (
    BaseFluxReferenceGenerator,
    Measurements,
    Observer,
)
from motulator.drive.control._common import (
    FluxTorqueControllerBase,
    References,
    matched_pole,
)
from motulator.drive.control._sm_observers import (
    FluxObserver,
    ObserverOutputs,
    SpeedFluxObserver,
    default_sensorless_k_o,
    zero_k_f,
)
from motulator.drive.utils._parameters import (
    BaseSynchronousMachineControlPars,
    aux_current,
)


# %%
class FluxTorqueController(FluxTorqueControllerBase):
    """
    Flux and torque controller for synchronous machines.

    Parameters
    ----------
    par : BaseSynchronousMachineControlPars
        Machine model parameters.
    alpha_tau : float, optional
        Torque-control bandwidth (rad/s), defaults to 2*pi*100.
    alpha_psi : float, optional
        Flux-control bandwidth (rad/s), defaults to `alpha_tau`.
    alpha_i : float, optional
        Integral-action bandwidth (rad/s), defaults to `alpha_tau`.

    """

    def __init__(
        self,
        par: BaseSynchronousMachineControlPars,
        alpha_tau: float = 2 * pi * 100,
        alpha_psi: float | None = None,
        alpha_i: float | None = None,
    ) -> None:
        super().__init__(par.n_p, alpha_tau, alpha_psi, alpha_i)
        self.par = par
        self.x_psi = self.alpha_i * par.psi_f

    def compute_output(self, ref: References, fbk: ObserverOutputs) -> complex:
        """Compute the voltage reference from the flux and torque references."""
        par, psi_s_ref = self.par, ref.psi_s
        i_a = aux_current(fbk.psi_s, fbk.i_s, par.incr_ind_mat(fbk.i_s))
        # Reduce the flux if the torque cannot be controlled at a positive d-axis flux
        # of a PM machine (weak PMs). Beyond the MTPV limit (psi_s.real < 0), it would
        # not help.
        c_tau_negative = (i_a * fbk.psi_s.conjugate()).real < 0
        if c_tau_negative and par.psi_f > 0 and fbk.psi_s.real > 0:
            psi_s_ref = 0.0
        return self._compute_voltage_ref(
            psi_s_ref, ref.tau_M, fbk, i_a, fbk.w_m, par.R_s
        )


# %%
class FluxVectorController:
    """
    Flux-vector controller for synchronous machine drives.

    This class implements a variant of flux-vector control. Rotor coordinates and
    decoupling between the stator flux and torque channels are used according to
    [#Awa2019b]_. Here, the stator flux magnitude and the electromagnetic torque are
    selected as controllable variables [#Tii2025a]_. The magnetic saturation is taken
    into account [#Var2022]_.

    Parameters
    ----------
    par : BaseSynchronousMachineControlPars
        Machine model parameters for the default parts.
    reference_gen : BaseFluxReferenceGenerator
        Flux and torque reference generator, e.g., :class:`ReferenceGenerator`.
    flux_torque_ctrl : ControlLaw, optional
        Flux and torque controller, defaults to :class:`FluxTorqueController`.
    observer : Observer[ObserverOutputs], optional
        Observer, defaults to a sensorless :class:`SpeedFluxObserver`.
    T_s : float, optional
        Sampling period (s), defaults to 125e-6.

    References
    ----------
    .. [#Awa2019b] Awan, Hinkkanen, Bojoi, Pellegrino, "Stator-flux-oriented control of
       synchronous motors: A systematic design procedure," IEEE Trans. Ind. Appl., 2019,
       https://doi.org/10.1109/TIA.2019.2927316

    .. [#Tii2025a] Tiitinen, Hinkkanen, Harnefors, "Design framework for sensorless
       control of synchronous machine drives," IEEE Trans. Ind. Electron., 2025,
       https://doi.org/10.1109/TIE.2024.3429650

    .. [#Var2022] Varatharajan, Pellegrino, Armando, "Direct flux vector control of
       synchronous motor drives: Accurate decoupled control with online adaptive maximum
       torque per ampere and maximum torque per volts evaluation," IEEE Trans. Ind.
       Electron., 2022, https://doi.org/10.1109/TIE.2021.3060665

    """

    def __init__(
        self,
        par: BaseSynchronousMachineControlPars,
        reference_gen: BaseFluxReferenceGenerator,
        flux_torque_ctrl: ControlLaw | None = None,
        observer: Observer[ObserverOutputs] | None = None,
        T_s: float = 125e-6,
    ) -> None:
        self.par = par
        self.reference_gen = reference_gen
        self.flux_torque_ctrl: ControlLaw = (
            FluxTorqueController(par) if flux_torque_ctrl is None else flux_torque_ctrl
        )
        self.observer: Observer[ObserverOutputs] = (
            SpeedFluxObserver(par, T_s=T_s) if observer is None else observer
        )
        self.T_s = T_s
        check_sampling_period(T_s, self.flux_torque_ctrl, self.observer)

    @property
    def sensorless(self) -> bool:
        """True if the rotor speed and angle are estimated instead of measured."""
        return self.observer.sensorless

    @property
    def k_comp(self) -> float:
        """Angle-advance factor of the flux and torque controller."""
        return self.flux_torque_ctrl.k_comp

    def get_feedback(
        self, u_c_ab: complex | None, meas: Measurements
    ) -> ObserverOutputs:
        """Get the feedback signals."""
        return self.observer.compute_output(u_c_ab, meas)

    def compute_output(self, tau_M_ref: float, fbk: ObserverOutputs) -> References:
        """Compute references."""
        ref = self.reference_gen.compute_flux_and_torque_refs(tau_M_ref, fbk)
        ref.T_s = self.T_s
        ref.u_s = self.flux_torque_ctrl.compute_output(ref, fbk)
        # The delays of the injected voltage are compensated for also if k_comp = 0
        delay = (1.5 - self.k_comp) * ref.T_s
        ref.u_s += exp(1j * delay * fbk.w_c) * fbk.u_sd_inj
        return ref

    def update(self, ref: References, fbk: ObserverOutputs) -> None:
        """Update states."""
        self.observer.update(ref.T_s, fbk)
        self.reference_gen.update(ref, fbk)
        self.flux_torque_ctrl.update(ref, fbk)

    def post_process(self, ts: TimeSeries) -> None:
        """Post-process controller time series."""


# %%
class ObserverBasedVHzController:
    """
    Observer-based V/Hz controller for synchronous machine drives.

    This class implements sensorless observer-based V/Hz control. Rotor coordinates and
    decoupling between the stator flux and torque channels are used [#Tii2025a]_.

    Parameters
    ----------
    par : BaseSynchronousMachineControlPars
        Machine model parameters.
    reference_gen : BaseFluxReferenceGenerator
        Flux and torque reference generator, e.g., :class:`ReferenceGenerator`.
    alpha_tau : float, optional
        Torque-control bandwidth (rad/s), defaults to 2*pi*20.
    alpha_psi : float, optional
        Flux-control bandwidth (rad/s), defaults to 2*pi*100.
    alpha_f : float, optional
        Bandwidth of the low-pass filter of the torque estimate (rad/s), defaults to
        2*pi*1.
    alpha_o : float, optional
        Angle estimation pole (rad/s), defaults to 2*pi*200.
    k_o : Callable[[float], float], optional
        Observer gain (1/s) as a function of the electrical rotor angular speed (rad/s),
        defaults to ``lambda w_m: 0.25*R_s*(1/L_d + 1/L_q) + 0.2*abs(w_m)`` (incremental
        inductances at zero current).
    T_s : float, optional
        Sampling period (s), defaults to 250e-6.

    """

    k_comp = 1.5

    def __init__(
        self,
        par: BaseSynchronousMachineControlPars,
        reference_gen: BaseFluxReferenceGenerator,
        alpha_tau: float = 2 * pi * 20,
        alpha_psi: float = 2 * pi * 100,
        alpha_f: float = 2 * pi * 1,
        alpha_o: float = 2 * pi * 200,
        k_o: Callable[[float], float] | None = None,
        T_s: float = 250e-6,
    ) -> None:
        self.par = par
        self.reference_gen = reference_gen
        self.alpha_tau = alpha_tau
        self.alpha_psi = alpha_psi
        self.alpha_f = alpha_f
        self.alpha_o = alpha_o
        self.k_o = default_sensorless_k_o(par) if k_o is None else k_o
        self.T_s = T_s
        # Integral action would let the speed deviate from its reference
        self.flux_torque_ctrl = FluxTorqueController(
            par, alpha_tau, alpha_psi, alpha_i=0
        )
        k_theta = matched_pole(alpha_o, T_s)  # First-order angle estimation
        self.observer = FluxObserver(par, k_theta, self.k_o, zero_k_f)
        self.tau_M_lpf: float = 0.0  # Low-pass-filtered torque estimate

    def get_feedback(
        self, u_c_ab: complex | None, meas: Measurements, w_M_ref: float
    ) -> ObserverOutputs:
        """Get the feedback signals."""
        return self.observer.compute_output(u_c_ab, meas.i_c_ab, w_M_ref)

    def compute_output(self, fbk: ObserverOutputs) -> References:
        """Compute references."""
        ref = self.reference_gen.compute_flux_and_torque_refs(self.tau_M_lpf, fbk)
        ref.T_s = self.T_s
        ref.u_s = self.flux_torque_ctrl.compute_output(ref, fbk)
        return ref

    def update(self, ref: References, fbk: ObserverOutputs) -> None:
        """Update states."""
        self.tau_M_lpf += ref.T_s * self.alpha_f * (fbk.tau_M - self.tau_M_lpf)
        self.observer.update(ref.T_s, fbk)
        self.reference_gen.update(ref, fbk)
        self.flux_torque_ctrl.update(ref, fbk)

    def post_process(self, ts: TimeSeries) -> None:
        """Post-process controller time series."""
