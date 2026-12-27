"""Flux-vector control of induction machine drives."""

from collections.abc import Callable
from math import inf, pi, sqrt

from motulator.common.control._base import ControlLaw, TimeSeries, check_sampling_period
from motulator.common.utils._utils import sign
from motulator.drive.control._base import (
    BaseFluxReferenceGenerator,
    Measurements,
    Observer,
)
from motulator.drive.control._common import FluxTorqueControllerBase, References
from motulator.drive.control._im_observers import (
    FluxObserver,
    ObserverOutputs,
    SpeedFluxObserver,
    sensorless_k_o,
    to_rotor_flux_coordinates,
)
from motulator.drive.utils._parameters import (
    BaseInductionMachineControlPars,
    inv_gamma_pars,
)


# %%
class FluxTorqueController(FluxTorqueControllerBase):
    """
    Flux and torque controller for induction machines.

    The control directions are given by the auxiliary current ``psi_r/L_ell`` of the Γ
    model.

    Parameters
    ----------
    par : BaseInductionMachineControlPars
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
        par: BaseInductionMachineControlPars,
        alpha_tau: float = 2 * pi * 100,
        alpha_psi: float | None = None,
        alpha_i: float | None = None,
    ) -> None:
        super().__init__(par.n_p, alpha_tau, alpha_psi, alpha_i)
        self.par = par.gamma_pars()

    def compute_output(self, ref: References, fbk: ObserverOutputs) -> complex:
        """Compute the voltage reference from the flux and torque references."""
        i_a = fbk.psi_r / self.par.L_ell
        return self._compute_voltage_ref(
            ref.psi_s, ref.tau_M, fbk, i_a, fbk.w_s, fbk.R_s
        )


# %%
class FluxReferenceGenerator:
    """
    Flux and torque reference generator for induction machines.

    This class is used in flux-vector control and observer-based V/Hz control. The
    current and breakdown torque limits are computed with the inverse-Γ model parameters
    at the operating point, see :doc:`/control/drive/reference_gen`.

    Parameters
    ----------
    par : BaseInductionMachineControlPars
        Machine model parameters.
    psi_s_nom : float
        Nominal stator flux linkage (Vs).
    i_s_max : float
        Maximum stator current (A).
    tau_M_max : float, optional
        Maximum torque reference (Nm), defaults to `inf`.
    k_u : float, optional
        Voltage utilization factor, defaults to 0.9.
    k_b : float, optional
        Breakdown torque margin, defaults to 0.9.

    """

    def __init__(
        self,
        par: BaseInductionMachineControlPars,
        psi_s_nom: float,
        i_s_max: float,
        tau_M_max: float = inf,
        k_u: float = 0.9,
        k_b: float = 0.9,
    ) -> None:
        self.par = par.gamma_pars()
        self._cage = self.par.cage  # Read once, since the property builds the impedance
        self.psi_s_nom = psi_s_nom
        self.i_s_max = i_s_max
        self.tau_M_max = tau_M_max
        self.k_u = k_u
        self.k_b = k_b

    def compute_flux_and_torque_refs(
        self, tau_M_ref: float, fbk: ObserverOutputs
    ) -> References:
        """
        Compute the flux and torque references.

        Parameters
        ----------
        tau_M_ref : float
            Torque reference (Nm).
        fbk : ObserverOutputs
            Feedback signals.

        Returns
        -------
        References
            Reference signals with the stator flux magnitude reference `psi_s` and the
            limited torque reference `tau_M`.

        """
        op_par = inv_gamma_pars(self.par, self._cage, abs(fbk.psi_s))
        # Rotor flux magnitude of the inverse-Γ model
        psi_R = abs(fbk.psi_s - op_par.L_sgm * fbk.i_s)
        u_s_max = self.k_u * fbk.u_dc / sqrt(3)
        psi_s_max = u_s_max / abs(fbk.w_s) if fbk.w_s != 0 else inf
        # Current limit
        psi_s_cl = op_par.L_sgm * self.i_s_max + psi_R
        psi_s_ref = min(psi_s_max, self.psi_s_nom, psi_s_cl)

        # Breakdown torque limit
        k = self.k_b * op_par.L_M / (op_par.L_M + op_par.L_sgm)
        tau_b = 0.75 * op_par.n_p * k * psi_s_ref**2 / op_par.L_sgm
        # Current limit: the stator flux on the circle psi_s_ref stays within the circle
        # L_sgm*i_s_max around the rotor flux, which gives the maximum q-component of
        # the stator flux in rotor flux coordinates
        tau_M_cl = 0.0
        if psi_R > 0:
            psi_sd = (psi_s_ref**2 + psi_R**2 - (op_par.L_sgm * self.i_s_max) ** 2) / (
                2 * psi_R
            )
            psi_sq = sqrt(max(psi_s_ref**2 - max(psi_sd, 0) ** 2, 0))
            tau_M_cl = 1.5 * op_par.n_p * psi_R * psi_sq / op_par.L_sgm
        tau_M_max = min(self.tau_M_max, tau_b, tau_M_cl)
        tau_M_ref = min(abs(tau_M_ref), tau_M_max) * sign(tau_M_ref)
        return References(tau_M=tau_M_ref, psi_s=psi_s_ref)

    def update(self, ref: References, fbk: ObserverOutputs) -> None:
        """No states to update."""


# %%
class FluxVectorController:
    """
    Flux-vector controller for induction machine drives.

    This class implements a variant of flux-vector control. Decoupling between the
    stator flux and torque channels is used [#Tii2025b]_.

    Parameters
    ----------
    par : BaseInductionMachineControlPars
        Machine model parameters for the default parts.
    reference_gen : BaseFluxReferenceGenerator
        Flux and torque reference generator, e.g., :class:`FluxReferenceGenerator`.
    flux_torque_ctrl : ControlLaw, optional
        Flux and torque controller, defaults to :class:`FluxTorqueController`.
    observer : Observer[ObserverOutputs], optional
        Observer, defaults to a sensorless :class:`SpeedFluxObserver`.
    T_s : float, optional
        Sampling period (s), defaults to 125e-6.

    References
    ----------
    .. [#Tii2025b] Tiitinen, Hinkkanen, Harnefors, "Sensorless flux-vector control
       framework: An extension for induction machines," IEEE Trans. Ind. Electron.,
       2025, https://doi.org/10.1109/TIE.2025.3559958

    """

    def __init__(
        self,
        par: BaseInductionMachineControlPars,
        reference_gen: BaseFluxReferenceGenerator,
        flux_torque_ctrl: ControlLaw | None = None,
        observer: Observer[ObserverOutputs] | None = None,
        T_s: float = 125e-6,
    ) -> None:
        self.par = par.gamma_pars()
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
        return ref

    def update(self, ref: References, fbk: ObserverOutputs) -> None:
        """Update states."""
        self.observer.update(ref.T_s, fbk)
        self.reference_gen.update(ref, fbk)
        self.flux_torque_ctrl.update(ref, fbk)

    def post_process(self, ts: TimeSeries) -> None:
        """Post-process controller time series."""
        to_rotor_flux_coordinates(ts)


# %%
class ObserverBasedVHzController:
    """
    Observer-based V/Hz controller for induction machine drives.

    This class implements sensorless observer-based V/Hz control. Decoupling between the
    stator flux and torque channels is used [#Tii2025b]_.

    Parameters
    ----------
    par : BaseInductionMachineControlPars
        Machine model parameters.
    reference_gen : BaseFluxReferenceGenerator
        Flux and torque reference generator, e.g., :class:`FluxReferenceGenerator`.
    alpha_tau : float, optional
        Torque-control bandwidth (rad/s), defaults to 2*pi*20.
    alpha_psi : float, optional
        Flux-control bandwidth (rad/s), defaults to 2*pi*100.
    alpha_f : float, optional
        Bandwidth of the low-pass filter of the torque estimate (rad/s), defaults to
        2*pi*1.
    k_o : Callable[[float, float], complex], optional
        Observer gain as a function of the electrical rotor angular speed (rad/s) and
        the inverse rotor time constant (1/s) at the operating point, defaults to
        ``lambda w_m, alpha: (0.5*alpha + 0.2*abs(w_m))/(alpha - 1j*w_m)``.
    T_s : float, optional
        Sampling period (s), defaults to 250e-6.

    """

    k_comp = 1.5

    def __init__(
        self,
        par: BaseInductionMachineControlPars,
        reference_gen: BaseFluxReferenceGenerator,
        alpha_tau: float = 2 * pi * 20,
        alpha_psi: float = 2 * pi * 100,
        alpha_f: float = 2 * pi * 1,
        k_o: Callable[[float, float], complex] | None = None,
        T_s: float = 250e-6,
    ) -> None:
        self.par = par.gamma_pars()
        self.reference_gen = reference_gen
        self.alpha_tau = alpha_tau
        self.alpha_psi = alpha_psi
        self.alpha_f = alpha_f
        self.k_o = sensorless_k_o if k_o is None else k_o
        self.T_s = T_s
        # Integral action would let the speed deviate from its reference
        self.flux_torque_ctrl = FluxTorqueController(
            par, alpha_tau, alpha_psi, alpha_i=0
        )
        self.observer = FluxObserver(par, self.k_o)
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
        to_rotor_flux_coordinates(ts)
