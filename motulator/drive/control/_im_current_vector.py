"""Current-vector control methods for induction machine drives."""

from math import pi, sqrt

from motulator.common.control._base import ControlLaw, TimeSeries, check_sampling_period
from motulator.common.control._controllers import (
    ComplexPIController,
    DiscreteComplexController,
)
from motulator.common.utils._utils import clip, get_value
from motulator.drive.control._base import (
    BaseCurrentReferenceGenerator,
    Measurements,
    Observer,
)
from motulator.drive.control._common import References
from motulator.drive.control._im_observers import (
    ObserverOutputs,
    SpeedFluxObserver,
    to_rotor_flux_coordinates,
)
from motulator.drive.utils._parameters import (
    BaseInductionMachineControlPars,
    InductionMachinePars,
    inv_gamma_pars,
)


# %%
class CurrentReferenceGenerator:
    """
    Current reference generator for induction machines.

    The d component `i_sd_ref` of the current reference sets the magnetization and the
    q component `i_sq_ref` the torque. The components are in the coordinates of the
    inverse-Γ rotor flux linkage ``psi_R = psi_s - L_sgm*i_s`` at the operating point,
    where the torque is ``3/2*n_p*abs(psi_R)*i_sq`` with the q component `i_sq` of the
    stator current. In the base-speed region, `i_sd_ref` is the stator current at no
    load at the nominal stator flux. In field weakening::

        i_sd_ref = (k_fw/s)*(u_s_max - abs(u_s_ref))

    where `1/s` refers to integration, ``u_s_max = k_u*u_dc/sqrt(3)`` is the maximum
    stator voltage in the linear modulation region, `u_s_ref` is the (unlimited) stator
    voltage reference, and `k_fw` is the field-weakening gain. The field-weakening
    method and its tuning correspond roughly to [#Hin2006]_. The q component is limited
    by the maximum stator current and the breakdown torque.

    Parameters
    ----------
    par : BaseInductionMachineControlPars
        Machine model parameters.
    psi_s_nom : float
        Nominal stator flux linkage (Vs).
    i_s_max : float
        Maximum stator current (A), at least the magnetizing current at `psi_s_nom`.
    w_s_nom : float, optional
        Nominal stator angular frequency (rad/s), defaults to 2*pi*50.
    k_u : float, optional
        Voltage utilization factor, defaults to 0.95.
    k_fw : float, optional
        Field-weakening gain (1/H), defaults to ``2*R_R/(w_s_nom*L_sgm**2)`` with the
        inverse-Γ model parameters at the operating point.

    References
    ----------
    .. [#Hin2006] Hinkkanen, Luomi, "Braking scheme for vector-controlled induction
       motor drives equipped with diode rectifier without braking resistor," IEEE Trans.
       Ind. Appl., 2006, https://doi.org/10.1109/TIA.2006.880852

    """

    def __init__(
        self,
        par: BaseInductionMachineControlPars,
        psi_s_nom: float,
        i_s_max: float,
        w_s_nom: float = 2 * pi * 50,
        k_u: float = 0.95,
        k_fw: float | None = None,
    ) -> None:
        self.par = par.gamma_pars()
        self._cage = self.par.cage  # Read once, since the property builds the impedance
        self.psi_s_nom = psi_s_nom
        self.i_s_max = i_s_max
        self.w_s_nom = w_s_nom
        self.k_u = k_u
        self.k_fw = k_fw
        self.i_sd_nom = psi_s_nom / get_value(self.par.L_s, psi_s_nom)
        if i_s_max < self.i_sd_nom:
            raise ValueError(
                "i_s_max is less than the magnetizing current at psi_s_nom"
            )
        self.i_sd_ref = self.i_sd_nom  # Integral state
        self._k_fw = 0.0  # Field-weakening gain at the operating point

    def compute_current_ref(self, tau_M_ref: float, fbk: ObserverOutputs) -> References:
        """
        Compute the current reference.

        Parameters
        ----------
        tau_M_ref : float
            Torque reference (Nm).
        fbk : ObserverOutputs
            Feedback signals.

        Returns
        -------
        References
            Reference signals with the stator current reference `i_s` in the controller
            coordinates and the limited torque reference `tau_M`.

        """
        op_par = inv_gamma_pars(self.par, self._cage, abs(fbk.psi_s))
        # Rotor flux of the inverse-Γ model and its direction
        psi_R_vec = fbk.psi_s - op_par.L_sgm * fbk.i_s
        psi_r = abs(fbk.psi_r)
        if (psi_R_vec * fbk.psi_r.conjugate()).real > 0:
            psi_R = abs(psi_R_vec)
            e_R = psi_R_vec / psi_R
        else:
            # The stator flux is still below the flux of the leakage inductance
            psi_R = 0.0
            e_R = fbk.psi_r / psi_r if psi_r > 0 else 1.0
        k_fw = 2 * op_par.R_R / (self.w_s_nom * op_par.L_sgm**2)
        self._k_fw = k_fw if self.k_fw is None else self.k_fw

        # Limits of the q component: the maximum current, with priority given to the d
        # component, and the breakdown torque
        i_sq_max_current = sqrt(self.i_s_max**2 - self.i_sd_ref**2)
        i_sq_max_breakdown = max(psi_R / op_par.L_sgm + self.i_sd_ref, 0.0)
        i_sq_max = min(i_sq_max_current, i_sq_max_breakdown)
        i_sq_ref = tau_M_ref / (1.5 * op_par.n_p * psi_R) if psi_R > 0 else 0
        i_sq_ref = clip(i_sq_ref, -i_sq_max, i_sq_max)
        return References(
            # Limited torque (for the speed controller)
            tau_M=1.5 * op_par.n_p * psi_R * i_sq_ref,
            i_s=e_R * (self.i_sd_ref + 1j * i_sq_ref),
        )

    def update(self, ref: References, fbk: ObserverOutputs) -> None:
        """Update the field weakening based on the unlimited voltage reference."""
        u_s_max = self.k_u * fbk.u_dc / sqrt(3)
        self.i_sd_ref += ref.T_s * self._k_fw * (u_s_max - abs(ref.u_s))
        self.i_sd_ref = clip(self.i_sd_ref, -self.i_s_max, self.i_sd_nom)


# %%
def _control_flux_linkages(
    flux_ctrl: ComplexPIController | DiscreteComplexController,
    par: InductionMachinePars,
    ref: References,
    fbk: ObserverOutputs,
) -> complex:
    """Control the stator flux linkages corresponding to the currents."""
    # Map the currents to the stator flux linkages relative to zero current
    psi_ref, psi_0 = (par.psi_s(i_s, fbk.psi_r) for i_s in (ref.i_s, 0j))
    return flux_ctrl.compute_output(psi_ref - psi_0, fbk.psi_s - psi_0)


class CurrentController:
    """
    2DOF PI current controller for induction machines.

    The currents are mapped at the rotor flux estimate to the stator flux linkages
    relative to that at zero current, which are controlled. The magnetic saturation is
    thus taken into account as in [#Awa2019a]_, see :doc:`/control/drive/current_ctrl`.

    Parameters
    ----------
    par : BaseInductionMachineControlPars
        Machine model parameters.
    alpha_c : float, optional
        Current-control bandwidth (rad/s), defaults to 2*pi*200.
    alpha_i : float, optional
        Integral-action bandwidth (rad/s), defaults to `alpha_c`.

    References
    ----------
    .. [#Awa2019a] Awan, Saarakkala, Hinkkanen, "Flux-linkage-based current control of
       saturated synchronous motors," IEEE Trans. Ind. Appl., 2019,
       https://doi.org/10.1109/TIA.2019.2919258

    """

    k_comp = 1.5

    def __init__(
        self,
        par: BaseInductionMachineControlPars,
        alpha_c: float = 2 * pi * 200,
        alpha_i: float | None = None,
    ) -> None:
        self.par = par.gamma_pars()
        alpha_i = alpha_c if alpha_i is None else alpha_i
        self.alpha_c, self.alpha_i = alpha_c, alpha_i
        self.flux_ctrl = ComplexPIController(
            k_p=alpha_c + alpha_i, k_i=alpha_c * alpha_i, k_t=alpha_c
        )

    def compute_output(self, ref: References, fbk: ObserverOutputs) -> complex:
        """Compute the voltage reference from the current reference."""
        return _control_flux_linkages(self.flux_ctrl, self.par, ref, fbk)

    def update(self, ref: References, fbk: ObserverOutputs) -> None:
        """Update the states."""
        self.flux_ctrl.update(ref.T_s, fbk.u_s, fbk.w_c)


class DiscreteCurrentController:
    """
    Direct discrete-time current controller for induction machines.

    The flux linkages are controlled as in :class:`CurrentController`, but the
    controller is designed directly in discrete time [#Awa2019a]_, which allows a higher
    bandwidth compared with the sampling frequency.

    Parameters
    ----------
    par : BaseInductionMachineControlPars
        Machine model parameters.
    alpha_c : float, optional
        Current-control bandwidth (rad/s), defaults to 2*pi*200.
    T_s : float, optional
        Sampling period (s) of the controller, used in the design, defaults to 125e-6.

    """

    k_comp = 0.0  # The delays are included in the design

    def __init__(
        self,
        par: BaseInductionMachineControlPars,
        alpha_c: float = 2 * pi * 200,
        T_s: float = 125e-6,
    ) -> None:
        self.par = par.gamma_pars()
        self.alpha_c = alpha_c
        self.T_s = T_s
        self.flux_ctrl = DiscreteComplexController(alpha_c, T_s)

    def compute_output(self, ref: References, fbk: ObserverOutputs) -> complex:
        """Compute the voltage reference from the current reference."""
        return _control_flux_linkages(self.flux_ctrl, self.par, ref, fbk)

    def update(self, ref: References, fbk: ObserverOutputs) -> None:
        """Update the states."""
        # With blocked gates, the open-circuit voltage of the observer is the realized
        # voltage
        u_s = ref.u_s_lim if ref.enabled else fbk.u_s
        self.flux_ctrl.update(ref.T_s, u_s, fbk.w_c)


# %%
class CurrentVectorController:
    """
    Current-vector controller for induction machine drives.

    Parameters
    ----------
    par : BaseInductionMachineControlPars
        Machine model parameters for the default parts.
    reference_gen : BaseCurrentReferenceGenerator
        Current reference generator, e.g., :class:`CurrentReferenceGenerator`.
    current_ctrl : ControlLaw, optional
        Current controller, defaults to :class:`CurrentController`.
    observer : Observer[ObserverOutputs], optional
        Observer, defaults to a sensorless :class:`SpeedFluxObserver`.
    T_s : float, optional
        Sampling period (s), defaults to 125e-6.

    """

    def __init__(
        self,
        par: BaseInductionMachineControlPars,
        reference_gen: BaseCurrentReferenceGenerator,
        current_ctrl: ControlLaw | None = None,
        observer: Observer[ObserverOutputs] | None = None,
        T_s: float = 125e-6,
    ) -> None:
        self.par = par.gamma_pars()
        self.reference_gen = reference_gen
        self.current_ctrl: ControlLaw = (
            CurrentController(par) if current_ctrl is None else current_ctrl
        )
        self.observer: Observer[ObserverOutputs] = (
            SpeedFluxObserver(par, T_s=T_s) if observer is None else observer
        )
        self.T_s = T_s
        check_sampling_period(T_s, self.current_ctrl, self.observer)

    @property
    def sensorless(self) -> bool:
        """True if the rotor speed and angle are estimated instead of measured."""
        return self.observer.sensorless

    @property
    def k_comp(self) -> float:
        """Angle-advance factor of the current controller."""
        return self.current_ctrl.k_comp

    def get_feedback(
        self, u_s_ab: complex | None, meas: Measurements
    ) -> ObserverOutputs:
        """Get the feedback signals."""
        return self.observer.compute_output(u_s_ab, meas)

    def compute_output(self, tau_M_ref: float, fbk: ObserverOutputs) -> References:
        """Compute references."""
        ref = self.reference_gen.compute_current_ref(tau_M_ref, fbk)
        ref.T_s = self.T_s
        ref.u_s = self.current_ctrl.compute_output(ref, fbk)
        return ref

    def update(self, ref: References, fbk: ObserverOutputs) -> None:
        """Update states."""
        self.observer.update(ref.T_s, fbk)
        self.reference_gen.update(ref, fbk)
        self.current_ctrl.update(ref, fbk)

    def post_process(self, ts: TimeSeries) -> None:
        """Post-process controller time series."""
        to_rotor_flux_coordinates(ts)
