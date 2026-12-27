"""Current-vector control methods for synchronous machine drives."""

from cmath import exp
from math import pi

from motulator.common.control._base import ControlLaw, TimeSeries, check_sampling_period
from motulator.common.control._controllers import (
    ComplexPIController,
    DiscreteComplexController,
)
from motulator.drive.control._base import (
    BaseCurrentReferenceGenerator,
    Measurements,
    Observer,
)
from motulator.drive.control._common import References
from motulator.drive.control._sm_observers import ObserverOutputs, SpeedFluxObserver
from motulator.drive.utils._parameters import BaseSynchronousMachineControlPars


# %%
def _control_flux_linkages(
    flux_ctrl: ComplexPIController | DiscreteComplexController,
    par: BaseSynchronousMachineControlPars,
    ref: References,
    fbk: ObserverOutputs,
) -> complex:
    """Control the flux linkages corresponding to the currents."""
    if fbk.caught:  # Start from the back-EMF of the caught speed after a flying start
        flux_ctrl.preset(1j * fbk.w_m * fbk.psi_f, fbk.w_c)
    psi_s_ref = complex(par.psi_s_dq(ref.i_s)) - par.psi_f
    psi_s = complex(par.psi_s_dq(fbk.i_s)) - par.psi_f
    return flux_ctrl.compute_output(psi_s_ref, psi_s)


class CurrentController:
    """
    2DOF PI current controller for synchronous machines.

    The currents are mapped to the flux linkages by the flux map, and the flux linkages
    are controlled. The saliency and the magnetic saturation are thus taken into account
    [#Awa2019a]_.

    Parameters
    ----------
    par : BaseSynchronousMachineControlPars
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
        par: BaseSynchronousMachineControlPars,
        alpha_c: float = 2 * pi * 200,
        alpha_i: float | None = None,
    ) -> None:
        self.par = par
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
    Direct discrete-time current controller for synchronous machines.

    The flux linkages are controlled as in :class:`CurrentController`, but the
    controller is designed directly in discrete time [#Awa2019a]_, which allows a higher
    bandwidth compared with the sampling frequency.

    Parameters
    ----------
    par : BaseSynchronousMachineControlPars
        Machine model parameters.
    alpha_c : float, optional
        Current-control bandwidth (rad/s), defaults to 2*pi*200.
    T_s : float, optional
        Sampling period (s) of the controller, used in the design, defaults to 125e-6.

    """

    k_comp = 0.0  # The delays are included in the design

    def __init__(
        self,
        par: BaseSynchronousMachineControlPars,
        alpha_c: float = 2 * pi * 200,
        T_s: float = 125e-6,
    ) -> None:
        self.par = par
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
    Current-vector controller for synchronous machine drives.

    Parameters
    ----------
    par : BaseSynchronousMachineControlPars
        Machine model parameters for the default parts.
    reference_gen : BaseCurrentReferenceGenerator
        Current reference generator, e.g., :class:`ReferenceGenerator`.
    current_ctrl : ControlLaw, optional
        Current controller, defaults to :class:`CurrentController`.
    observer : Observer[ObserverOutputs], optional
        Observer, defaults to a sensorless :class:`SpeedFluxObserver`.
    T_s : float, optional
        Sampling period (s), defaults to 125e-6.

    """

    def __init__(
        self,
        par: BaseSynchronousMachineControlPars,
        reference_gen: BaseCurrentReferenceGenerator,
        current_ctrl: ControlLaw | None = None,
        observer: Observer[ObserverOutputs] | None = None,
        T_s: float = 125e-6,
    ) -> None:
        self.par = par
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
        self, u_c_ab: complex | None, meas: Measurements
    ) -> ObserverOutputs:
        """Get the feedback signals."""
        return self.observer.compute_output(u_c_ab, meas)

    def compute_output(self, tau_M_ref: float, fbk: ObserverOutputs) -> References:
        """Compute references."""
        ref = self.reference_gen.compute_current_ref(tau_M_ref, fbk)
        ref.T_s = self.T_s
        ref.u_s = self.current_ctrl.compute_output(ref, fbk)
        # The delays of the injected voltage are compensated for also if k_comp = 0
        delay = (1.5 - self.k_comp) * ref.T_s
        ref.u_s += exp(1j * delay * fbk.w_c) * fbk.u_sd_inj
        return ref

    def update(self, ref: References, fbk: ObserverOutputs) -> None:
        """Update states."""
        self.observer.update(ref.T_s, fbk)
        self.reference_gen.update(ref, fbk)
        self.current_ctrl.update(ref, fbk)

    def post_process(self, ts: TimeSeries) -> None:
        """Post-process controller time series."""
