"""Grid-following control methods."""

from cmath import exp
from dataclasses import dataclass
from math import copysign, pi, sqrt

from motulator.common.control._base import ControlLaw, TimeSeries, check_sampling_period
from motulator.common.control._controllers import ComplexPIController
from motulator.common.utils._utils import wrap
from motulator.grid.control._base import (
    BaseCurrentReferenceGenerator,
    Measurements,
    Observer,
)
from motulator.grid.control._common import CurrentLimiter, References


# %%
@dataclass(kw_only=True)
class ObserverOutputs:
    """Feedback signals for the control system in estimated PCC voltage coordinates."""

    i_c: complex  # Converter current
    u_g: float  # Filtered PCC voltage
    p_g: float  # Active power
    q_g: float  # Reactive power
    w_g: float  # Grid angular frequency estimate
    w_c: float  # Angular speed of the coordinate system
    theta_c: float  # Coordinate system angle
    u_g_meas: complex = 0j  # Measured PCC voltage
    eps: float = 0.0  # Error signal
    # Set by the control system
    u_dc: float = 0.0  # DC-bus voltage
    u_c: complex = 0j  # Average converter voltage of the previous and ongoing periods


class PLL:
    """
    Phase-locked loop including the PCC voltage filtering.

    The PLL operates in the estimated PCC voltage coordinates. It also low-pass filters
    the d component of the measured PCC voltage, which equals the voltage magnitude when
    the PLL is locked, with the bandwidth `2*alpha_pll`.

    Parameters
    ----------
    u_nom : float, optional
        Nominal grid voltage (V), line-to-neutral peak value, defaults to sqrt(2/3)*400.
    w_nom : float, optional
        Nominal grid angular frequency (rad/s), defaults to 2*pi*50.
    alpha_pll : float, optional
        PLL frequency-tracking bandwidth (rad/s), defaults to 2*pi*20.

    """

    def __init__(
        self,
        u_nom: float = sqrt(2 / 3) * 400,
        w_nom: float = 2 * pi * 50,
        alpha_pll: float = 2 * pi * 20,
    ) -> None:
        self.u_nom = u_nom
        self.w_nom = w_nom
        self.alpha_pll = alpha_pll
        self.k_p = 2 * alpha_pll
        self.k_i = alpha_pll**2
        # States
        self.u_g: float = u_nom
        self.w_g: float = w_nom
        self.theta_c: float = 0.0

    def compute_output(self, u_c_ab: complex, meas: Measurements) -> ObserverOutputs:
        """
        Compute the feedback signals for the control system.

        Parameters
        ----------
        u_c_ab : complex
            Converter voltage (V) in stationary coordinates, not used.
        meas : Measurements
            Measured signals.

        Returns
        -------
        out : ObserverOutputs
            Feedback signals for the control system.

        """
        # Coordinate transformations
        i_c = exp(-1j * self.theta_c) * meas.i_c_ab
        u_g_meas = exp(-1j * self.theta_c) * meas.u_g_ab

        # Error signal
        eps = u_g_meas.imag / self.u_g if self.u_g > 0.0 else 0.0

        # Complex power
        s_g = 1.5 * self.u_g * i_c.conjugate()

        return ObserverOutputs(
            i_c=i_c,
            u_g=self.u_g,
            p_g=s_g.real,
            q_g=s_g.imag,
            w_g=self.w_g,
            w_c=self.w_g + self.k_p * eps,
            theta_c=self.theta_c,
            u_g_meas=u_g_meas,
            eps=eps,
        )

    def update(self, T_s: float, out: ObserverOutputs) -> None:
        """Update the states."""
        self.theta_c = wrap(self.theta_c + T_s * out.w_c)
        self.w_g += T_s * self.k_i * out.eps
        self.u_g += T_s * self.k_p * (out.u_g_meas.real - self.u_g)


# %%
class CurrentReferenceGenerator:
    """
    Current reference generator for grid-following control.

    The current reference is computed from the power references and the PCC voltage, and
    its magnitude is limited.

    Parameters
    ----------
    i_max : float
        Maximum current (A), peak value.

    """

    def __init__(self, i_max: float) -> None:
        self.i_max = i_max
        self.current_limiter = CurrentLimiter(i_max)

    def compute_current_ref(
        self, p_g_ref: float, q_g_ref: float, fbk: ObserverOutputs
    ) -> References:
        """
        Compute the current reference.

        Parameters
        ----------
        p_g_ref : float
            Active-power reference (W).
        q_g_ref : float
            Reactive-power reference (VAr).
        fbk : ObserverOutputs
            Feedback signals.

        Returns
        -------
        References
            Reference signals with the converter current reference `i_c` in the
            controller coordinates and the limited power references `p_g` and `q_g`.

        """
        # Reference current, with the voltage bounded away from zero
        u_g = copysign(max(abs(fbk.u_g), 1e-6), fbk.u_g)
        i_c_ref = self.current_limiter((p_g_ref - 1j * q_g_ref) / (1.5 * u_g))
        # Power references corresponding to the limited current, which are also used for
        # the anti-windup of the DC-bus voltage controller
        s_g_ref = 1.5 * fbk.u_g * i_c_ref.conjugate()
        return References(p_g=s_g_ref.real, q_g=s_g_ref.imag, i_c=i_c_ref)

    def update(self, ref: References, fbk: ObserverOutputs) -> None:
        """No states to update."""


# %%
class CurrentController:
    """
    2DOF PI current controller for grid converters.

    The gains are selected such that the reference tracking has first-order dynamics
    with the bandwidth `alpha_c` if the inductance `L` is accurate. The PCC voltage is
    used as the feedforward signal.

    Parameters
    ----------
    L : float
        Inductance (H).
    alpha_c : float, optional
        Current-control bandwidth (rad/s), defaults to 2*pi*400.
    alpha_i : float, optional
        Integral-action bandwidth (rad/s), defaults to `alpha_c`.

    """

    k_comp = 1.5

    def __init__(
        self, L: float, alpha_c: float = 2 * pi * 400, alpha_i: float | None = None
    ) -> None:
        alpha_i = alpha_c if alpha_i is None else alpha_i
        self.L, self.alpha_c, self.alpha_i = L, alpha_c, alpha_i
        self.pi_ctrl = ComplexPIController(
            k_p=(alpha_c + alpha_i) * L, k_i=alpha_c * alpha_i * L, k_t=alpha_c * L
        )

    def compute_output(self, ref: References, fbk: ObserverOutputs) -> complex:
        """Compute the voltage reference from the current reference."""
        return self.pi_ctrl.compute_output(ref.i_c, fbk.i_c, fbk.u_g)

    def update(self, ref: References, fbk: ObserverOutputs) -> None:
        """Update the states."""
        self.pi_ctrl.update(ref.T_s, fbk.u_c, fbk.w_c)


# %%
class CurrentVectorController:
    """
    Current-vector grid-following controller.

    Parameters
    ----------
    reference_gen : BaseCurrentReferenceGenerator
        Current reference generator, e.g., :class:`CurrentReferenceGenerator`.
    current_ctrl : ControlLaw
        Current controller, e.g., :class:`CurrentController`.
    observer : Observer[ObserverOutputs], optional
        Observer, defaults to `PLL()`.
    T_s : float, optional
        Sampling period (s), defaults to 125e-6.

    """

    grid_forming = False
    dc_bus_forming = False

    def __init__(
        self,
        reference_gen: BaseCurrentReferenceGenerator,
        current_ctrl: ControlLaw,
        observer: Observer[ObserverOutputs] | None = None,
        T_s: float = 125e-6,
    ) -> None:
        self.reference_gen = reference_gen
        self.current_ctrl = current_ctrl
        self.observer: Observer[ObserverOutputs] = (
            PLL() if observer is None else observer
        )
        self.T_s = T_s
        check_sampling_period(T_s, current_ctrl, self.observer)

    @property
    def k_comp(self) -> float:
        """Angle-advance factor of the current controller."""
        return self.current_ctrl.k_comp

    def get_feedback(self, u_c_ab: complex, meas: Measurements) -> ObserverOutputs:
        """Get the feedback signals."""
        return self.observer.compute_output(u_c_ab, meas)

    def compute_output(
        self, p_g_ref: float, q_g_ref: float, fbk: ObserverOutputs
    ) -> References:
        """Compute references."""
        ref = self.reference_gen.compute_current_ref(p_g_ref, q_g_ref, fbk)
        ref.T_s = self.T_s
        ref.u_c = self.current_ctrl.compute_output(ref, fbk)
        return ref

    def compute_standby_output(self, fbk: ObserverOutputs) -> References:
        """Compute references for zero power while the gates are blocked."""
        return self.compute_output(0.0, 0.0, fbk)

    def update(self, ref: References, fbk: ObserverOutputs) -> None:
        """Update states."""
        self.observer.update(ref.T_s, fbk)
        self.reference_gen.update(ref, fbk)
        self.current_ctrl.update(ref, fbk)

    def post_process(self, ts: TimeSeries) -> None:
        """Keep the time series in the controller coordinates."""
