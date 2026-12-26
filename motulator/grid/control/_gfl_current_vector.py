"""Grid-following control methods."""

from cmath import exp
from dataclasses import dataclass
from math import copysign, pi, sqrt

from motulator.common.control._base import TimeSeries
from motulator.common.control._controllers import ComplexPIController
from motulator.common.utils._utils import wrap
from motulator.grid.control._base import Measurements, Observer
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
class CurrentController(ComplexPIController):
    """
    2DOF PI current controller for grid converters.

    The gains are selected such that the reference tracking has first-order dynamics
    with the bandwidth `alpha_c` if the inductance `L` is accurate.

    Parameters
    ----------
    L : float
        Inductance (H).
    alpha_c : float
        Current-control bandwidth (rad/s).
    alpha_i : float, optional
        Integral-action bandwidth (rad/s), defaults to `alpha_c`.

    """

    def __init__(self, L: float, alpha_c: float, alpha_i: float | None = None) -> None:
        alpha_i = alpha_c if alpha_i is None else alpha_i
        k_t = alpha_c * L
        k_i = alpha_c * alpha_i * L
        k_p = (alpha_c + alpha_i) * L
        super().__init__(k_p, k_i, k_t)


# %%
@dataclass(kw_only=True)
class CurrentVectorControllerCfg:
    """
    Configuration for current-vector grid-following controller.

    Parameters
    ----------
    i_max : float
        Maximum current (A), peak value.
    L : float
        Filter inductance (H).
    alpha_c : float, optional
        Current-control bandwidth (rad/s), defaults to 2*pi*400.
    alpha_i : float | None, optional
        Integral-action bandwidth (rad/s), defaults to `alpha_c`.
    T_s : float, optional
        Sampling period (s), defaults to 125e-6.

    """

    i_max: float
    L: float
    alpha_c: float = 2 * pi * 400
    alpha_i: float | None = None
    T_s: float = 125e-6


class CurrentVectorController:
    """
    Current-vector grid-following controller.

    Parameters
    ----------
    cfg : CurrentVectorControllerCfg
        Configuration parameters.
    observer : Observer[ObserverOutputs], optional
        Observer, defaults to `PLL()`.

    """

    grid_forming = False
    dc_bus_forming = False
    k_comp = 1.5

    def __init__(
        self,
        cfg: CurrentVectorControllerCfg,
        observer: Observer[ObserverOutputs] | None = None,
    ) -> None:
        self.cfg = cfg
        self.current_ctrl = CurrentController(cfg.L, cfg.alpha_c, cfg.alpha_i)
        self.observer: Observer[ObserverOutputs] = (
            PLL() if observer is None else observer
        )
        self.current_limiter = CurrentLimiter(cfg.i_max)
        self.T_s = cfg.T_s

    def get_feedback(self, u_c_ab: complex, meas: Measurements) -> ObserverOutputs:
        """Get the feedback signals."""
        return self.observer.compute_output(u_c_ab, meas)

    def compute_output(
        self, p_g_ref: float, q_g_ref: float, fbk: ObserverOutputs
    ) -> References:
        """Compute references."""
        ref = References(T_s=self.T_s, p_g=p_g_ref, q_g=q_g_ref)

        # Compute the reference current, with the voltage bounded away from zero
        u_g = copysign(max(abs(fbk.u_g), 1e-6), fbk.u_g)
        ref.i_c = (ref.p_g - 1j * ref.q_g) / (1.5 * u_g)
        ref.i_c = self.current_limiter(ref.i_c)
        # Power references corresponding to the limited current, which are also used for
        # the anti-windup of the DC-bus voltage controller
        s_g_ref = 1.5 * fbk.u_g * ref.i_c.conjugate()
        ref.p_g, ref.q_g = s_g_ref.real, s_g_ref.imag

        # Compute the reference voltage
        ref.u_c = self.current_ctrl.compute_output(ref.i_c, fbk.i_c, fbk.u_g)
        return ref

    def compute_standby_output(self, fbk: ObserverOutputs) -> References:
        """Compute references while the gates are blocked."""
        # The current controller tracks the measured current and voltage
        ref = References(T_s=self.T_s, i_c=fbk.i_c)
        ref.u_c = self.current_ctrl.compute_output(ref.i_c, fbk.i_c, fbk.u_g)
        return ref

    def update(self, ref: References, fbk: ObserverOutputs) -> None:
        """Update states."""
        self.observer.update(ref.T_s, fbk)
        self.current_ctrl.update(ref.T_s, fbk.u_c, fbk.w_c)

    def post_process(self, ts: TimeSeries) -> None:
        """Keep the time series in the controller coordinates."""
