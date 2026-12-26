"""Power-synchronization control for grid converters."""

from cmath import exp
from dataclasses import dataclass
from math import pi, sqrt

from motulator.common.control._base import TimeSeries
from motulator.common.utils._utils import wrap
from motulator.grid.control._base import Measurements
from motulator.grid.control._common import CurrentLimiter, References


# %%
@dataclass(kw_only=True)
class PowerSynchronizationFeedbacks:
    """Feedback signals for the control system in synchronous coordinates."""

    i_c: complex  # Converter current
    theta_c: float  # Coordinate system angle
    # Set by the control law
    p_g: float = 0.0  # Active power
    w_c: float = 0.0  # Angular speed of the coordinate system
    # Set by the control system
    u_dc: float = 0.0  # DC-bus voltage
    u_c: complex = 0j  # Average converter voltage of the previous and ongoing periods


@dataclass(kw_only=True)
class PowerSynchronizationControllerCfg:
    """
    Configuration for the reference-feedforward power-synchronization controller.

    Parameters
    ----------
    i_max : float
        Maximum current (A), peak value.
    u_nom : float, optional
        Nominal grid voltage (V), line-to-neutral peak value, defaults to sqrt(2/3)*400.
    w_nom : float, optional
        Nominal grid angular frequency (rad/s), defaults to 2*pi*50.
    R : float, optional
        Total series resistance estimate (Ω), defaults to 0.
    R_a : float | None, optional
        Active resistance (Ω), defaults to `0.25*u_nom/i_max`.
    w_b : float, optional
        Bandwidth (rad/s) of the low-pass filter of the converter current, defaults to
        2*pi*5.
    T_s : float, optional
        Sampling period (s), defaults to 125e-6.

    """

    i_max: float
    u_nom: float = sqrt(2 / 3) * 400
    w_nom: float = 2 * pi * 50
    R: float = 0.0
    R_a: float | None = None
    w_b: float = 2 * pi * 5
    T_s: float = 125e-6


class PowerSynchronizationController:
    """
    Reference-feedforward power-synchronization controller.

    This implements the reference-feedforward power-synchronization control [#Har2020]_.
    Gate blocking is not supported, since the controller synchronizes with the grid
    through the active power.

    Parameters
    ----------
    cfg : PowerSynchronizationControllerCfg
        Configuration object.

    References
    ----------
    .. [#Har2020] Harnefors, Rahman, Hinkkanen, Routimo, "Reference-feedforward
       power-synchronization control," IEEE Trans. Power Electron., 2020,
       https://doi.org/10.1109/TPEL.2020.2970991

    """

    grid_forming = True
    dc_bus_forming = False
    k_comp = 1.5

    def __init__(self, cfg: PowerSynchronizationControllerCfg) -> None:
        self.cfg = cfg
        self.theta_c: float = 0.0
        self.i_c_flt: complex = 0j
        self.current_limiter = CurrentLimiter(cfg.i_max)
        self.R_a = 0.25 * cfg.u_nom / cfg.i_max if cfg.R_a is None else cfg.R_a
        self.k_p_psc = cfg.w_nom * self.R_a / (1.5 * cfg.u_nom**2)
        self.T_s = cfg.T_s

    def get_feedback(
        self, u_c_ab: complex, meas: Measurements
    ) -> PowerSynchronizationFeedbacks:
        """Get the feedback signals."""
        # Transform the measured current into synchronous coordinates
        i_c = exp(-1j * self.theta_c) * meas.i_c_ab
        return PowerSynchronizationFeedbacks(i_c=i_c, theta_c=self.theta_c)

    def compute_output(
        self, p_g_ref: float, v_c_ref: float, fbk: PowerSynchronizationFeedbacks
    ) -> References:
        """Compute references."""
        ref = References(T_s=self.T_s, v_c=v_c_ref, p_g=p_g_ref)

        # Active power, using the realized converter voltage
        p_loss = 1.5 * self.cfg.R * abs(fbk.i_c) ** 2
        fbk.p_g = 1.5 * (fbk.u_c * fbk.i_c.conjugate()).real - p_loss

        # Power droop
        fbk.w_c = self.cfg.w_nom + self.k_p_psc * (ref.p_g - fbk.p_g)

        # Current reference: feedforward from the power reference in the d-axis and the
        # low-pass-filtered current in the q-axis
        ref.i_c = ref.p_g / (1.5 * ref.v_c) + 1j * self.i_c_flt.imag
        ref.i_c = self.current_limiter(ref.i_c)
        ref.p_g = 1.5 * ref.v_c * ref.i_c.real  # Limited reference

        # Voltage reference
        ref.u_c = ref.v_c + self.R_a * (ref.i_c - fbk.i_c) + self.cfg.R * fbk.i_c
        return ref

    def compute_standby_output(self, fbk: PowerSynchronizationFeedbacks) -> References:
        """Raise TypeError, since the controller does not support gate blocking."""
        raise TypeError(f"{type(self).__name__} does not support gate blocking")

    def update(self, ref: References, fbk: PowerSynchronizationFeedbacks) -> None:
        """Update states."""
        self.i_c_flt += ref.T_s * self.cfg.w_b * (fbk.i_c - self.i_c_flt)
        self.theta_c += ref.T_s * fbk.w_c
        self.theta_c = wrap(self.theta_c)

    def post_process(self, ts: TimeSeries) -> None:
        """Keep the time series in the controller coordinates."""
