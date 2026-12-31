"""Power-synchronization control for grid converters."""

from cmath import exp
from dataclasses import dataclass
from math import nan, pi, sqrt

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
    u_dc: float  # DC-bus voltage
    # Set by the control law
    p_g: float = nan  # Active power
    w_c: float = nan  # Angular speed of the coordinate system
    # Realized converter voltage for the control laws (set by the control system)
    u_c: complex = complex(nan, nan)


class PowerSynchronizationController:
    """
    Reference-feedforward power-synchronization controller.

    This implements the reference-feedforward power-synchronization control [#Har2020]_.
    Gate blocking is not supported, since the controller synchronizes with the grid
    through the active power.

    Parameters
    ----------
    i_max : float
        Maximum current (A), peak value.
    R : float, optional
        Total series resistance estimate (Ω), defaults to 0.
    u_nom : float, optional
        Nominal grid voltage (V), line-to-neutral peak value, defaults to sqrt(2/3)*400.
    w_nom : float, optional
        Nominal grid angular frequency (rad/s), defaults to 2*pi*50.
    R_a : float | None, optional
        Active resistance (Ω), defaults to `0.25*u_nom/i_max`.
    w_b : float, optional
        Bandwidth (rad/s) of the low-pass filter of the converter current, defaults to
        2*pi*5.
    T_s : float, optional
        Sampling period (s), defaults to 125e-6.

    References
    ----------
    .. [#Har2020] Harnefors, Rahman, Hinkkanen, Routimo, "Reference-feedforward
       power-synchronization control," IEEE Trans. Power Electron., 2020,
       https://doi.org/10.1109/TPEL.2020.2970991

    """

    grid_forming = True
    dc_bus_forming = False
    k_comp = 1.5

    def __init__(
        self,
        i_max: float,
        R: float = 0.0,
        u_nom: float = sqrt(2 / 3) * 400,
        w_nom: float = 2 * pi * 50,
        R_a: float | None = None,
        w_b: float = 2 * pi * 5,
        T_s: float = 125e-6,
    ) -> None:
        self.i_max = i_max
        self.R = R
        self.u_nom = u_nom
        self.w_nom = w_nom
        self.R_a = 0.25 * u_nom / i_max if R_a is None else R_a
        self.w_b = w_b
        self.T_s = T_s
        self.current_limiter = CurrentLimiter(i_max)
        self.k_p_psc = w_nom * self.R_a / (1.5 * u_nom**2)
        # States
        self.theta_c: float = 0.0
        self.i_c_flt: complex = 0j

    def get_feedback(
        self, u_c_ab: complex | None, meas: Measurements
    ) -> PowerSynchronizationFeedbacks:
        """Get the feedback signals."""
        # Transform the measured current into synchronous coordinates
        i_c = exp(-1j * self.theta_c) * meas.i_c_ab
        return PowerSynchronizationFeedbacks(
            i_c=i_c, theta_c=self.theta_c, u_dc=meas.u_dc
        )

    def compute_output(
        self, p_g_ref: float, v_c_ref: float, fbk: PowerSynchronizationFeedbacks
    ) -> References:
        """Compute references."""
        ref = References(T_s=self.T_s, v_c=v_c_ref, p_g=p_g_ref)

        # Active power, using the realized converter voltage
        p_loss = 1.5 * self.R * abs(fbk.i_c) ** 2
        fbk.p_g = 1.5 * (fbk.u_c * fbk.i_c.conjugate()).real - p_loss

        # Power droop
        fbk.w_c = self.w_nom + self.k_p_psc * (ref.p_g - fbk.p_g)

        # Current reference: feedforward from the power reference in the d-axis and the
        # low-pass-filtered current in the q-axis
        ref.i_c = ref.p_g / (1.5 * ref.v_c) + 1j * self.i_c_flt.imag
        ref.i_c = self.current_limiter(ref.i_c)
        ref.p_g = 1.5 * ref.v_c * ref.i_c.real  # Limited reference

        # Voltage reference
        ref.u_c = ref.v_c + self.R_a * (ref.i_c - fbk.i_c) + self.R * fbk.i_c
        return ref

    def compute_standby_output(self, fbk: PowerSynchronizationFeedbacks) -> References:
        """Raise TypeError, since the controller does not support gate blocking."""
        raise TypeError(f"{type(self).__name__} does not support gate blocking")

    def update(self, ref: References, fbk: PowerSynchronizationFeedbacks) -> None:
        """Update states."""
        self.i_c_flt += ref.T_s * self.w_b * (fbk.i_c - self.i_c_flt)
        self.theta_c += ref.T_s * fbk.w_c
        self.theta_c = wrap(self.theta_c)

    def post_process(self, ts: TimeSeries) -> None:
        """Keep the time series in the controller coordinates."""
