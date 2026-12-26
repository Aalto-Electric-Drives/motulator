"""Open-loop V/Hz control of induction machine drives."""

from cmath import exp
from collections.abc import Callable
from dataclasses import dataclass

from motulator.common.control._base import TimeSeries
from motulator.common.utils._utils import wrap
from motulator.drive.control._base import Measurements
from motulator.drive.control._common import References


# %%
@dataclass(kw_only=True)
class OpenLoopVHzFeedbacks:
    """Feedback signals of the open-loop V/Hz controller."""

    i_s: complex  # Stator current
    u_s_zoh: complex  # Stator voltage averaged over the ongoing sampling period
    w_M: float  # Rate-limited speed reference (mechanical rad/s)
    w_s: float  # Stator angular frequency
    w_c: float  # Angular speed of the coordinate system
    theta_c: float  # Coordinate system angle
    # Set by the control system
    u_dc: float = 0.0  # DC-bus voltage
    u_s: complex = 0j  # Stator voltage averaged over the previous and ongoing periods


# %%
class OpenLoopVHzController:
    """
    Open-loop V/Hz controller for induction machine drives.

    The stator voltage reference, in coordinates rotating at the stator angular
    frequency ``w_s = n_p*w_M_ref``, is given by a V/Hz curve `u_s_ref` as a function of
    `w_s`, where `w_M_ref` is the rate-limited speed reference. The slip is not
    compensated for.

    Parameters
    ----------
    n_p : int
        Number of pole pairs.
    u_s_ref : Callable[[float], complex]
        V/Hz curve, i.e., the stator voltage reference (V) as a function of the stator
        angular frequency (rad/s).
    T_s : float, optional
        Sampling period (s), defaults to 250e-6.

    """

    k_comp = 1.5

    def __init__(
        self, n_p: int, u_s_ref: Callable[[float], complex], T_s: float = 250e-6
    ) -> None:
        self.n_p = n_p
        self.u_s_ref = u_s_ref
        self.T_s = T_s
        self.theta_c: float = 0.0  # Angle of the coordinate system

    def get_feedback(
        self, u_c_ab: complex | None, meas: Measurements, w_M_ref: float
    ) -> OpenLoopVHzFeedbacks:
        """Get the feedback signals, `u_c_ab` None if unknown (blocked gates)."""
        w_s = self.n_p * w_M_ref
        return OpenLoopVHzFeedbacks(
            i_s=exp(-1j * self.theta_c) * meas.i_c_ab,
            u_s_zoh=0j if u_c_ab is None else exp(-1j * self.theta_c) * u_c_ab,
            w_M=w_M_ref,
            w_s=w_s,
            w_c=w_s,
            theta_c=self.theta_c,
        )

    def compute_output(self, fbk: OpenLoopVHzFeedbacks) -> References:
        """Compute references."""
        return References(T_s=self.T_s, u_s=self.u_s_ref(fbk.w_s))

    def compute_standby_output(self, fbk: OpenLoopVHzFeedbacks) -> References:
        """Compute references while the gates are blocked."""
        return self.compute_output(fbk)

    def update(self, ref: References, fbk: OpenLoopVHzFeedbacks) -> None:
        """Update the angle of the coordinate system."""
        self.theta_c = wrap(self.theta_c + ref.T_s * fbk.w_c)

    def post_process(self, ts: TimeSeries) -> None:
        """Keep the time series in the controller coordinates."""
