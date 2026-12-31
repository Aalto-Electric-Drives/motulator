"""Control system for the standstill tests of electric machines."""

from cmath import exp
from dataclasses import dataclass
from math import nan
from typing import Any

from motulator.common.control._base import TimeSeries
from motulator.common.control._pwm import PWM
from motulator.drive.control._base import DriveControlSystem, Measurements
from motulator.drive.control._common import References


# %%
@dataclass(kw_only=True)
class StandstillTestFeedbacks:
    """Feedback signals of the standstill tests."""

    i_s: complex  # Stator current
    u_s_zoh: complex  # Stator voltage averaged over the ongoing sampling period
    theta_c: float  # Angle of the coordinates of the tests
    u_dc: float  # DC-bus voltage
    w_c: float = 0.0  # Angular speed of the coordinate system
    w_M: float = 0.0  # Mechanical angular rotor speed, assumed zero
    # Realized stator voltage (set by the control system), not used here
    u_s: complex = complex(nan, nan)


class StandstillTestController:
    """
    Base class for the controllers of the standstill tests.

    The tests are run in coordinates at a fixed angle in stationary coordinates. A
    subclass implements `compute_output` and, if it has states, `update`.

    Parameters
    ----------
    theta : float
        Angle (rad) of the coordinates of the tests in stationary coordinates.
    T_s : float
        Sampling period (s).

    """

    k_comp: float = 0.0  # The coordinates do not rotate

    def __init__(self, theta: float, T_s: float) -> None:
        self.theta = theta
        self.T_s = T_s

    def compute_output(self, fbk: StandstillTestFeedbacks) -> References:
        """Compute the references."""
        raise NotImplementedError

    def update(self, ref: Any, fbk: StandstillTestFeedbacks) -> None:
        """Update the states, none by default."""

    def post_process(self, ts: TimeSeries) -> None:
        """Post-process the controller time series, not needed here."""


# %%
class StandstillTestControlSystem(DriveControlSystem[StandstillTestController]):
    """
    Control system for the standstill tests.

    The measured current and the realized voltage are transformed to the coordinates of
    the tests, see `StandstillTestController`. Gate blocking is not supported.

    Parameters
    ----------
    inner_ctrl : StandstillTestController
        Controller of the tests, e.g., `PulseTestController` or
        `SingleAxisTestController`.
    pwm : ~motulator.common.control.PWM, optional
        Pulse-width modulator, defaults to `PWM()`.

    """

    def __init__(
        self, inner_ctrl: StandstillTestController, pwm: PWM | None = None
    ) -> None:
        super().__init__(inner_ctrl, pwm if pwm is not None else PWM())

    def _get_inner_feedback(
        self, u_s_ab: complex | None, meas: Measurements
    ) -> StandstillTestFeedbacks:
        if u_s_ab is None:
            raise TypeError(f"{type(self).__name__} does not support gate blocking")
        theta = self.inner_ctrl.theta
        return StandstillTestFeedbacks(
            i_s=exp(-1j * theta) * meas.i_s_ab,
            u_s_zoh=exp(-1j * theta) * u_s_ab,
            theta_c=theta,
            u_dc=meas.u_dc,
        )

    def _compute_inner_output(self, fbk: Any) -> References:
        return self.inner_ctrl.compute_output(fbk)
