"""Base control systems for machine drives."""

from cmath import exp
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from math import inf, nan
from typing import Any, Protocol

from motulator.common.control._base import (
    ConverterControlSystem,
    ConverterFeedbacks,
    InnerController,
)
from motulator.common.control._controllers import PIController, RateLimiter
from motulator.common.control._pwm import PWM
from motulator.common.utils._utils import abc2complex, get_value, wrap
from motulator.drive.control._common import References, SpeedController
from motulator.drive.model._drive import Drive


# %%
class Feedbacks(ConverterFeedbacks, Protocol):
    """Required fields of the feedback signals."""

    w_M: float  # Mechanical angular speed
    u_s: complex  # Stator voltage (controller coordinates) for the control laws
    u_s_zoh: complex  # Stator voltage (controller coordinates) for the observers


@dataclass
class ExternalReferences:
    """External reference signals."""

    w_M: float | Callable[[float], float] | None = None
    tau_M: float | Callable[[float], float] | None = None


@dataclass
class Measurements:
    """Measured signals."""

    i_s_ab: complex  # Stator current in stator coordinates
    u_dc: float
    w_M: float | None = None
    theta_M: float | None = None  # Mechanical angular position


# %%
class Observer[Out](Protocol):
    """
    Interface of the observers of the vector controllers.

    The type parameter is the type of the output signals, which is `ObserverOutputs` of
    the machine type or its subclass. At every sampling instant, `compute_output` is
    called before the control law and `update` after it. An observer has states, so
    every controller needs its own. An observer designed for a sampling period has it as
    the attribute `T_s`, which must equal that of the controller.

    """

    @property
    def sensorless(self) -> bool:
        """True if the rotor speed and angle are estimated instead of measured."""
        ...

    def compute_output(self, u_s_ab: complex | None, meas: Measurements) -> Out:
        """
        Compute the feedback signals for the control system.

        Parameters
        ----------
        u_s_ab : complex | None
            Stator voltage (V) in stator coordinates, averaged over the ongoing sampling
            period, or None if unknown (e.g., with blocked gates).
        meas : Measurements
            Measured signals.

        Returns
        -------
        out : Out
            Feedback signals for the control system.

        """
        ...

    def update(self, T_s: float, out: Any) -> None:
        """Update the states, `out` given by `compute_output`."""
        ...


# %%
class BaseFluxReferenceGenerator(Protocol):
    """
    Interface of the flux and torque reference generators.

    These generators are used in flux-vector control and observer-based V/Hz control.
    The method `compute_flux_and_torque_refs` is called before the control law and
    `update` after it. A generator may have states, so every controller needs its own.

    """

    def compute_flux_and_torque_refs(self, tau_M_ref: float, fbk: Any) -> References:
        """
        Compute the flux and torque references.

        Parameters
        ----------
        tau_M_ref : float
            Torque reference (Nm).
        fbk : ObserverOutputs
            Feedback signals, given by the observer.

        Returns
        -------
        References
            Reference signals with the stator flux magnitude reference `psi_s` and the
            limited torque reference `tau_M`, which the speed controller needs for its
            anti-windup.

        """
        ...

    def update(self, ref: Any, fbk: Any) -> None:
        """Update the states."""
        ...


class BaseCurrentReferenceGenerator(Protocol):
    """
    Interface of the current reference generators.

    These generators are used in current-vector control. The method
    `compute_current_ref` is called before the control law and `update` after it. A
    generator may have states, so every controller needs its own.

    """

    def compute_current_ref(self, tau_M_ref: float, fbk: Any) -> References:
        """
        Compute the current reference.

        Parameters
        ----------
        tau_M_ref : float
            Torque reference (Nm).
        fbk : ObserverOutputs
            Feedback signals, given by the observer.

        Returns
        -------
        References
            Reference signals with the stator current reference `i_s` in the controller
            coordinates and the limited torque reference `tau_M`, which the speed
            controller needs for its anti-windup.

        """
        ...

    def update(self, ref: Any, fbk: Any) -> None:
        """Update the states."""
        ...


# %%
class VectorController(InnerController, Protocol):
    """Interface of the vector controllers."""

    @property
    def sensorless(self) -> bool:
        """True if the rotor speed and angle are estimated instead of measured."""
        ...

    def get_feedback(self, u_s_ab: complex | None, meas: Measurements) -> Feedbacks:
        """Get feedback signals, `u_s_ab` None if unknown."""
        ...

    def compute_output(self, tau_M_ref: float, fbk: Any) -> References:
        """
        Compute the references from the torque reference (Nm) and the feedback signals.

        The references include the sampling period `T_s`, the stator voltage reference
        `u_s` in the controller coordinates, and the limited torque reference `tau_M`,
        which the speed controller needs for its anti-windup.

        """
        ...


class VHzController(InnerController, Protocol):
    """
    Interface of the V/Hz controllers.

    The attribute `T_s` is the sampling period (s), which the rate limiter of the speed
    reference uses.

    """

    T_s: float

    def get_feedback(
        self, u_s_ab: complex | None, meas: Measurements, w_M_ref: float
    ) -> Feedbacks:
        """Get feedback signals, `u_s_ab` None if unknown."""
        ...

    def compute_output(self, fbk: Any) -> References:
        """
        Compute the references from the feedback signals.

        The references include the sampling period `T_s` and the stator voltage
        reference `u_s` in the controller coordinates.

        """
        ...


# %%
class DriveControlSystem[C: InnerController](ConverterControlSystem[C]):
    """
    Base class for drive control systems.

    This class extends `ConverterControlSystem` with the parts common to the drive
    control systems: the measurements, the feedback signals, the speed reference, and
    the standby. Subclasses implement the methods `_get_inner_feedback` and
    `_compute_inner_output`.

    The measured converter current and the realized converter voltage are used as the
    stator current and voltage.

    While the gates are blocked (see `set_enable`), the control system is in standby.
    Since the converter voltage is unknown, the inner controller gets no voltage, and
    its observer, if any, runs on its open-circuit model.

    Parameters
    ----------
    inner_ctrl : InnerController
        Inner controller.
    pwm : PWM
        Pulse-width modulator.

    """

    def __init__(self, inner_ctrl: C, pwm: PWM) -> None:
        super().__init__(inner_ctrl, pwm)
        self.ext_ref = ExternalReferences()

    def set_speed_ref(self, ref_fcn: float | Callable[[float], float]) -> None:
        """
        Set the external speed reference.

        Parameters
        ----------
        ref_fcn : float | Callable[[float], float]
            Speed reference (mechanical rad/s), constant or a function of time.

        """
        self.ext_ref.w_M = ref_fcn

    def get_measurement(self, mdl: Drive) -> Measurements:
        """Sample the phase-current and DC-bus voltage sensors."""
        i_s_ab = abc2complex(mdl.sensors.i_c.sample())
        return Measurements(i_s_ab, mdl.sensors.u_dc.sample())

    def _get_inner_feedback(
        self, u_s_ab: complex | None, meas: Measurements
    ) -> Feedbacks:
        """Get the feedback signals from the inner controller."""
        raise NotImplementedError

    def _compute_inner_output(self, fbk: Feedbacks) -> References:
        """Compute the references, including the speed reference `w_M`."""
        raise NotImplementedError

    def _compute_inner_standby_output(self, fbk: Feedbacks) -> References:
        """Compute the references while the gates are blocked."""
        return self._compute_inner_output(fbk)

    def _standby(self) -> bool:
        """Standby of the control system, while the gates are blocked."""
        return not self.enabled

    def get_feedback(self, meas: Measurements) -> Feedbacks:
        """Get feedback signals."""
        u_s_ab_zoh, u_s_ab = self.pwm.get_realized_voltages(meas.i_s_ab, meas.u_dc)
        if self._standby():
            # The voltage is unknown with blocked gates, so the observers run on their
            # open-circuit model, whose voltage is used for the control laws too
            fbk = self._get_inner_feedback(None, meas)
            fbk.u_s = fbk.u_s_zoh
        else:
            fbk = self._get_inner_feedback(u_s_ab_zoh, meas)
            fbk.u_s = exp(-1j * fbk.theta_c) * u_s_ab
        return fbk

    def compute_output(self, fbk: Feedbacks) -> References:
        """Compute controller output based on feedback."""
        return self._add_duty_ratios(self._compute_inner_output(fbk), fbk)

    def compute_standby_output(self, fbk: Feedbacks) -> References:
        """Compute controller output while the gates are blocked."""
        return self._add_duty_ratios(self._compute_inner_standby_output(fbk), fbk)

    def _add_duty_ratios(self, ref: References, fbk: Feedbacks) -> References:
        """Compute the duty ratios and the limited voltage reference."""
        ref.d_abc = self.modulate(ref.T_s, ref.u_s, fbk)
        # The limited voltage in the controller coordinates, without the angle advance
        advance = exp(1j * self.inner_ctrl.k_comp * ref.T_s * fbk.w_c)
        ref.u_s_lim = (
            exp(-1j * fbk.theta_c) * advance.conjugate() * self.pwm.limited_voltage
        )
        ref.enabled = self.enabled
        return ref


# %%
class VectorControlSystem(DriveControlSystem[VectorController]):
    """
    Vector control system.

    The inner controller (e.g., current-vector or flux-vector control) gets the torque
    reference, either directly or from the speed controller.

    In standby, the inner controller computes its output for zero torque, and the speed
    controller is not updated. After the release of the gates, the first two sampling
    periods of a sensorless drive are zero-voltage periods, and the observer can catch a
    rotating machine from the current response to the first one (flying start).

    Parameters
    ----------
    inner_ctrl : VectorController
        Vector controller whose input is the torque reference.
    speed_ctrl : SpeedController | PIController | None, optional
        Speed controller. If None (default), torque-control mode is used.
    pwm : PWM, optional
        Pulse-width modulator, defaults to `PWM()`.

    """

    def __init__(
        self,
        inner_ctrl: VectorController,
        speed_ctrl: SpeedController | PIController | None = None,
        pwm: PWM | None = None,
    ) -> None:
        super().__init__(inner_ctrl, pwm if pwm is not None else PWM())
        self.speed_ctrl = speed_ctrl
        self._release_step: bool = False  # First sampling instant after the release

    def set_speed_ref(self, ref_fcn: float | Callable[[float], float]) -> None:
        """
        Set the external speed reference for speed-control mode.

        Parameters
        ----------
        ref_fcn : float | Callable[[float], float]
            Speed reference (mechanical rad/s), constant or a function of time.

        """
        if self.speed_ctrl is None:
            raise ValueError("Speed-control mode requires speed_ctrl")
        super().set_speed_ref(ref_fcn)

    def set_torque_ref(self, ref_fcn: float | Callable[[float], float]) -> None:
        """
        Set the external torque reference for torque-control mode.

        Parameters
        ----------
        ref_fcn : float | Callable[[float], float]
            Torque reference (Nm), constant or a function of time.

        """
        if self.speed_ctrl is not None:
            raise ValueError("The speed controller gives the torque reference")
        self.ext_ref.tau_M = ref_fcn

    def get_measurement(self, mdl: Drive) -> Measurements:
        """Sample the sensors, the speed and position sensors if the drive has them."""
        meas = super().get_measurement(mdl)
        sensors = mdl.sensors
        if sensors.w_M is not None:
            meas.w_M = sensors.w_M.sample()
        if sensors.theta_M is not None:
            meas.theta_M = wrap(sensors.theta_M.sample())
        return meas

    def _standby(self) -> bool:
        return not self.enabled or self._release_step

    def _get_inner_feedback(
        self, u_s_ab: complex | None, meas: Measurements
    ) -> Feedbacks:
        return self.inner_ctrl.get_feedback(u_s_ab, meas)

    def _compute_inner_standby_output(self, fbk: Feedbacks) -> References:
        # Zero torque reference: the inner controller computes the voltage of the
        # zero-torque operating point (with field weakening if needed), from which the
        # control continues when the gates are released
        ref = self.inner_ctrl.compute_output(0.0, fbk)
        if self.speed_ctrl is not None and self.ext_ref.w_M is not None:
            ref.w_M = get_value(self.ext_ref.w_M, self.t)
        return ref

    def _compute_inner_output(self, fbk: Feedbacks) -> References:
        if self.speed_ctrl is not None:  # Speed-control mode
            w_M_ref = self._get_ref(self.ext_ref.w_M, "Speed")
            tau_M_ref = self.speed_ctrl.compute_output(w_M_ref, fbk.w_M)
        else:  # Torque-control mode
            w_M_ref = nan
            tau_M_ref = self._get_ref(self.ext_ref.tau_M, "Torque")
        ref = self.inner_ctrl.compute_output(tau_M_ref, fbk)
        ref.w_M = w_M_ref
        return ref

    def compute_output(self, fbk: Feedbacks) -> References:
        """Compute controller output based on feedback."""
        if self._standby():  # The first sampling instant after the release
            return self.compute_standby_output(fbk)
        return super().compute_output(fbk)

    def modulate(
        self, T_s: float, u_ref: complex, fbk: ConverterFeedbacks
    ) -> Sequence[float]:
        """Compute the duty ratios, the zero vector in standby if sensorless."""
        if self.inner_ctrl.sensorless and self._standby():
            u_ref = 0j
        return super().modulate(T_s, u_ref, fbk)

    def update(self, ref: References, fbk: Feedbacks) -> None:
        """Update controller states."""
        super().update(ref, fbk)
        if self.speed_ctrl is not None and not self._standby():
            self.speed_ctrl.update(ref.T_s, ref.tau_M)
        self._release_step = self.inner_ctrl.sensorless and not self.enabled


# %%
class VHzControlSystem(DriveControlSystem[VHzController]):
    """
    V/Hz control system.

    Parameters
    ----------
    inner_ctrl : VHzController
        V/Hz controller.
    slew_rate : float, optional
        Slew rate (mechanical rad/s**2) for the speed reference, defaults to `inf`.
    pwm : PWM, optional
        Pulse-width modulator, defaults to `PWM(overmodulation="MME")`.

    """

    def __init__(
        self, inner_ctrl: VHzController, slew_rate: float = inf, pwm: PWM | None = None
    ) -> None:
        super().__init__(
            inner_ctrl, pwm if pwm is not None else PWM(overmodulation="MME")
        )
        self.rate_limiter = RateLimiter(slew_rate)
        self._w_M_ref: float = 0  # For storing ramp-limited speed reference

    def _get_inner_feedback(
        self, u_s_ab: complex | None, meas: Measurements
    ) -> Feedbacks:
        if self.ext_ref.w_M is None:
            if self.enabled:
                raise ValueError("Speed reference must be set")
            w_M_ref = 0.0  # No speed reference is needed while the gates are blocked
        else:
            w_M_ref = get_value(self.ext_ref.w_M, self.t)
        self._w_M_ref = self.rate_limiter(self.inner_ctrl.T_s, w_M_ref)
        return self.inner_ctrl.get_feedback(u_s_ab, meas, self._w_M_ref)

    def _compute_inner_output(self, fbk: Feedbacks) -> References:
        ref = self.inner_ctrl.compute_output(fbk)
        ref.w_M = self._w_M_ref
        return ref
