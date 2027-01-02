"""Base control system for grid converters."""

from cmath import exp
from collections.abc import Callable
from dataclasses import dataclass
from math import nan
from typing import Any, Protocol

from motulator.common.control._base import (
    ConverterControlSystem,
    ConverterFeedbacks,
    InnerController,
)
from motulator.common.control._pwm import PWM
from motulator.common.utils._utils import abc2complex, get_value, line2complex
from motulator.grid.control._common import DCBusVoltageController, References
from motulator.grid.model import GridConverterSystem


# %%
class Feedbacks(ConverterFeedbacks, Protocol):
    """Feedback signals of the grid converter control system."""

    u_c: complex  # Converter voltage (controller coordinates) for the control laws


@dataclass
class ExternalReferences:
    """External reference signals."""

    p_g: float | Callable[[float], float] | None = None
    q_g: float | Callable[[float], float] | None = None
    u_dc: float | Callable[[float], float] | None = None
    v_c: float | Callable[[float], float] | None = None


@dataclass
class Measurements:
    """Measured signals."""

    i_c_ab: complex
    u_g_ab: complex
    u_dc: float


# %%
class Observer[Out](Protocol):
    """
    Interface of the observers of the vector controllers.

    The type parameter is the type of the output signals, e.g., `ObserverOutputs` or
    `DisturbanceObserverOutputs`. At every sampling instant, `compute_output` is called
    before the control law and `update` after it. An observer has states, so every
    controller needs its own. An observer designed for a sampling period has it as the
    attribute `T_s`, which must equal that of the controller.

    """

    def compute_output(self, u_c_ab: complex | None, meas: Measurements) -> Out:
        """
        Compute the feedback signals for the control system.

        Parameters
        ----------
        u_c_ab : complex | None
            Converter voltage (V) in stationary coordinates, averaged over the ongoing
            sampling period, or None if unknown (e.g., with blocked gates).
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
class BaseCurrentReferenceGenerator(Protocol):
    """
    Interface of the current reference generators.

    These generators are used in current-vector control. The method
    `compute_current_ref` is called before the control law and `update` after it. A
    generator may have states, so every controller needs its own.

    """

    def compute_current_ref(
        self, p_g_ref: float, q_g_ref: float, fbk: Any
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
            Feedback signals, given by the observer.

        Returns
        -------
        References
            Reference signals with the converter current reference `i_c` in the
            controller coordinates and the limited power references `p_g` and `q_g`, of
            which the DC-bus voltage controller needs `p_g` for its anti-windup.

        """
        ...

    def update(self, ref: Any, fbk: Any) -> None:
        """Update the states."""
        ...


class GridControlLaw[Fbk](Protocol):
    """
    Interface of the control laws of `ObserverBasedGridController`.

    The control law determines the mode. Unlike `ControlLaw`, it gives the current
    reference for transparent current control instead of the voltage reference. At every
    sampling instant, `compute_current_ref` is called before the modulation and `update`
    after it. A control law may have states, so every controller needs its own. The type
    parameter is the type of the feedback signals, i.e., the output signals of the
    observer.

    """

    @property
    def grid_forming(self) -> bool:
        """
        Mode of the AC side.

        True if the control law takes the AC voltage reference and False if it takes the
        reactive-power reference.

        """
        ...

    @property
    def dc_bus_forming(self) -> bool:
        """
        Mode of the DC side.

        True if the control law takes the DC-bus voltage reference and False if it takes
        the active-power reference.

        """
        ...

    def compute_current_ref(
        self, dc_ref: float, ac_ref: float, fbk: Fbk, k_c: float, /
    ) -> References:
        """
        Compute the current reference.

        Parameters
        ----------
        dc_ref : float
            Active-power reference (W) or DC-bus voltage reference (V), depending on the
            mode.
        ac_ref : float
            Converter voltage magnitude reference (V) or reactive-power reference (VAr),
            depending on the mode.
        fbk : Fbk
            Feedback signals, given by the observer.
        k_c : float
            Current-control gain (Ω), which converts the feedback correction to the
            current reference.

        Returns
        -------
        References
            Reference signals with the limited converter current reference `i_c` in the
            controller coordinates and the limited active-power reference `p_g`, which
            the DC-bus voltage controller needs for its anti-windup.

        """
        ...

    def update(self, ref: Any, fbk: Fbk) -> None:
        """Update the states."""
        ...


# %%
class GridController(InnerController, Protocol):
    """
    Interface of the inner controllers of grid converters.

    The attribute `grid_forming` is True if the controller takes the AC voltage
    reference and False if it takes the reactive-power reference. The attribute
    `dc_bus_forming` is True if the controller takes the DC-bus voltage reference and
    False if it takes the active-power reference. The attributes are read at every
    sampling instant, so the mode can change during the operation.

    """

    @property
    def grid_forming(self) -> bool:
        """True if the controller takes the AC voltage reference."""
        ...

    @property
    def dc_bus_forming(self) -> bool:
        """True if the controller takes the DC-bus voltage reference."""
        ...

    def get_feedback(self, u_c_ab: complex | None, meas: Measurements) -> Feedbacks:
        """
        Get the feedback signals.

        Parameters
        ----------
        u_c_ab : complex | None
            Converter voltage (V) in stationary coordinates, averaged over the ongoing
            sampling period, or None if unknown (e.g., with blocked gates).
        meas : Measurements
            Measured signals.

        Returns
        -------
        Feedbacks
            Feedback signals for the control system.

        """
        ...

    def compute_output(self, dc_ref: float, ac_ref: float, fbk: Any, /) -> References:
        """
        Compute the references from the external references and the feedback signals.

        The reference `dc_ref` is the active power or the DC-bus voltage, and `ac_ref`
        is the AC voltage or the reactive power, depending on the controller. The
        references include the sampling period `T_s` and the converter voltage reference
        `u_c` in the controller coordinates. A controller used with a DC-bus voltage
        controller gives also the limited active-power reference `p_g` for its
        anti-windup.

        """
        ...

    def compute_standby_output(self, fbk: Any) -> References:
        """Compute control output while the gates are blocked."""
        ...


class GridConverterControlSystem(ConverterControlSystem[GridController]):
    """
    Grid converter control system.

    The inner controller (e.g., grid-following or grid-forming control) gets its
    references externally or, for the active power, from the DC-bus voltage controller.
    The feedback voltages and the modulation are described in `ConverterControlSystem`.

    Parameters
    ----------
    inner_ctrl : GridController
        Inner controller, e.g., grid-following or grid-forming control.
    dc_bus_voltage_ctrl : DCBusVoltageController, optional
        DC-bus voltage controller, which gives the active-power reference. If not given,
        the active-power reference is set externally. If the inner controller is DC-bus
        forming, it controls the DC-bus voltage instead, and the integral state of this
        controller follows the active-power reference of the inner controller.
    pwm : PWM, optional
        Pulse-width modulator, defaults to `PWM()`.

    """

    def __init__(
        self,
        inner_ctrl: GridController,
        dc_bus_voltage_ctrl: DCBusVoltageController | None = None,
        pwm: PWM | None = None,
    ) -> None:
        super().__init__(inner_ctrl, pwm if pwm is not None else PWM())
        self.dc_bus_voltage_ctrl = dc_bus_voltage_ctrl
        self.ext_ref = ExternalReferences()

    @property
    def _dc_bus_controlled(self) -> bool:
        """True if the DC-bus voltage reference is used."""
        return self.inner_ctrl.dc_bus_forming or self.dc_bus_voltage_ctrl is not None

    def set_power_ref(self, ref_fcn: float | Callable[[float], float]) -> None:
        """
        Set the external active-power reference.

        Parameters
        ----------
        ref_fcn : float | Callable[[float], float]
            Active-power reference (W), constant or a function of time.

        """
        if self.inner_ctrl.dc_bus_forming:
            raise ValueError(
                "DC-bus-forming control takes the DC-bus voltage reference"
            )
        if self.dc_bus_voltage_ctrl is not None:
            raise ValueError("The DC-bus voltage controller gives the power reference")
        self.ext_ref.p_g = ref_fcn

    def set_reactive_power_ref(self, ref_fcn: float | Callable[[float], float]) -> None:
        """
        Set the external reactive-power reference.

        Parameters
        ----------
        ref_fcn : float | Callable[[float], float]
            Reactive-power reference (VAr), constant or a function of time.

        """
        if self.inner_ctrl.grid_forming:
            raise ValueError("Grid-forming control takes the AC voltage reference")
        self.ext_ref.q_g = ref_fcn

    def set_ac_voltage_ref(self, ref_fcn: float | Callable[[float], float]) -> None:
        """
        Set the external AC voltage reference.

        Parameters
        ----------
        ref_fcn : float | Callable[[float], float]
            Converter voltage magnitude reference (V), constant or a function of time.

        """
        if not self.inner_ctrl.grid_forming:
            raise ValueError(
                "Grid-following control takes the reactive-power reference"
            )
        self.ext_ref.v_c = ref_fcn

    def set_dc_bus_voltage_ref(self, ref_fcn: float | Callable[[float], float]) -> None:
        """
        Set the external DC-bus voltage reference.

        Parameters
        ----------
        ref_fcn : float | Callable[[float], float]
            DC-bus voltage reference (V), constant or a function of time.

        """
        if not self._dc_bus_controlled:
            raise ValueError("DC-bus voltage control requires dc_bus_voltage_ctrl")
        self.ext_ref.u_dc = ref_fcn

    def get_measurement(self, mdl: GridConverterSystem) -> Measurements:
        """Sample the sensors."""
        sensors = mdl.sensors
        i_c_ab = abc2complex(sensors.i_c.sample())
        u_g_ab = line2complex(sensors.u_g.sample())
        return Measurements(i_c_ab, u_g_ab, sensors.u_dc.sample())

    def get_feedback(self, meas: Measurements) -> Feedbacks:
        """Get feedback signals."""
        u_c_ab_zoh, u_c_ab = self.pwm.get_realized_voltages(meas.i_c_ab, meas.u_dc)
        if not self.enabled:
            # The converter voltage is unknown with blocked gates. For the control laws,
            # it approximately equals the measured PCC voltage once the current has
            # decayed.
            u_c_ab_zoh, u_c_ab = None, meas.u_g_ab
        fbk = self.inner_ctrl.get_feedback(u_c_ab_zoh, meas)
        fbk.u_c = exp(-1j * fbk.theta_c) * u_c_ab
        return fbk

    def compute_output(self, fbk: Feedbacks) -> References:
        """Compute controller outputs based on feedback."""
        inner_ctrl, ext_ref = self.inner_ctrl, self.ext_ref
        # AC voltage (grid forming) or reactive power (grid following) reference
        if inner_ctrl.grid_forming:
            ac_ref = self._get_ref(ext_ref.v_c, "AC voltage")
        else:
            ac_ref = self._get_ref(ext_ref.q_g, "Reactive-power")
        # DC-bus voltage reference (DC-bus forming) or active-power reference (from the
        # DC-bus voltage controller or external)
        u_dc_ref = p_g_ref = nan
        if self._dc_bus_controlled:
            u_dc_ref = self._get_ref(ext_ref.u_dc, "DC-bus voltage")
        else:
            p_g_ref = self._get_ref(ext_ref.p_g, "Active-power")
        if self.dc_bus_voltage_ctrl is not None:
            p_g_ref = self.dc_bus_voltage_ctrl.compute_output(u_dc_ref, fbk.u_dc)
        dc_ref = u_dc_ref if inner_ctrl.dc_bus_forming else p_g_ref
        ref = inner_ctrl.compute_output(dc_ref, ac_ref, fbk)
        ref.u_dc = u_dc_ref
        return self._add_duty_ratios(ref, fbk)

    def compute_standby_output(self, fbk: Feedbacks) -> References:
        """Compute controller output while the gates are blocked."""
        ref = self.inner_ctrl.compute_standby_output(fbk)
        if self._dc_bus_controlled and self.ext_ref.u_dc is not None:
            ref.u_dc = get_value(self.ext_ref.u_dc, self.t)
        return self._add_duty_ratios(ref, fbk)

    def _add_duty_ratios(self, ref: References, fbk: Feedbacks) -> References:
        """Compute the duty ratios from the voltage reference."""
        ref.d_abc = self.modulate(ref.T_s, ref.u_c, fbk)
        ref.enabled = self.enabled
        return ref

    def update(self, ref: References, fbk: Feedbacks) -> None:
        """Update controller states."""
        super().update(ref, fbk)
        if self.dc_bus_voltage_ctrl is not None and self.enabled:
            self.dc_bus_voltage_ctrl.update(ref.T_s, ref.p_g)
