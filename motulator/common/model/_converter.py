"""Converter and DC-bus models."""

from collections.abc import Callable, Mapping
from dataclasses import dataclass
from math import nan
from types import MappingProxyType, SimpleNamespace
from typing import Any

import numpy as np

from motulator.common.model._ac_port import (
    ACPort,
    DCPort,
    current_direction,
    dc_voltage,
    diode_margin,
    leg_voltages,
    rectified_current,
    update_diodes,
)
from motulator.common.model._base import ControlledConverter, Converter, Subsystem
from motulator.common.model._pwm import (
    ZOH,
    GateStates,
    SwitchingTimes,
    TwoLevelModulator,
)
from motulator.common.utils._utils import abc2complex, complex2abc, get_value


# %%
@dataclass
class DiodeBridgeInputs:
    """Input variables."""

    i_c_ab: complex = 0j
    u_dc: float | None = None  # DC-bus voltage (V), constant without a DC bus


@dataclass
class DiodeBridgeOutputs:
    """Output variables for interconnection."""

    u_c_ab: complex
    u_dc: float
    i_dc: float = nan  # DC current (A) fed to the DC load of a current-fed bridge


class DiodeBridge(Converter):
    """
    Three-phase six-pulse diode bridge.

    The diodes conduct according to the currents of the load `ac_load`. A leg without
    current floats, and its voltage follows from the AC port of the load, see `ACPort`.
    The DC-bus voltage is the input `u_dc`, which is constant unless a DC-bus model is
    connected to it, see `DCBus`. Alternatively, the bridge feeds the DC current `i_dc`
    to a DC load `dc_load`, e.g., an EMF through a DC choke, see `DCPort`. Setting the
    gate signals `gated` of the upper and lower devices, shape (2, 3), models a
    thyristor bridge.

    Parameters
    ----------
    u_dc : float, optional
        Constant DC-bus voltage (V). Defaults to None, in which case the bridge must be
        fed from a DC-bus model or feed a DC load.
    u_th : float, optional
        Threshold voltage (V) of the diodes, defaults to 0.

    """

    # The converter voltage depends directly on the DC-bus voltage
    feedthrough = frozenset({"u_dc"})

    def __init__(self, u_dc: float | None = None, u_th: float = 0.0) -> None:
        self.u_th = u_th
        # The inputs are extended by `VoltageSourceConverter`, so their type is not
        # declared here
        self.inp = DiodeBridgeInputs(u_dc=u_dc)
        self.out: DiodeBridgeOutputs = DiodeBridgeOutputs(
            u_c_ab=0j, u_dc=0.0 if u_dc is None else u_dc
        )
        self.state = None
        # Gate signals of the devices, shape (2, 3), None for diodes
        self.gated: np.ndarray | None = None
        # Diode states of the legs, latched from the current directions at the first
        # evaluation, see `update_diodes`
        self._diodes: np.ndarray | None = None

    @property
    def blocked(self) -> bool:
        """Only the diodes conduct, as the bridge has no switches."""
        return True

    @property
    def margin(self) -> float:
        """Margin of the diode states at the latest evaluation, see `diode_margin`."""
        return diode_margin(*self._latest, self.gated)

    def _ac_port(self) -> ACPort:
        """Get the AC port of the load."""
        port = None if self.ac_load is None else self.ac_load.compute_ac_port()
        if port is None:
            raise ValueError("The diodes require a load with an AC port")
        return port

    def _dc_side(self) -> float | DCPort:
        """Voltage (V) between the rails or the DC port, including the diode drops."""
        if self.dc_load is None:
            return self.out.u_dc + 2 * self.u_th
        dc = self.dc_load.compute_dc_port()
        if dc is None:
            raise ValueError("The current-fed bridge requires a load with a DC port")
        return DCPort(dc.e + 2 * self.u_th, dc.R, dc.L)

    def update_diodes(self) -> None:
        """Update the diode states at a transition, see `update_diodes`."""
        self._diodes = update_diodes(
            self._ac_port(), self._dc_side(), self._diodes, self.gated
        )

    def compute_internal_dc_current(self, inp: Any) -> Any:
        """Compute the internal DC current (A), rectified by the diodes."""
        return -rectified_current(inp.i_c_ab)

    def post_process(self, ts: SimpleNamespace) -> None:
        """Add the internal DC current."""
        ts.i_dc_int = self.compute_internal_dc_current(ts)

    def _set_dc_voltage(self) -> None:
        """Set the DC-bus voltage from the input."""
        if self.inp.u_dc is None:
            raise ValueError(
                "The DC-bus voltage must be given, unless the converter is fed from a "
                "DC-bus model"
            )
        self.out.u_dc = self.inp.u_dc

    def set_outputs(self, t: float) -> None:
        """Set output variables."""
        if self.dc_load is None:
            self._set_dc_voltage()
        port, dc = self._ac_port(), self._dc_side()
        if self._diodes is None:
            self._diodes = update_diodes(port, dc, None, self.gated)
        u_dc = dc_voltage(port, dc, self._diodes) if isinstance(dc, DCPort) else dc
        u_abc = leg_voltages(port, u_dc, self._diodes)
        self.out.u_c_ab = abc2complex(u_abc)
        if self.dc_load is not None:
            # The DC current is computed from the current of the port, which comes from
            # the states of the load, independently of the evaluation order
            self.out.u_dc = u_dc - 2 * self.u_th
            self.out.i_dc = rectified_current(port.i)
        # The margin is computed on demand, only for locating the transitions
        self._latest = (port, u_dc, self._diodes, u_abc)


# %%
@dataclass
class VoltageSourceConverterInputs(DiodeBridgeInputs):
    """Input variables."""

    q_c_ab: complex = 0j  # Switching state
    s_c_ab: complex = 0j  # Current-direction vector at the latest switching instant
    enabled: bool = True  # Gate enable


class VoltageSourceConverter(DiodeBridge, ControlledConverter):
    """
    Three-phase voltage-source converter.

    The modulator converts the duty ratios of the control system into the gate states of
    the legs, see `ZOH` and `CarrierComparison`. The switches are ideal, except for the
    dead time and the threshold voltage. While a leg is blanked, i.e., neither of its
    switches conducts, the leg state is `(1 - sign(i))/2`. The threshold voltage,
    assumed equal for the switches and the diodes, reduces each phase voltage by
    `u_th*sign(i)`. Here, `i` is the phase current at the latest switching instant. When
    the gates are blocked (`inp.enabled` is False), all the switches are open, and the
    converter operates as a diode bridge, see `DiodeBridge`.

    Parameters
    ----------
    u_dc : float, optional
        Constant DC-bus voltage (V). Defaults to None, in which case the converter must
        be fed from a DC-bus model.
    modulator : TwoLevelModulator, optional
        Modulator converting the command of the control system into the gate states, see
        `TwoLevelModulator`. Defaults to `ZOH()`, i.e., the switching-cycle averaged
        model of the duty ratios without the dead time and with the computational delay
        of one sampling period. A modulator keeps its state, so each converter needs its
        own.
    u_th : float, optional
        Threshold voltage (V) of the power semiconductor devices, defaults to 0.
    sign : Callable[[np.ndarray], np.ndarray], optional
        Function of the phase currents (A) determining the leg states during blanking,
        defaults to `np.sign`. A smooth function models the effect of the output
        capacitances of the legs, see `motulator.common.utils.SmoothSign`.

    """

    def __init__(
        self,
        u_dc: float | None = None,
        modulator: TwoLevelModulator[Any] | None = None,
        u_th: float = 0.0,
        sign: Callable[[np.ndarray], np.ndarray] = np.sign,
    ) -> None:
        super().__init__(u_dc, u_th)
        self.modulator = ZOH() if modulator is None else modulator
        self.sign = sign
        self.inp: VoltageSourceConverterInputs = VoltageSourceConverterInputs(u_dc=u_dc)

    @property
    def blocked(self) -> bool:
        """Only the diodes conduct while the gates are blocked."""
        return not self.inp.enabled

    def set_enable(self, enabled: bool) -> None:
        """Set the gate enable."""
        if enabled:
            self._diodes = None  # Latched again when the gates are blocked
        self.inp.enabled = enabled

    def modulate(self, T_s: float, command: Any) -> tuple[SwitchingTimes, GateStates]:
        """
        Convert the command to the gate states and their durations.

        The command passes through the modulator also while the gates are blocked, but
        the gate states are then zero for the whole sampling period.

        Parameters
        ----------
        T_s : float
            Sampling period (s).
        command : Any
            Command computed at this sampling instant, the duty ratios for `ZOH` and
            `CarrierComparison`.

        Returns
        -------
        t_steps : SwitchingTimes, shape (N,)
            Durations of the intervals (s), summing to `T_s`.
        gates : GateStates, shape (N, 2, 3)
            Gate signals of the upper switches and blanking signals in each interval.

        """
        t_steps, gates = self.modulator(T_s, command)
        if self.inp.enabled:
            return t_steps, gates
        return np.array([T_s]), np.zeros_like(gates[:1])

    def set_gates(self, gates: np.ndarray) -> None:
        """
        Set the switching state based on the gate state of an interval.

        Parameters
        ----------
        gates : ndarray, shape (2, 3)
            Gate signals of the upper switches and blanking signals.

        """
        q_abc, b_abc = gates
        s_abc = current_direction(complex2abc(self.inp.i_c_ab), self.sign)
        self.inp.q_c_ab = abc2complex(q_abc + 0.5 * b_abc * (1 - s_abc))
        self.inp.s_c_ab = abc2complex(s_abc)

    def compute_internal_dc_current(self, inp: Any) -> Any:
        """Compute the internal DC current (A)."""
        i_dc = 1.5 * (inp.q_c_ab * inp.i_c_ab.conjugate()).real
        if inp.enabled is True:  # A single state, in the simulation
            return i_dc
        return np.where(inp.enabled, i_dc, super().compute_internal_dc_current(inp))

    def set_outputs(self, t: float) -> None:
        """Set output variables."""
        if self.blocked:
            super().set_outputs(t)
        else:
            self._set_dc_voltage()
            inp = self.inp
            self.out.u_c_ab = inp.q_c_ab * self.out.u_dc - self.u_th * inp.s_c_ab


# %%
@dataclass
class DCBusInputs:
    """Input variables."""

    i_dc: float | Callable[[float], float] = 0.0  # External current (A)


@dataclass
class DCBusOutputs:
    """Output variables for interconnection."""

    u_dc: float


@dataclass
class DCBusStates:
    """State variables."""

    u_dc: float


class DCBus(Subsystem):
    """
    Capacitive DC bus feeding converters.

    The DC bus feeds the converters of the models it is given to, see `Model`, and draws
    their DC currents. The DC bus can be shared by the converters of several models, see
    `CompositeModel`. Loads and sources, e.g., a battery or a braking chopper, can be
    connected to the DC bus, and an external current can be fed to it.

    Parameters
    ----------
    C_dc : float
        DC-bus capacitance (F).
    u_dc : float
        Initial DC-bus voltage (V).
    loads : dict[str, Subsystem], optional
        Loads and sources connected to the DC bus by name. They can be any subsystems
        whose input is the DC-bus voltage `u_dc` and whose output is the current `i_dc`
        fed to the DC bus (negative when drawn). The models add them to their subsystems
        by these names. Defaults to None, i.e., no loads.

    """

    def __init__(
        self, C_dc: float, u_dc: float, loads: dict[str, Subsystem] | None = None
    ) -> None:
        self.C_dc = C_dc
        self._loads = dict(loads or {})
        for name, load in self._loads.items():
            if not hasattr(load.out, "i_dc"):
                raise ValueError(f"The load {name} must have the output i_dc")
        self.converters: list[Converter] = []  # Connected by the models
        self.inp: DCBusInputs = DCBusInputs()
        self.out: DCBusOutputs = DCBusOutputs(u_dc)
        self.state: DCBusStates = DCBusStates(u_dc)

    @property
    def loads(self) -> Mapping[str, Subsystem]:
        """Loads and sources connected to the DC bus by name."""
        return MappingProxyType(self._loads)

    def connect(self, converter: Converter) -> None:
        """Connect a converter, whose DC current the DC bus then draws."""
        if converter not in self.converters:
            self.converters.append(converter)

    def set_external_dc_current(self, i_dc: float | Callable[[float], float]) -> None:
        """Set external DC current (A), constant or a function of time."""
        self.inp.i_dc = i_dc

    def _compute_dc_current(self, t: float) -> float:
        """Compute the net current (A) fed to the DC-bus capacitor."""
        i_dc = get_value(self.inp.i_dc, t)
        i_dc += sum(load.out.i_dc for load in self._loads.values())
        return i_dc - sum(c.compute_internal_dc_current(c.inp) for c in self.converters)

    def set_outputs(self, t: float) -> None:
        """Set output variables for interconnection."""
        self.out.u_dc = self.state.u_dc

    def rhs(self, t: float) -> list[complex]:
        """Compute state derivatives."""
        return [self._compute_dc_current(t) / self.C_dc]
