"""Base classes for models."""

from cmath import isclose, isnan
from copy import copy, deepcopy
from math import inf
from types import SimpleNamespace
from typing import TYPE_CHECKING, Any, Protocol, runtime_checkable

import numpy as np

from motulator.common.model._ac_port import ACPort, DCPort
from motulator.common.model._history import SignalHistory, get_field_names
from motulator.common.model._pwm import GateStates, Modulator, SwitchingTimes
from motulator.common.utils._utils import wrap

if TYPE_CHECKING:
    from motulator.common.model._converter import DCBus


# %%
class Subsystem(Protocol):
    """
    Interface of the subsystems.

    A subsystem has the inputs `inp`, the outputs `out`, and the states `state`,
    typically dataclasses. The model connects the outputs to the inputs by their field
    names, see `Model`, and gathers the states into the state vector of the solver in
    their declaration order. A state is a number or, for a variable number of states
    (e.g., a ladder circuit), a one-dimensional array. It is real or complex depending
    on its value when the model is created. A subsystem lists in `feedthrough` the
    inputs its outputs depend on directly and in `angles` the angle states, which are
    kept within [-pi, pi). The simulation usually detects an input missing from
    `feedthrough`, but not always.

    All the fields of the inputs, outputs, and states are saved to the results. Fields
    with the same name are the same signal.

    """

    inp: Any  # None if the subsystem has no inputs
    out: Any
    state: Any  # None if the subsystem has no states
    feedthrough: frozenset[str] = frozenset()  # Inputs the outputs depend on directly
    angles: frozenset[str] = frozenset()  # Angle states, kept within [-pi, pi)

    def get_states(self) -> list[complex]:
        """Get the states as a list."""
        state_list: list[complex] = []
        if self.state is not None:
            for value in vars(self.state).values():
                if isinstance(value, np.ndarray):
                    state_list.extend(value)
                else:
                    state_list.append(value)
        return state_list

    def set_states(self, state_list: list[complex], index: int) -> int:
        """Set states from the state list."""
        if self.state is not None:
            for attr, value in vars(self.state).items():
                if isinstance(value, np.ndarray):
                    if n := value.size:
                        x = np.array(state_list[index : index + n])
                        setattr(self.state, attr, x)
                        index += n
                else:
                    x = state_list[index]
                    x = wrap(x.real) if attr in self.angles else x
                    setattr(self.state, attr, x)
                    index += 1
        return index

    def set_outputs(self, t: float) -> None:
        """Set the outputs, which must depend only on the time, states, and inputs."""
        ...

    def rhs(self, t: float) -> list[complex]:
        """Compute the state derivatives, none by default."""
        return []

    def post_process(self, ts: SimpleNamespace) -> None:
        """Add derived signals to the time series, none by default."""
        return

    def compute_ac_port(self) -> ACPort | None:
        """Compute the AC port for a blocked converter, see `ACPort`."""
        return None  # Not available by default

    def compute_dc_port(self) -> DCPort | None:
        """Compute the DC port for a current-fed converter, see `DCPort`."""
        return None  # Not available by default


class Converter(Subsystem, Protocol):
    """
    Interface of the converters.

    In addition to the subsystem interface, a converter provides the states of its
    diodes and, to be fed from a DC bus (see `DCBus`), the input `u_dc` and its internal
    DC current. While only the diodes conduct (`blocked`), the converter voltage follows
    from the AC port of the load `ac_load`, see `ACPort`. A current-fed converter (e.g.,
    a diode bridge with a DC choke) solves its DC voltage from the DC port of its DC
    load `dc_load`, see `DCPort`. The diodes and the DC bus are optional capabilities:
    by default, the gates are never blocked, and the converter cannot be fed from a DC
    bus.

    """

    ac_load: Subsystem | None = None  # Load providing the AC port
    dc_load: Subsystem | None = None  # Load providing the DC port, if current-fed

    @property
    def margin(self) -> float:
        """Margin of the diode states, zero at their transition."""
        return inf  # No transitions

    @property
    def blocked(self) -> bool:
        """Only the diodes conduct."""
        return False

    def update_diodes(self) -> None:
        """Update the diode states at a transition, nothing by default."""
        return

    def compute_internal_dc_current(self, inp: Any) -> Any:
        """Compute the internal DC current (A) from the inputs."""
        raise TypeError(
            f"{type(self).__name__} must override compute_internal_dc_current to be "
            "fed from a DC bus"
        )


@runtime_checkable
class ControlledConverter(Converter, Protocol):
    """
    Interface of the converters driven by a control system.

    The modulator of the converter converts the command of the control system (e.g., the
    duty ratios) into the gate states and their durations, see `Modulator`. The format
    of the command and the gate states is up to the converter and its modulator. The
    simulation sets the gate states at the switching instants and applies the gate
    enable of the control system through `set_enable`, see `ControlSystem.set_enable`.
    By default, blocking the gates is not supported.

    """

    modulator: Modulator[Any]

    def modulate(self, T_s: float, command: Any) -> tuple[SwitchingTimes, GateStates]:
        """Convert the command to the gate states and their durations."""
        return self.modulator(T_s, command)

    def set_gates(self, gates: np.ndarray) -> None:
        """Set the switching state based on the gate states."""
        ...

    def set_enable(self, enabled: bool) -> None:
        """Set the gate enable, blocking the gates not supported by default."""
        if not enabled:
            raise TypeError(f"{type(self).__name__} does not support gate blocking")


# %%
Wiring = dict[tuple[Subsystem, str], tuple[Subsystem, str]]
# Subsystems in their evaluation order with their outgoing connections, see `Model`
Plan = list[tuple[Subsystem, list[tuple[Subsystem, str, str]]]]
# Evaluations of the derivatives between the checks of the outputs. Since the number is
# a prime, the checks fall on all stages of the solver.
_CHECK_PERIOD = 101


def check_name(name: str) -> None:
    """Check that `name` is a valid attribute name of the results, see `Model`."""
    if not name.isidentifier() or name.startswith("_") or name == "t":
        raise ValueError(f"Invalid name {name!r}")


def _is_close(x: Any, y: Any) -> bool:
    """Check if two values are equal within the numerical accuracy."""
    if isinstance(x, (np.ndarray, list)):
        return np.allclose(x, y, rtol=1e-6, atol=1e-9, equal_nan=True)
    if x == y or (isnan(x) and isnan(y)):
        return True
    return isclose(x, y, rel_tol=1e-6, abs_tol=1e-9)


class Model[C: Converter | None]:
    """
    Base class for continuous-time system models.

    A model consists of named subsystems and the connections between them. The outputs
    are evaluated in the order of the direct dependencies of the subsystems (see
    `Subsystem.feedthrough`), otherwise in the given order, and a loop of direct
    dependencies is rejected. The names of the subsystems name their time series in the
    results, see `ModelTimeSeries`. A model can have a converter, either a passive one
    (e.g., `DiodeBridge`) or a controlled one (see `ControlledConverter`), which is
    driven by a control system, see `Simulation`.

    Parameters
    ----------
    converter : Converter | None
        Converter, or None if the model has no converter.
    subsystems : dict[str, Subsystem]
        All subsystems by name, including the converter. The names must be valid
        attribute names (not starting with an underscore, and not `t`).
    connections : dict[tuple[str, str], tuple[str, str]]
        Connections as `{(target, input_name): (source, output_name)}`, where `target`
        and `source` are the names of the subsystems.
    dc_bus : DCBus, optional
        DC bus feeding the converter, added to the subsystems as `dc_bus` and its loads
        by their names. It can be shared with other models, see `CompositeModel`.
        Defaults to None, i.e., a constant DC-bus voltage.

    """

    def __init__(
        self,
        converter: C,
        subsystems: dict[str, Subsystem],
        connections: dict[tuple[str, str], tuple[str, str]],
        dc_bus: "DCBus | None" = None,
    ) -> None:
        if converter is not None and converter not in subsystems.values():
            raise ValueError("The converter must be included in the subsystems")
        self.converter: C = converter
        self.converters: list[Converter] = [] if converter is None else [converter]
        self.dc_bus = dc_bus
        self.t0: float = 0.0
        self.subsystems: dict[str, Subsystem] = {}
        self._wiring: Wiring = {}
        self._dc_loads: set[Subsystem] = set()  # Loads of the DC buses
        self._combined = False  # Combined with other models, see `CompositeModel`
        if dc_bus is not None:
            # The DC bus and its loads are subsystems. The DC bus feeds its loads and
            # the converter.
            self.subsystems = {"dc_bus": dc_bus}
            self.subsystems, _ = self._merge(dict(dc_bus.loads), {})
            self._dc_loads = set(dc_bus.loads.values())
            fed = (*dc_bus.loads.values(), *self.converters)
            self._wiring = {(s, "u_dc"): (dc_bus, "u_dc") for s in fed}
        self._wire(*self._merge(subsystems, connections))
        if dc_bus is not None and converter is not None:
            dc_bus.connect(converter)

    def extend(
        self,
        subsystems: dict[str, Subsystem],
        connections: dict[tuple[str, str], tuple[str, str]],
    ) -> None:
        """
        Add subsystems and connections to the model.

        For example, a torque sensor is added to a drive model as::

            sensor = Sensor()
            connections = {("tau_M_sensor", "x"): ("machine", "tau_M")}
            mdl.extend({"tau_M_sensor": sensor}, connections)

        A control system then samples the sensor with ``sensor.sample()``. A model can
        be extended only before it is simulated or given to a composite model.

        Parameters
        ----------
        subsystems : dict[str, Subsystem]
            New subsystems by name, see `Model`.
        connections : dict[tuple[str, str], tuple[str, str]]
            New connections, see `Model`.

        """
        if self._combined or len(self._history):
            raise ValueError("A simulated or combined model cannot be extended")
        present = self.subsystems, self._wiring
        merged = self._merge(subsystems, connections)
        try:
            self._wire(*merged)
        except ValueError:
            self._wire(*present)  # The model stays as it was
            raise

    def _merge(
        self,
        subsystems: dict[str, Subsystem],
        connections: dict[tuple[str, str], tuple[str, str]],
    ) -> tuple[dict[str, Subsystem], Wiring]:
        """Add the subsystems and connections to the present ones."""
        for name in subsystems:
            check_name(name)
            if name in self.subsystems:
                raise ValueError(f"The model already has the subsystem {name}")
        subsystems = self.subsystems | subsystems
        if len({id(s) for s in subsystems.values()}) < len(subsystems):
            raise ValueError("The subsystems must be distinct")
        wiring = dict(self._wiring)
        for (target, inp), (src, out) in connections.items():
            if target not in subsystems or src not in subsystems:
                raise ValueError(
                    f"Connection {src}.{out} -> {target}.{inp} to an unknown subsystem"
                )
            if (subsystems[target], inp) in wiring:
                raise ValueError(f"The input {target}.{inp} is already connected")
            if subsystems[target] is self.dc_bus and subsystems[src] in self._dc_loads:
                raise ValueError(f"The load {src} is already connected to the DC bus")
            wiring[subsystems[target], inp] = (subsystems[src], out)
        return subsystems, wiring

    def _wire(self, subsystems: dict[str, Subsystem], wiring: Wiring) -> None:
        """Set the subsystems and group the connections by the source."""
        self.subsystems = subsystems
        self._wiring = wiring
        # Subsystems with states, which the solver integrates, and the number of states
        self._stateful = [
            (name, s, len(s.get_states()))
            for name, s in subsystems.items()
            if s.state is not None
        ]
        # Names of the real states by the index in the state vector, which is complex
        states = [
            (f"{name}.{attr}", attr in s.angles or not np.iscomplexobj(x))
            for name, s, _ in self._stateful
            for attr, x in vars(s.state).items()
            for _ in range(np.size(x))
        ]
        self._real = {k: name for k, (name, real) in enumerate(states) if real}
        self._outgoing: dict[Subsystem, list[tuple[Subsystem, str, str]]] = {
            s: [] for s in subsystems.values()
        }
        for (target, inp), (src, out) in wiring.items():
            if not (hasattr(target.inp, inp) and hasattr(src.out, out)):
                raise ValueError(
                    f"Invalid connection {type(src).__name__}.{out} -> "
                    f"{type(target).__name__}.{inp}"
                )
            self._outgoing[src].append((target, inp, out))
        # Subsystems without states whose outputs are not connected anywhere (e.g.,
        # sensors without dynamics) do not affect the integration. The DC buses read
        # the currents of their loads without connections.
        self._active = {
            s
            for s in subsystems.values()
            if s.state is not None or self._outgoing[s] or s in self._dc_loads
        }
        for name, subsystem in subsystems.items():
            for inp in subsystem.feedthrough:
                if not hasattr(subsystem.inp, inp):
                    raise ValueError(
                        f"Unknown input {inp} in the feedthrough of {name}"
                    )
        self._history = SignalHistory(subsystems.values())
        self._n_rhs = 0  # Evaluations of the derivatives
        # Evaluation plans of the outputs by the blocked converters, see `_plan`
        self._plans: dict[tuple[bool, ...], tuple[Plan, Plan]] = {}
        self._plan((False,) * len(self.converters))

    def _plan(self, blocked: tuple[bool, ...]) -> tuple[Plan, Plan]:
        """Evaluation plans of the outputs, given which converters are blocked: of all
        the subsystems and of those affecting the integration."""
        if blocked not in self._plans:
            converters = [c for c, b in zip(self.converters, blocked, strict=True) if b]
            order = self._sort(converters)
            active = self._active
            self._plans[blocked] = (
                [(s, self._outgoing[s]) for s in order],
                [
                    (s, [c for c in self._outgoing[s] if c[0] in active])
                    for s in order
                    if s in active
                ],
            )
        return self._plans[blocked]

    def _sort(self, blocked: list[Converter]) -> list[Subsystem]:
        """Order the subsystems by their direct dependencies, otherwise as given."""
        subsystems = list(self.subsystems.values())
        # Subsystems whose outputs each subsystem depends on directly
        deps: dict[Subsystem, set[Subsystem]] = {s: set() for s in subsystems}
        for src, targets in self._outgoing.items():
            for target, inp, _ in targets:
                if inp in target.feedthrough:
                    deps[target].add(src)
        # The voltage of a blocked converter depends on the ports of its loads, which
        # depend on the inputs of the loads
        for converter in blocked:
            loads = [converter.ac_load, converter.dc_load]
            for src, targets in self._outgoing.items():
                if src is not converter and any(t in loads for t, _, _ in targets):
                    deps[converter].add(src)
        order: list[Subsystem] = []
        while len(order) < len(subsystems):
            ready = [s for s in subsystems if s not in order and deps[s] <= set(order)]
            if not ready:
                raise ValueError("Loop in the direct dependencies of the subsystems")
            order.append(ready[0])
        return order

    def get_states(self) -> list[complex]:
        """Get the states of all subsystems as a list."""
        states: list[complex] = []
        for _, subsystem, _ in self._stateful:
            states.extend(subsystem.get_states())
        self._check_real(states, "value")
        return states

    def set_states(self, state_list: list[complex]) -> None:
        """Set the states from the complex state vector of the solver. The real states
        take the real part."""
        states = list(state_list)
        for k in self._real:
            states[k] = states[k].real
        index = 0
        for _, subsystem, _ in self._stateful:
            index = subsystem.set_states(states, index)

    def _check_real(self, x: list[complex], quantity: str) -> None:
        """Check that the values or the derivatives of the real states are real."""
        for k, name in self._real.items():
            if x[k].imag:
                raise ValueError(
                    f"The {quantity} of the real state {name} is complex. A complex "
                    "state must have a complex value when the model is created."
                )

    def set_outputs(self, t: float) -> None:
        """Compute the outputs and pass them to the connected inputs."""
        plan, _ = self._plan(tuple(c.blocked for c in self.converters))
        self._set_outputs(t, plan)

    def _set_outputs(self, t: float, plan: Plan) -> None:
        """Compute the outputs and pass them to the inputs according to the plan."""
        for subsystem, outgoing in plan:
            subsystem.set_outputs(t)
            for target, inp, out in outgoing:
                setattr(target.inp, inp, getattr(subsystem.out, out))

    def _check_outputs(self, t: float, plan: Plan) -> None:
        """Check that the outputs do not depend on the inputs computed after them, i.e.,
        that the direct dependencies are declared, see `Subsystem`."""
        late_inputs: dict[Subsystem, list[str]] = {}
        computed: set[Subsystem] = set()
        for source, outgoing in plan:
            computed.add(source)
            for target, inp, _ in outgoing:
                if target in computed:
                    late_inputs.setdefault(target, []).append(inp)
        for subsystem, inputs in late_inputs.items():
            # The outputs are computed again in a copy, so the model does not change
            other = copy(subsystem)
            other.out = deepcopy(subsystem.out)
            other.set_outputs(t)
            for name in get_field_names(subsystem.out):
                x, y = getattr(subsystem.out, name), getattr(other.out, name)
                if not _is_close(x, y):
                    cls = type(subsystem).__name__
                    raise ValueError(
                        f"{cls}.{name} depends directly on {' or '.join(inputs)}, "
                        f"which is not in {cls}.feedthrough"
                    )

    def rhs(self, t: float, state_list: list[complex]) -> list[complex]:
        """Compute complete state derivative list for the solver."""
        self.set_states(state_list)
        plan, active = self._plan(tuple(c.blocked for c in self.converters))
        self._n_rhs += 1
        # The first evaluation is at the initial point, so the second one is checked
        if self._n_rhs % _CHECK_PERIOD == 2:
            self._set_outputs(t, plan)
            self._check_outputs(t, plan)
        else:  # Only the subsystems affecting the integration, see `_wire`
            self._set_outputs(t, active)
        rhs_list: list[complex] = []
        for name, subsystem, n in self._stateful:
            d_states = subsystem.rhs(t)
            if len(d_states) != n:
                raise ValueError(
                    f"{name} has {n} states but {len(d_states)} derivatives"
                )
            rhs_list.extend(d_states)
        self._check_real(rhs_list, "derivative")
        return rhs_list

    def save(self, t: float) -> None:
        """Save the present signals of the subsystems."""
        self._history.save(t)

    def save_arrays(
        self, t: np.ndarray, signals: dict[Subsystem, dict[str, np.ndarray]]
    ) -> None:
        """
        Save signals computed outside the model, e.g., in compiled code.

        Parameters
        ----------
        t : ndarray, shape (N,)
            Time (s).
        signals : dict[Subsystem, dict[str, ndarray]]
            All the signals of each subsystem by name, the first axis being the time.

        """
        self._history.save_arrays(t, signals)

    def get_time_series(self) -> tuple[np.ndarray, dict[Subsystem, SimpleNamespace]]:
        """Get the time and the time series of the subsystems."""
        t, ts = self._history.get_arrays()
        for subsystem, signals in ts.items():
            subsystem.post_process(signals)
        return t, ts


# %%
class ModelTimeSeries:
    """
    Time series of the simulation results.

    The time series of each subsystem is stored as an attribute by the name of the
    subsystem in the model (e.g., `machine`). It contains the inputs, states, and
    outputs of the subsystem.

    Parameters
    ----------
    mdl : Model
        Model whose subsystems the time series cover.
    ts : tuple[ndarray, dict[Subsystem, SimpleNamespace]], optional
        Time and time series from the simulated composite model that contains the model,
        see `Model.get_time_series`. Defaults to None, in which case they are taken from
        the model itself.

    """

    def __init__(
        self,
        mdl: Model,
        ts: tuple[np.ndarray, dict[Subsystem, SimpleNamespace]] | None = None,
    ) -> None:
        self.t, signals = mdl.get_time_series() if ts is None else ts
        for name, subsystem in mdl.subsystems.items():
            setattr(self, name, signals[subsystem])

    def __getattr__(self, name: str) -> Any:
        """Declare the time series of the subsystems for type checkers."""
        raise AttributeError(
            f"{type(self).__name__!r} object has no attribute {name!r}"
        )
