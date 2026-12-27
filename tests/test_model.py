"""Tests for the model base class with custom subsystems."""

from collections.abc import Callable, MutableMapping
from dataclasses import dataclass
from math import pi
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest

from motulator.common.model import (
    CompositeModel,
    DCBus,
    Model,
    ModelTimeSeries,
    Sensor,
    Simulation,
    Subsystem,
    ThreePhaseSource,
)
from motulator.drive.model import (
    MechanicalSystem,
    SynchronousMachine,
    SynchronousMachinePars,
    TwoMassMechanicalSystem,
    VoltageSourceConverter,
)

K = 10.0  # Slope of the ramp load torque (Nm/s)
B_L = 0.1  # Friction coefficient (Nm/(rad/s))


@dataclass
class _Outputs:
    tau_L: float = 0.0


class _RampTorque(Subsystem):
    """Load torque increasing linearly with time."""

    def __init__(self) -> None:
        self.inp = None
        self.out = _Outputs()
        self.state = None

    def set_outputs(self, t: float) -> None:
        self.out.tau_L = K * t


def mechanics(two_mass: bool) -> MechanicalSystem | TwoMassMechanicalSystem:
    """Mechanical system with friction, initially rotating."""
    if two_mass:
        mech = TwoMassMechanicalSystem(J_M=0.01, J_L=0.01, K_S=100.0, C_S=0.1, B_L=B_L)
        mech.state.w_L = 5.0
    else:
        mech = MechanicalSystem(J=0.02, B_L=B_L)
    mech.state.w_M = 5.0
    return mech


def loaded(mech: Subsystem) -> Model:
    """Mechanical system loaded by the ramp torque."""
    load = _RampTorque()
    connections = {("mechanics", "tau_L"): ("load", "tau_L")}
    return Model(None, {"load": load, "mechanics": mech}, connections)


@pytest.mark.parametrize("two_mass", [False, True])
@pytest.mark.parametrize("connected", [False, True])
def test_load_torque_in_results(two_mass: bool, connected: bool) -> None:
    """The total load torque in the results consists of the friction, whose coefficient
    can be changed between the runs, and the load torque, which is either connected from
    another subsystem or an external function of time."""
    mech = mechanics(two_mass)
    if connected:
        mdl = loaded(mech)
    else:
        mech.set_external_load_torque(lambda t: K * t)
        mdl = Model(None, {"mechanics": mech}, {})
    sim = Simulation(mdl, show_progress=False)
    n = len(sim.simulate(0.05).mdl.t)
    mech.B_L = 2 * B_L
    res = sim.simulate(0.1)
    ts = res.mdl.mechanics
    w = ts.w_L if two_mass else ts.w_M
    friction = np.where(np.arange(len(res.mdl.t)) < n, B_L, 2 * B_L) * w
    assert ts.tau_L == pytest.approx(K * res.mdl.t)
    assert ts.tau_L_tot == pytest.approx(friction + K * res.mdl.t)
    assert ts.w_M[-1] < ts.w_M[0]  # Decelerates under the load


def test_shared_subsystem_under_different_names() -> None:
    """A subsystem shared by the models of a composite is integrated once, and its
    results, computed with the complete wiring, are the same under its name in each
    model."""
    mech = mechanics(two_mass=False)
    mdl = CompositeModel({"a": loaded(mech), "b": Model(None, {"rotor": mech}, {})})
    assert len(mdl.get_states()) == 2
    res = Simulation(mdl, show_progress=False).simulate(0.05)
    assert res.mdl.b.rotor is res.mdl.a.mechanics
    ts = res.mdl.b.rotor
    assert ts.tau_L == pytest.approx(K * res.mdl.t)  # Connected in model a only
    assert ts.tau_L_tot == pytest.approx(B_L * ts.w_M + K * res.mdl.t)
    assert ts.w_M[-1] < ts.w_M[0]  # Loaded through a


def test_model_alone_and_in_composite() -> None:
    """The models of a composite model can also be simulated alone, but they must be at
    the same time when the composite model is simulated."""

    def simulate(mdl: Model, t_stop: float) -> Any:
        return Simulation(mdl, show_progress=False).simulate(t_stop).mdl

    def speed(t: np.ndarray) -> np.ndarray:
        """Speed decreasing due to the friction, see `mechanics`."""
        return 5.0 * np.exp(-B_L / 0.02 * t)

    a, b = (Model(None, {"mechanics": mechanics(two_mass=False)}, {}) for _ in range(2))
    simulate(a, 0.01)
    simulate(b, 0.01 + 1e-12)  # Rounding error
    composite = CompositeModel({"a": a, "b": b})
    ts = simulate(composite, 0.02)
    assert ts.t[0] == pytest.approx(0.01) and ts.t[-1] == 0.02
    assert ts.a.mechanics.w_M == pytest.approx(speed(ts.t))
    assert ts.b.mechanics.w_M == pytest.approx(speed(ts.t))
    ts = simulate(a, 0.0200005)
    assert ts.mechanics.w_M == pytest.approx(speed(ts.t))
    with pytest.raises(ValueError, match="same time"):
        simulate(composite, 0.04)


class _Resistor(Subsystem):
    """Resistor connected to a DC bus."""

    feedthrough = frozenset({"u_dc"})

    def __init__(self, R: float) -> None:
        self.R = R
        self.inp = SimpleNamespace(u_dc=0.0)
        self.out = SimpleNamespace(i_dc=0.0)
        self.state = None

    def set_outputs(self, t: float) -> None:
        self.out.i_dc = -self.inp.u_dc / self.R


@pytest.mark.parametrize("composite", [False, True])
def test_dc_bus_loads(composite: bool) -> None:
    """The loads of a DC bus discharge it and are in the results by their names. The
    loads of a DC bus shared by the models of a composite model are connected once."""
    C_dc, u_dc, R = 1e-3, 600.0, 20.0
    loads: dict[str, Subsystem] = {"a": _Resistor(R), "b": _Resistor(R)}
    dc_bus = DCBus(C_dc, u_dc, loads)
    loads["c"] = loads["a"]  # The DC bus has its own copy of the loads
    mdl = Model(None, {}, {}, dc_bus=dc_bus)
    if composite:
        mdl = CompositeModel({"x": mdl, "y": Model(None, {}, {}, dc_bus=dc_bus)})
    res = Simulation(mdl, show_progress=False).simulate(0.02)
    ts = res.mdl.x if composite else res.mdl
    # Two resistors in parallel
    u_dc_exact = u_dc * np.exp(-res.mdl.t / (R / 2 * C_dc))
    assert ts.dc_bus.u_dc == pytest.approx(u_dc_exact, rel=1e-3)
    assert ts.a.i_dc == pytest.approx(-ts.dc_bus.u_dc / R)


def test_dc_bus_errors() -> None:
    """Invalid uses of a DC bus and its loads are errors."""
    C_dc, u_dc = 1e-3, 600.0
    dc_bus = DCBus(C_dc, u_dc, loads={"a": _Resistor(20.0)})
    with pytest.raises(ValueError):  # The output i_dc is missing
        DCBus(C_dc, u_dc, loads={"sensor": Sensor()})
    assert not isinstance(dc_bus.loads, MutableMapping)  # No loads afterward
    with pytest.raises(ValueError):  # The name of a load is in use
        Model(None, {"a": Sensor()}, {}, dc_bus=dc_bus)
    with pytest.raises(ValueError):  # The DC bus reads the current of its load
        Model(None, {}, {("dc_bus", "i_dc"): ("a", "i_dc")}, dc_bus=dc_bus)
    with pytest.raises(ValueError):  # The DC bus is given as dc_bus
        Simulation(Model(None, {"bus": DCBus(C_dc, u_dc)}, {}))
    converter = VoltageSourceConverter()
    with pytest.raises(ValueError):  # Unknown input
        connections = {("converter", "x"): ("dc_bus", "u_dc")}
        Model(converter, {"converter": converter}, connections, dc_bus=dc_bus)
    assert not dc_bus.converters  # A failed model is not connected to the DC bus


def test_extend() -> None:
    """Subsystems and connections can be added to a model, e.g., a sensor of a load
    current, until the model is simulated or combined with other models. A failed
    extension leaves the model as it was."""
    dc_bus = DCBus(C_dc=1e-3, u_dc=600.0, loads={"load": _Resistor(10.0)})
    mdl = Model(None, {}, {}, dc_bus=dc_bus)
    sensor = Sensor(gain=2.0)
    for connections in (
        {("sensor", "x"): ("load", "i")},  # Unknown output
        {("sensor", "x"): ("battery", "i_dc")},  # Unknown subsystem
        {("load", "u_dc"): ("sensor", "y")},  # Input already connected
    ):
        with pytest.raises(ValueError):
            mdl.extend({"sensor": sensor}, connections)
    with pytest.raises(ValueError):  # Name in use
        mdl.extend({"load": Sensor()}, {})
    mdl.extend({"sensor": sensor}, {("sensor", "x"): ("load", "i_dc")})
    mdl.set_outputs(0.0)
    assert sensor.sample() == pytest.approx(-120.0)
    res = Simulation(mdl, show_progress=False).simulate(1e-3)
    assert res.mdl.sensor.y == pytest.approx(res.mdl.load.i_dc)
    other = Model(None, {}, {}, dc_bus=dc_bus)
    for model in (mdl, other, CompositeModel({"other": other})):
        with pytest.raises(ValueError):  # Simulated or combined
            model.extend({"new": Sensor()}, {})


def test_conflicting_connections() -> None:
    """The models of a composite model cannot connect different sources to the same
    input of a shared subsystem."""
    dc_bus = DCBus(C_dc=1e-3, u_dc=600.0)
    connections = {("dc_bus", "i_dc"): ("sensor", "y")}
    models = {
        k: Model(None, {"sensor": Sensor()}, connections, dc_bus=dc_bus) for k in "ab"
    }
    with pytest.raises(ValueError):
        CompositeModel(models)


@dataclass(slots=True)
class _LadderInputs:
    u: Callable[[float], list[float] | float]


@dataclass
class _LadderOutputs:
    z: np.ndarray


@dataclass
class _LadderStates:
    x: np.ndarray
    y: np.ndarray


class _Ladder(Subsystem):
    """Complex and real states as arrays. The input list and output array are updated in
    place."""

    def __init__(self, d_y: complex = 2.0) -> None:
        self.u = [0.0, 0.0]
        self.inp = _LadderInputs(self._compute_input)
        self.state = _LadderStates(
            np.array([1 + 1j, 2], dtype=np.complex64), np.array([0, 1])
        )
        self.out = _LadderOutputs(2 * self.state.x)
        self.d_y = d_y

    def _compute_input(self, t: float) -> list[float]:
        self.u[:] = [3 * t, 3 * t]
        return self.u

    def set_outputs(self, t: float) -> None:
        self.out.z[:] = 2 * self.state.x

    def rhs(self, t: float) -> list[complex]:
        return [1j, 1.0, self.d_y, 0.5]


def test_signals_are_saved() -> None:
    """The inputs, states, and outputs of a subsystem are in the results, also after the
    simulation is continued, with the real signals as real numbers. Changing the results
    does not change the saved signals."""
    sim = Simulation(Model(None, {"ladder": _Ladder()}, {}), show_progress=False)
    sim.simulate(0.05, N_eval=600).mdl.ladder.y[:] = 0
    res = sim.simulate(0.1, N_eval=600)
    t, ts = res.mdl.t, res.mdl.ladder
    assert t[0] == 0 and t[-1] == pytest.approx(0.1, abs=1e-4) and len(t) == 1200
    assert ts.u == pytest.approx(np.column_stack((3 * t, 3 * t)))
    assert ts.x == pytest.approx(np.column_stack((1 + 1j + 1j * t, 2 + t)))
    assert ts.z == pytest.approx(2 * ts.x)
    assert ts.y == pytest.approx(np.column_stack((2 * t, 1 + 0.5 * t)))
    assert ts.y.dtype == float


def test_empty_results() -> None:
    """The results of a run without solution points have all the signals."""
    sim = Simulation(Model(None, {"ladder": _Ladder()}, {}), show_progress=False)
    ts = sim.simulate(0.0).mdl.ladder
    assert ts.x.shape == ts.y.shape == ts.z.shape == (0, 2) and ts.u.size == 0


def test_signals_given_as_arrays() -> None:
    """Signals computed outside the model continue the saved signals."""
    ladder = _Ladder()
    mdl = Model(None, {"ladder": ladder}, {})
    sim = Simulation(mdl, show_progress=False)
    n = len(sim.simulate(0.01).mdl.t)
    x = np.ones((3, 2))
    for t, y in (([], x[:0]), ([0.01, 0.02, 0.03], x)):
        mdl.save_arrays(np.array(t), {ladder: dict.fromkeys("uxyz", y)})
    for t, y in ((3, (4, 2)), (0, (3, 0)), (3, (3, 1)), ((3, 1), (3, 2))):
        with pytest.raises(ValueError, match="samples|shape"):
            mdl.save_arrays(np.ones(t), {ladder: dict.fromkeys("uxyz", np.ones(y))})
    ts = ModelTimeSeries(mdl)
    assert ts.t[n:] == pytest.approx([0.01, 0.02, 0.03])
    np.testing.assert_array_equal(ts.ladder.y[n:], x)


@pytest.mark.parametrize("in_solver", [False, True])
def test_failure_keeps_model_consistent(in_solver: bool) -> None:
    """After a failure in the solver or in saving, all the signals have the same length,
    and the states correspond to the time of the model."""

    def fail(t: float) -> float:
        if t > 0.025:
            raise FloatingPointError
        return 0.0

    ladder, mech = _Ladder(), mechanics(two_mass=False)
    if in_solver:
        mech.set_external_load_torque(fail)
    else:
        ladder.inp.u = fail  # Evaluated only when saved
    mdl = Model(None, {"mechanics": mech, "ladder": ladder}, {})
    with pytest.warns(RuntimeWarning, match="Simulation stopped"):
        res = Simulation(mdl, show_progress=False).simulate(0.1, N_eval=10)
    assert not res.success
    assert res.mdl.t == pytest.approx([] if in_solver else [0.0, 0.01, 0.02])
    assert len(res.mdl.mechanics.w_M) == len(res.mdl.ladder.x) == len(res.mdl.t)
    assert ladder.state.y[0] == pytest.approx(2 * mdl.t0)


def test_real_states_stay_real() -> None:
    """A state that is real when the model is created rejects a complex derivative and a
    complex value. A value with a zero imaginary part is accepted as a real number."""
    sim = Simulation(Model(None, {"ladder": _Ladder(1j)}, {}), show_progress=False)
    with pytest.raises(ValueError, match="derivative of the real state ladder.y"):
        sim.simulate(0.1)
    ladder = _Ladder()
    sim = Simulation(Model(None, {"ladder": ladder}, {}), show_progress=False)
    ladder.state.y = np.array([1j, 1])
    with pytest.raises(ValueError, match="value of the real state ladder.y"):
        sim.simulate(0.1)
    ladder.state.y = np.array([0j, 1])
    sim.simulate(0.0)
    assert ladder.state.y.dtype == float


def test_wiring_is_checked() -> None:
    """The names must be valid and the subsystems distinct, and the connections must
    refer to the subsystems of the model and to their existing signals."""
    load, mech = _RampTorque(), MechanicalSystem(J=1.0)
    for name in ("t", "_mech", "1", "a.b"):
        with pytest.raises(ValueError):  # Invalid name
            Model(None, {name: mech}, {})
    with pytest.raises(ValueError):  # The same subsystem under two names
        Model(None, {"a": mech, "b": mech}, {})
    with pytest.raises(ValueError):  # Unknown subsystem
        Model(None, {"load": load}, {("mechanics", "tau_L"): ("load", "tau_L")})
    with pytest.raises(ValueError):  # Nonexistent input
        Model(None, {"load": load, "mech": mech}, {("mech", "tau"): ("load", "tau_L")})


@dataclass
class _Signal:
    x: float = 0.0


class _Gain(Subsystem):
    """Output equal to the input, i.e., a direct dependency."""

    feedthrough = frozenset({"x"})

    def __init__(self) -> None:
        self.inp = _Signal()
        self.out = _Signal()
        self.state = None

    def set_outputs(self, t: float) -> None:
        self.out.x = self.inp.x


def test_direct_dependencies_order_the_evaluation() -> None:
    """A subsystem is evaluated after the sources of the inputs its outputs depend on
    directly, wherever it is listed, and a loop of direct dependencies is rejected."""
    a, b = _Gain(), _Gain()
    mdl = Model(None, {"b": b, "a": a}, {("b", "x"): ("a", "x")})
    a.inp.x = 1.0
    mdl.set_outputs(0.0)
    assert b.out.x == 1.0
    with pytest.raises(ValueError):  # Loop
        Model(None, {"a": a, "b": b}, {("a", "x"): ("b", "x"), ("b", "x"): ("a", "x")})


@dataclass
class _FrictionInputs:
    w_M: float = 0.0


@dataclass
class _FrictionOutputs:
    tau: np.ndarray
    tau_L: float = 0.0


class _Friction(Subsystem):
    """Friction torques of two bearings in an array updated in place, and their sum. The
    friction starts at `t_on`."""

    def __init__(self, t_on: float) -> None:
        self.t_on = t_on
        self.inp = _FrictionInputs()
        self.out = _FrictionOutputs(np.zeros(2))
        self.state = None

    def set_outputs(self, t: float) -> None:
        self.out.tau[:] = 0.5 * B_L * self.inp.w_M if t >= self.t_on else 0.0
        self.out.tau_L = self.out.tau.sum()


@pytest.mark.parametrize(("t_on", "t_stop"), [(0.0, 1e-3), (0.05, 0.1)])
@pytest.mark.parametrize("connected", [False, True])
def test_undeclared_direct_dependency(
    t_on: float, t_stop: float, connected: bool
) -> None:
    """A direct dependency missing from `feedthrough` stops the simulation if the
    friction is computed before the speed, also if the friction is only saved."""

    def simulate(friction_first: bool, declared: bool, N_eval: int = 0) -> Any:
        friction, mech = _Friction(t_on), mechanics(two_mass=False)
        if declared:
            friction.feedthrough = frozenset({"w_M"})
        subsystems: dict[str, Subsystem] = {"friction": friction, "mechanics": mech}
        if not friction_first:
            subsystems = dict(reversed(subsystems.items()))
        connections = {("friction", "w_M"): ("mechanics", "w_M")}
        if connected:
            connections["mechanics", "tau_L"] = ("friction", "tau_L")
        mdl = Model(None, subsystems, connections)
        return Simulation(mdl, show_progress=False).simulate(t_stop, N_eval).mdl

    for friction_first, declared in ((True, True), (False, False)):
        ts = simulate(friction_first, declared)
        # The mechanical system has an equal friction, but from the beginning
        t_friction = ts.t + connected * np.maximum(ts.t - t_on, 0)
        w_M = 5.0 * np.exp(-B_L / 0.02 * t_friction)
        assert ts.mechanics.w_M == pytest.approx(w_M, rel=1e-3)
        tau_L = B_L * ts.mechanics.w_M * (ts.t >= t_on)
        assert ts.friction.tau_L == pytest.approx(tau_L)
    # Detected also with a single saved point
    with pytest.raises(ValueError, match=r"_Friction\.tau depends directly on w_M"):
        simulate(friction_first=True, declared=False, N_eval=1)


class _NoisyMechanics(MechanicalSystem):
    """Speed whose numerical error differs between the evaluations."""

    n = 0  # Evaluations

    def set_outputs(self, t: float) -> None:
        super().set_outputs(t)
        self.n += 1
        self.out.w_M *= 1 + 1e-7 * (-1) ** self.n


def test_output_check_does_not_change_model() -> None:
    """The check of the direct dependencies accepts small numerical errors and does not
    change the subsystems."""
    mech, load = _NoisyMechanics(J=0.02), _Gain()
    mech.state.w_M = 5.0
    connections = {("load", "x"): ("mech", "w_M"), ("mech", "tau_L"): ("load", "x")}
    mdl = Model(None, {"mech": mech, "load": load}, connections)
    states = mdl.get_states()
    for _ in range(250):
        mdl.rhs(0.0, states)
    assert mech.n == 250


def test_listing_order_does_not_affect_results() -> None:
    """A machine with core losses listed before the voltage source, which its current
    depends on directly, gives the same results as listed after it, in the simulation
    and in the post-processing."""

    def simulate(machine_first: bool) -> Any:
        par = SynchronousMachinePars(
            n_p=2, R_s=1.0, L_d=0.01, L_q=0.02, psi_f=0.1, G_c=0.01
        )
        machine = SynchronousMachine(par)
        ac_source = ThreePhaseSource(w_g=2 * pi * 50, e_g=100.0)
        subsystems = {"machine": machine, "ac_source": ac_source}
        if not machine_first:
            subsystems = dict(reversed(subsystems.items()))
        connections = {("machine", "u_s_ab"): ("ac_source", "e_g_ab")}
        mdl = Model(None, subsystems, connections)
        return Simulation(mdl, show_progress=False).simulate(5e-3)

    res, res_first = simulate(False), simulate(True)
    np.testing.assert_array_equal(res_first.mdl.t, res.mdl.t)
    np.testing.assert_array_equal(res_first.mdl.machine.i_s_ab, res.mdl.machine.i_s_ab)
    np.testing.assert_array_equal(res_first.mdl.machine.u_s_ab, res.mdl.machine.u_s_ab)


class _WrongDerivatives(MechanicalSystem):
    """Number of derivatives differing from the number of states."""

    def __init__(self, n: int) -> None:
        super().__init__(J=1.0)
        self.n = n

    def rhs(self, t: float) -> list[complex]:
        return [0.0] * (2 if t < 0.005 else self.n)


def test_invalid_subsystems_are_rejected() -> None:
    """A wrong number of derivatives and an unknown direct dependency stop the
    simulation, which would otherwise give wrong results."""
    subsystems: dict[str, Subsystem] = {
        "a": _WrongDerivatives(1),
        "b": _WrongDerivatives(3),
    }
    with pytest.raises(ValueError, match="a has 2 states but 1 derivatives"):
        Simulation(Model(None, subsystems, {}), show_progress=False).simulate(0.01)
    mechanics = MechanicalSystem(J=1.0)
    mechanics.feedthrough = frozenset({"tau"})
    with pytest.raises(ValueError, match="Unknown input tau"):
        Model(None, {"mechanics": mechanics}, {})


def test_solver_settings() -> None:
    """The maximum step size, the method, and the tolerances are passed to the
    solver."""

    def solve(**settings: Any) -> np.ndarray:
        mdl = loaded(mechanics(two_mass=True))
        sim = Simulation(mdl, show_progress=False, **settings)
        return np.diff(sim.simulate(0.5).mdl.t)

    assert np.max(solve(max_step=2e-3)) == pytest.approx(2e-3)
    steps = solve(max_step=0.1)
    for settings in ({"method": "RK23"}, {"rtol": 1e-6}, {"atol": 1e-3}):
        assert len(solve(max_step=0.1, **settings)) != len(steps)


def test_stop_time() -> None:
    """The stop time is finite and not earlier than the time of the model."""
    sim = Simulation(Model(None, {"m": MechanicalSystem(J=1.0)}, {}), None, False)
    sim.simulate(0.01)
    for t_stop in (0.005, float("nan"), float("inf")):
        with pytest.raises(ValueError, match="later t_stop"):
            sim.simulate(t_stop)
