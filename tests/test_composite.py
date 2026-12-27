"""
Tests for models sharing a DC bus and simulated with several control systems.

The closed-loop tests check the power balance of a drive with a diode bridge or an
active front end, whose control systems have different sampling periods, with loose
tolerances.

"""

from math import pi

import numpy as np
import pytest
from helpers import grid_source, ipmsm_par, sm_drive, speed_control, time_average

import motulator.drive.control.sm as sm_control
from motulator.common.model import CompositeModel, DCBus, Simulation
from motulator.drive import model as drive_model
from motulator.grid import control as grid_control
from motulator.grid import model as grid_model

U_DC = 650.0
C_DC = 470e-6
L_F = 15e-3
T_S_GRID, T_S_DRIVE, T_START_DRIVE = 100e-6, 125e-6, 40e-6
T_STOP = 0.4


def grid_system(
    afe: grid_model.VoltageSourceConverter, dc_bus: DCBus
) -> grid_model.GridConverterSystem:
    """Grid converter system of the active front end."""
    return grid_model.GridConverterSystem(
        afe, grid_model.LFilter(L_f=L_F), grid_source(), dc_bus=dc_bus
    )


def afe_ctrl() -> grid_control.GridConverterControlSystem:
    """Grid-following control with DC-bus voltage control."""
    inner_ctrl = grid_control.CurrentVectorController(
        grid_control.CurrentReferenceGenerator(i_max=10.0),
        grid_control.CurrentController(L=L_F),
        T_s=T_S_GRID,
    )
    dc_ctrl = grid_control.DCBusVoltageController(C_dc=C_DC, alpha_dc=2 * pi * 50)
    ctrl = grid_control.GridConverterControlSystem(inner_ctrl, dc_ctrl)
    ctrl.set_dc_bus_voltage_ref(U_DC)
    ctrl.set_reactive_power_ref(0)
    return ctrl


class VaryingSamplingPeriod(sm_control.VectorControlSystem):
    """Vector control whose sampling period doubles at `t_change`."""

    def __init__(
        self, vector_ctrl: sm_control.CurrentVectorController, t_change: float
    ) -> None:
        super().__init__(
            vector_ctrl, sm_control.SpeedController(J=0.015, alpha_s=2 * pi * 4)
        )
        self.cvc = vector_ctrl
        self.t_change = t_change
        self.T_s0 = vector_ctrl.T_s

    def compute_output(self, fbk):
        self.cvc.T_s = self.T_s0 if self.t < self.t_change else 2 * self.T_s0
        return super().compute_output(fbk)


def ipmsm_cvc(
    T_s: float, t_change: float | None = None
) -> sm_control.VectorControlSystem:
    """Sensorless current-vector control of the IPMSM."""
    par = ipmsm_par()
    reference_gen = sm_control.ReferenceGenerator(par, i_s_max=9.0)
    vector_ctrl = sm_control.CurrentVectorController(par, reference_gen, T_s=T_s)
    if t_change is not None:
        return VaryingSamplingPeriod(vector_ctrl, t_change)
    return speed_control(vector_ctrl)


@pytest.mark.parametrize("pwm", [False, True])
def test_composite_of_one_model_equals_model(pwm: bool) -> None:
    """A composite of a single model gives the same results as the model alone."""

    def simulate(composite: bool) -> drive_model.SimulationResults:
        modulator = drive_model.CarrierComparison() if pwm else None
        conv = drive_model.VoltageSourceConverter(modulator=modulator)
        dc_bus = DCBus(C_dc=C_DC, u_dc=U_DC)
        dc_bus.set_external_dc_current(lambda t: (t > 0.05) * 5)
        mdl = sm_drive(converter=conv, dc_bus=dc_bus)
        ctrl = ipmsm_cvc(T_S_DRIVE)
        ctrl.set_speed_ref(lambda t: (t > 0.02) * 50.0)
        if not composite:
            return Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.1)
        sim = Simulation(CompositeModel({"drive": mdl}), {"drive": ctrl})
        res = sim.simulate(t_stop=0.1)
        return drive_model.SimulationResults(res.mdl.drive, res.ctrl.drive)

    ref, res = simulate(False), simulate(True)
    assert res.ctrl.t.shape == ref.ctrl.t.shape
    np.testing.assert_array_equal(res.mdl.t, ref.mdl.t)
    np.testing.assert_array_equal(res.mdl.dc_bus.u_dc, ref.mdl.dc_bus.u_dc)
    np.testing.assert_array_equal(res.mdl.converter.u_dc, ref.mdl.dc_bus.u_dc)
    np.testing.assert_array_equal(res.mdl.converter.u_c_ab, ref.mdl.converter.u_c_ab)
    np.testing.assert_array_equal(res.mdl.machine.w_M, ref.mdl.machine.w_M)


def test_diode_bridge_front_end() -> None:
    """The diode bridge, which has no control system, feeds the drive."""
    dc_bus = DCBus(C_dc=235e-6, u_dc=np.sqrt(2) * 400)
    grid_sys = grid_model.GridConverterSystem(
        grid_model.DiodeBridge(),
        grid_model.LFilter(L_f=0.5e-3),
        grid_source(),
        dc_bus=dc_bus,
    )
    drive_sys = sm_drive(converter=drive_model.VoltageSourceConverter(), dc_bus=dc_bus)
    mdl = CompositeModel({"grid": grid_sys, "drive": drive_sys})
    ctrl = ipmsm_cvc(T_S_DRIVE)
    ctrl.set_speed_ref(lambda t: (t > 0.02) * 100.0)
    drive_sys.mechanics.set_external_load_torque(lambda t: (t > 0.1) * 7.0)
    res = Simulation(mdl, {"drive": ctrl}, show_progress=False).simulate(t_stop=0.3)
    assert res.success
    assert res.ctrl.grid is None

    # Averages over the last 100 ms
    t, grid_ts, drive_ts = res.mdl.t, res.mdl.grid, res.mdl.drive
    np.testing.assert_array_equal(grid_ts.converter.u_dc, drive_ts.dc_bus.u_dc)
    u_dc = time_average(drive_ts.dc_bus.u_dc, t, 0.2)
    p_g = 1.5 * np.real(grid_ts.ac_filter.e_g_ab * np.conj(grid_ts.ac_filter.i_g_ab))
    p_g = -time_average(p_g, t, 0.2)
    p_M = time_average(drive_ts.machine.tau_M * drive_ts.machine.w_M, t, 0.2)
    w_M = time_average(drive_ts.machine.w_M, t, 0.2)

    assert 1.35 * 400 * 0.95 < u_dc < np.sqrt(2) * 400  # Between the mean and peak
    assert np.max(grid_ts.converter.i_dc_int) < 1e-3  # The diodes only rectify
    assert w_M == pytest.approx(100.0, rel=0.05)  # Still recovering from the load step
    # The grid power covers the mechanical power and the losses
    assert p_g == pytest.approx(p_M, rel=0.15) and p_g > p_M > 0.9 * 7.0 * 100.0


def test_active_front_end_drive() -> None:
    """The grid power balances the mechanical power through the shared DC bus."""
    afe = grid_model.VoltageSourceConverter(U_DC)
    inv = drive_model.VoltageSourceConverter(U_DC)
    dc_bus = DCBus(C_dc=C_DC, u_dc=U_DC)
    grid_sys = grid_system(afe, dc_bus)
    drive_sys = sm_drive(converter=inv, dc_bus=dc_bus)
    mdl = CompositeModel({"grid": grid_sys, "drive": drive_sys})

    ctrl_g, ctrl_m = afe_ctrl(), ipmsm_cvc(T_S_DRIVE)
    w_M_ref, tau_L = 100.0, 7.0
    ctrl_m.set_speed_ref(lambda t: (t > 0.02) * w_M_ref)
    drive_sys.mechanics.set_external_load_torque(lambda t: (t > 0.15) * tau_L)

    # The sampling instants coincide every 500 µs, exercising their merging
    sim = Simulation(mdl, {"grid": ctrl_g, "drive": ctrl_m}, show_progress=False)
    res = sim.simulate(t_stop=T_STOP)
    assert res.success

    # The control systems run at their own sampling instants, which are all included in
    # the model time series
    t_g, t_m = res.ctrl.grid.t, res.ctrl.drive.t
    assert np.allclose(np.diff(t_g), T_S_GRID) and t_g[0] == 0
    assert np.allclose(np.diff(t_m), T_S_DRIVE) and t_m[0] == 0
    assert np.all(np.isin(np.round(t_g, 10), np.round(res.mdl.t, 10)))
    assert np.all(np.isin(np.round(t_m, 10), np.round(res.mdl.t, 10)))

    # Averages over the last 50 ms
    t, grid_ts, drive_ts = res.mdl.t, res.mdl.grid, res.mdl.drive
    p_g = 1.5 * np.real(grid_ts.ac_filter.e_g_ab * np.conj(grid_ts.ac_filter.i_g_ab))
    p_mech = drive_ts.machine.tau_M * drive_ts.machine.w_M
    p_loss = 1.5 * 3.6 * np.abs(drive_ts.machine.i_s_ab) ** 2
    w_M = time_average(drive_ts.machine.w_M, t, T_STOP - 0.05)
    u_dc = time_average(drive_ts.dc_bus.u_dc, t, T_STOP - 0.05)
    p_drive = time_average(p_mech + p_loss, t, T_STOP - 0.05)

    assert w_M == pytest.approx(w_M_ref, rel=0.02)
    assert u_dc == pytest.approx(U_DC, rel=0.01)
    assert p_drive == pytest.approx(tau_L * w_M_ref, rel=0.2)
    assert -time_average(p_g, t, T_STOP - 0.05) == pytest.approx(p_drive, rel=0.03)


def test_simulation_continues_between_calls() -> None:
    """Two consecutive runs give the same result as a single run."""

    def simulate(t_stops: list[float]) -> np.ndarray:
        # PWM with dead time on both sides, whose blanking state continues across the
        # sampling periods
        afe = grid_model.VoltageSourceConverter(
            U_DC, grid_model.CarrierComparison(t_d=2e-6)
        )
        inv = drive_model.VoltageSourceConverter(
            U_DC, drive_model.CarrierComparison(t_d=2e-6)
        )
        dc_bus = DCBus(C_dc=C_DC, u_dc=U_DC)
        grid_sys = grid_system(afe, dc_bus)
        drive_sys = sm_drive(converter=inv, dc_bus=dc_bus)
        mdl = CompositeModel({"grid": grid_sys, "drive": drive_sys})
        ctrl_g, ctrl_m = afe_ctrl(), ipmsm_cvc(T_S_DRIVE)
        ctrl_m.set_speed_ref(50.0)
        # The first run stops at a sampling instant of the grid-side control, in the
        # middle of a switching period of the machine-side converter
        sim = Simulation(
            mdl,
            {"grid": ctrl_g, "drive": ctrl_m},
            show_progress=False,
            t_start={"drive": T_START_DRIVE},
        )
        results = [sim.simulate(t_stop=t_stop) for t_stop in t_stops]
        assert results[-1].ctrl.drive.t[0] == T_START_DRIVE
        return np.column_stack((results[-1].mdl.t, results[-1].mdl.drive.dc_bus.u_dc))

    np.testing.assert_array_equal(simulate([0.0123, 0.03]), simulate([0.03]))


def test_sampling_period_changes_during_run() -> None:
    """A control system can change its sampling period at any step."""
    afe = grid_model.VoltageSourceConverter(u_dc=U_DC)
    inv = drive_model.VoltageSourceConverter(u_dc=U_DC)
    dc_bus = DCBus(C_dc=C_DC, u_dc=U_DC)
    mdl = CompositeModel(
        {
            "grid": grid_system(afe, dc_bus),
            "drive": sm_drive(converter=inv, dc_bus=dc_bus),
        }
    )
    t_change = 0.1
    ctrl_g, ctrl_m = afe_ctrl(), ipmsm_cvc(T_S_DRIVE, t_change)
    ctrl_m.set_speed_ref(50.0)
    sim = Simulation(mdl, {"grid": ctrl_g, "drive": ctrl_m}, show_progress=False)
    res = sim.simulate(t_stop=0.2)
    assert res.success

    t_g, t_m = res.ctrl.grid.t, res.ctrl.drive.t
    assert np.allclose(np.diff(t_g), T_S_GRID)
    assert np.allclose(np.diff(t_m)[t_m[:-1] < t_change], T_S_DRIVE)
    assert np.allclose(np.diff(t_m)[t_m[:-1] >= t_change], 2 * T_S_DRIVE)
    assert np.all(np.isin(np.round(t_m, 10), np.round(res.mdl.t, 10)))
    w_M = time_average(res.mdl.drive.machine.w_M, res.mdl.t, 0.15)
    assert w_M == pytest.approx(50.0, rel=0.05)


@pytest.mark.parametrize("passive", [True, False])
def test_constant_dc_bus_voltage(passive: bool) -> None:
    """Without a DC bus, the DC-bus voltage of a converter is the constant given to it,
    which can be zero but must be given."""

    def system(u_dc: float | None) -> grid_model.GridConverterSystem:
        converter = (
            grid_model.DiodeBridge(u_dc)
            if passive
            else grid_model.VoltageSourceConverter(u_dc)
        )
        return grid_model.GridConverterSystem(
            converter, grid_model.LFilter(L_f=L_F), grid_source()
        )

    with pytest.raises(ValueError):  # Neither a DC-bus voltage nor a DC bus
        system(None).set_outputs(0.0)
    mdl = system(0.0)
    mdl.set_outputs(0.0)
    assert mdl.converter.out.u_dc == 0.0
    mdl = system(U_DC)
    ctrl = None if passive else afe_ctrl()
    res = Simulation(mdl, ctrl, show_progress=False).simulate(2e-3)
    np.testing.assert_array_equal(res.mdl.converter.u_dc, U_DC)


def test_misuse_is_rejected() -> None:
    """The models, the DC bus, and the simulation check their mutual wiring."""
    conv = drive_model.VoltageSourceConverter(u_dc=U_DC)
    afe = grid_model.VoltageSourceConverter(u_dc=U_DC)
    dc_bus = DCBus(C_dc=C_DC, u_dc=U_DC)
    grid_sys = grid_system(afe, dc_bus)
    drive_sys = sm_drive(converter=conv, dc_bus=dc_bus)
    assert dc_bus.converters == [afe, conv]  # Registered by the models
    with pytest.raises(ValueError):  # The models must have distinct converters
        CompositeModel({"a": drive_sys, "b": drive_sys})
    with pytest.raises(ValueError):  # Invalid model name
        CompositeModel({"__class__": drive_sys})
    ctrl = ipmsm_cvc(T_S_DRIVE)
    with pytest.raises(ValueError):  # The DC bus also feeds the grid converter
        Simulation(drive_sys, ctrl)
    mdl = CompositeModel({"grid": grid_sys, "drive": drive_sys})
    with pytest.raises(ValueError):  # A control system is needed for each converter
        Simulation(mdl, {"drive": ctrl})
    with pytest.raises(ValueError):  # The control systems are given by the model names
        Simulation(mdl, ctrl)
    with pytest.raises(ValueError):  # A single model takes a single control system
        Simulation(drive_sys, {"drive": ctrl})
    for t_start in (-1e-3, float("nan"), float("inf")):
        with pytest.raises(ValueError):  # Invalid first sampling instant
            Simulation(
                mdl, {"grid": afe_ctrl(), "drive": ctrl}, t_start={"drive": t_start}
            )
    assert ctrl.t == 0  # The control system is left unchanged


def test_control_systems_are_not_reused() -> None:
    """Each converter needs a control system of its own, and a control system continues
    only at its own time."""
    dc_bus = DCBus(C_dc=C_DC, u_dc=U_DC)
    mdl = CompositeModel(
        {k: grid_system(grid_model.VoltageSourceConverter(), dc_bus) for k in "ab"}
    )
    ctrls = {"a": afe_ctrl(), "b": afe_ctrl()}
    with pytest.raises(ValueError, match="of its own"):
        Simulation(mdl, {"a": ctrls["a"], "b": ctrls["a"]})
    ctrls["b"].set_enable(False)  # No references needed
    vsc = grid_system(grid_model.VoltageSourceConverter(), DCBus(C_DC, U_DC))
    Simulation(vsc, ctrls["b"], show_progress=False).simulate(1e-3)
    sim = Simulation(mdl, ctrls, show_progress=False, t_start={"a": 5e-5})
    with pytest.raises(ValueError, match="already been run"):
        sim.simulate(1e-3)
    ctrls["a"].start(0.0)  # Not run, so it can start at any time

    drive, ctrl = sm_drive(), ipmsm_cvc(T_S_DRIVE)
    ctrl.set_speed_ref(0.0)
    new_ctrl = ipmsm_cvc(T_S_DRIVE)
    new_ctrl.set_speed_ref(0.0)
    sims = [Simulation(m, ctrl, show_progress=False) for m in (drive, sm_drive())]
    new_sim = Simulation(drive, new_ctrl, show_progress=False)
    sims[0].simulate(1e-3)
    ctrl.clear_data()
    with pytest.raises(ValueError, match="already been run"):
        sims[1].simulate(1e-3)
    res = Simulation(drive, ctrl, show_progress=False).simulate(2e-3)  # Continues
    assert np.diff(res.ctrl.t) == pytest.approx(T_S_DRIVE)
    t0 = drive.t0
    assert new_sim.simulate(3e-3).ctrl.t[0] == t0  # Starts at the time of the model
