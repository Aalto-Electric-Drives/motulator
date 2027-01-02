"""
Closed-loop tests for grid converters.

The tests check that the active and reactive powers follow their references in steady
state, with loose tolerances.

"""

from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest
from helpers import (
    L_BASE,
    U_NOM,
    W_NOM,
    Z_BASE,
    OwnControlLaw,
    OwnObserver,
    OwnReferenceGenerator,
    grid_source,
)

from motulator.common.model import SimulationResults
from motulator.grid import control, model
from motulator.grid.control._common import get_current_ref
from motulator.grid.control._gfm_sequence_observer import (
    PowerReferenceLimiter,
    SequenceObserver,
)

S_BASE = 1.5 * U_NOM**2 / Z_BASE  # Base power


def grid_powers(res: SimulationResults, t_start: float) -> tuple[float, float]:
    """Average grid powers at the grid voltage source after `t_start`."""
    end = res.mdl.t > t_start
    s_g = 1.5 * res.mdl.ac_filter.e_g_ab[end] * np.conj(res.mdl.ac_filter.i_g_ab[end])
    return float(np.mean(s_g.real)), float(np.mean(s_g.imag))


def assert_controller_coordinates(res: SimulationResults) -> None:
    """The post-processed controller signals are in coordinates at the angle theta_c."""
    i_c_ab = res.mdl.ac_filter.i_c_ab
    i_c_ab_meas = np.interp(res.ctrl.t, res.mdl.t, i_c_ab)
    i_c_ab_ctrl = np.exp(1j * res.ctrl.fbk.theta_c) * res.ctrl.fbk.i_c
    assert i_c_ab_ctrl == pytest.approx(i_c_ab_meas, abs=1e-3 * np.max(np.abs(i_c_ab)))


def system(L_g: float = 0.0, u_dc: float | None = 650) -> model.GridConverterSystem:
    """Grid converter system, fed by a DC bus if `u_dc` is None."""
    converter = model.VoltageSourceConverter(u_dc=u_dc)
    dc_bus = None if u_dc else model.DCBus(C_dc=1e-3, u_dc=650)
    return model.GridConverterSystem(
        converter,
        model.LFilter(L_f=0.2 * L_BASE, L_g=L_g),
        grid_source(),
        dc_bus=dc_bus,
    )


def gfl_parts(
    i_max: float, L: float
) -> tuple[control.CurrentReferenceGenerator, control.CurrentController]:
    """Reference generator and current controller of grid-following control."""
    return control.CurrentReferenceGenerator(i_max), control.CurrentController(L)


def grid_pars(
    L: float, R: float = 0.0, C_dc: float | None = None
) -> control.GridConverterPars:
    """Parameters of observer-based control at the nominal voltage and frequency."""
    return control.GridConverterPars(L=L, R=R, C_dc=C_dc, u_nom=U_NOM, w_nom=W_NOM)


def do_controller(
    par: control.GridConverterPars, control_law: Any
) -> control.ObserverBasedGridController:
    """Observer-based controller with the given control law."""
    observer = control.DisturbanceObserver(par)
    return control.ObserverBasedGridController(par, control_law, observer)


def test_grid_following() -> None:
    """Grid-following control tracks the active and reactive power references."""
    inner_ctrl = control.CurrentVectorController(*gfl_parts(30, 0.2 * L_BASE))
    ctrl = control.GridConverterControlSystem(inner_ctrl)
    p_g_ref, q_g_ref = 5e3, 4e3
    ctrl.set_power_ref(lambda t: (t > 0.02) * p_g_ref)
    ctrl.set_reactive_power_ref(lambda t: (t > 0.04) * q_g_ref)
    with pytest.raises(ValueError):  # References of other modes are rejected
        ctrl.set_ac_voltage_ref(U_NOM)
    with pytest.raises(ValueError):
        ctrl.set_dc_bus_voltage_ref(650)
    dc_ctrl = control.DCBusVoltageController(C_dc=1e-3, alpha_dc=2 * np.pi * 30)
    with pytest.raises(ValueError):  # The DC-bus voltage controller gives p_g_ref
        control.GridConverterControlSystem(inner_ctrl, dc_ctrl).set_power_ref(0)

    res = model.Simulation(system(), ctrl, show_progress=False).simulate(t_stop=0.1)

    p_g, q_g = grid_powers(res, 0.08)
    assert p_g == pytest.approx(p_g_ref, abs=0.02 * 10e3)
    assert q_g == pytest.approx(q_g_ref, abs=0.02 * 10e3)
    assert_controller_coordinates(res)
    # The references that are not in use are NaN
    assert np.isnan(res.ctrl.ref.v_c).all() and np.isnan(res.ctrl.ref.u_dc).all()


def test_pll() -> None:
    """
    The PLL has the designed dynamics.

    The frequency estimate has a double pole at `-alpha_pll`, and the voltage is
    filtered with the bandwidth `2*alpha_pll`.

    """
    alpha_pll, T_s = 2 * np.pi * 10, 1e-5
    t = T_s * np.arange(5000)
    u_g, w_g = 0.99 * U_NOM, W_NOM + 1
    pll = control.PLL(U_NOM, W_NOM, alpha_pll)
    outputs = []
    for u_g_ab in u_g * np.exp(1j * w_g * t):
        out = pll.compute_output(0j, control.Measurements(0j, u_g_ab, u_dc=650))
        pll.update(T_s, out)
        outputs.append((out.w_g, out.u_g))
    d_w_g = -(1 + alpha_pll * t) * np.exp(-alpha_pll * t)
    d_u_g = (U_NOM - u_g) * np.exp(-2 * alpha_pll * t)
    np.testing.assert_allclose(
        np.array(outputs).T, [w_g + d_w_g, u_g + d_u_g], atol=0.02
    )


def test_current_ref_direction() -> None:
    """The current reference is aligned with the voltage also near zero voltage."""
    for u_g in (-300.0, -1e-6, -1e-9, 1e-9j, 1e-9 * np.exp(1j), 300.0):
        ref = get_current_ref(5e3, 0.0, u_g, i_max=30)
        i_abs = min(30, 5e3 / (1.5 * abs(u_g)))
        assert ref.i_c == pytest.approx(i_abs * u_g / abs(u_g))
        assert ref.p_g == pytest.approx(1.5 * abs(u_g) * i_abs)
    assert abs(get_current_ref(5e3, 0.0, 0j, i_max=30).i_c) == pytest.approx(30)


def test_current_limit_change() -> None:
    """The maximum current can be changed after the creation of the control law."""
    par = grid_pars(L=0.3 * L_BASE)
    for control_law, ac_ref in (
        (control.GridFormingControlLaw(par, i_max=30), U_NOM),
        (control.GridFollowingControlLaw(par, i_max=30), 0.0),
    ):
        inner_ctrl = do_controller(par, control_law)
        control_law.i_max = 10
        fbk = inner_ctrl.get_feedback(U_NOM, control.Measurements(20, U_NOM, 650))
        ref = inner_ctrl.compute_output(50e3, ac_ref, fbk)
        assert abs(ref.i_c) == pytest.approx(10)


def test_own_parts() -> None:
    """
    The grid-following controller needs only the interfaces of its parts.

    The observer needs to give only the required signals. Own parts give the same
    response as the default ones, and their own signals are saved also while the gates
    are blocked.

    """

    def simulate(*parts: Any) -> SimulationResults:
        inner_ctrl = control.CurrentVectorController(*parts)
        ctrl = control.GridConverterControlSystem(inner_ctrl)
        ctrl.set_power_ref(5e3)
        ctrl.set_reactive_power_ref(4e3)
        ctrl.set_enable(lambda t: not 0.02 <= t < 0.03)
        res = model.Simulation(system(), ctrl, show_progress=False).simulate(0.05)
        assert res.success
        return res

    i_c_ab = simulate(*gfl_parts(30, 0.2 * L_BASE)).mdl.ac_filter.i_c_ab
    reference_gen, current_ctrl = gfl_parts(30, 0.2 * L_BASE)
    own_parts: Any = (
        OwnReferenceGenerator(reference_gen),
        OwnControlLaw(current_ctrl),
        OwnObserver(control.PLL()),
    )
    own_res = simulate(*own_parts)
    np.testing.assert_array_equal(own_res.mdl.ac_filter.i_c_ab, i_c_ab)
    assert len(own_res.ctrl.ref.own) == len(own_res.ctrl.t)
    assert all(part.updates == len(own_res.ctrl.t) for part in own_parts)
    # The angle-advance factor is that of the control law
    own_parts[1].k_comp = 0.0
    assert control.CurrentVectorController(*own_parts).k_comp == 0
    slow_pll = control.PLL(alpha_pll=2 * np.pi * 5)
    slow_res = simulate(*gfl_parts(30, 0.2 * L_BASE), slow_pll)
    assert not np.array_equal(slow_res.mdl.ac_filter.i_c_ab, i_c_ab)


def dc_bus_system(p_ext: float, u_dc: float = 650.0) -> model.GridConverterSystem:
    """Weak-grid system whose DC bus is fed with the external power after 0.05 s."""
    dc_bus = model.DCBus(C_dc=1e-3, u_dc=u_dc)
    dc_bus.set_external_dc_current(lambda t: (t > 0.05) * p_ext / u_dc)
    return model.GridConverterSystem(
        model.VoltageSourceConverter(),
        model.LFilter(L_f=0.15 * L_BASE, R_f=0.05 * Z_BASE, L_g=0.6 * L_BASE),
        grid_source(),
        dc_bus=dc_bus,
    )


# Parameters of the dual-voltage-forming control
DVF_PARS = grid_pars(L=0.3 * L_BASE, R=0.05 * Z_BASE, C_dc=1e-3)


def dual_voltage_controller(
    control_law: control.GridControlLaw[control.DisturbanceObserverOutputs]
    | None = None,
) -> control.ObserverBasedGridController[control.DisturbanceObserverOutputs]:
    """Observer-based controller, by default in the dual-voltage-forming mode."""
    if control_law is None:
        control_law = control.DualVoltageFormingControlLaw(DVF_PARS, i_max=30)
    observer = control.DisturbanceObserver(
        DVF_PARS, alpha_o=2 * np.pi * 100, alpha_o_dc=2 * np.pi * 60
    )
    return control.ObserverBasedGridController(DVF_PARS, control_law, observer)


def test_dual_voltage_forming() -> None:
    """Dual-voltage-forming control tracks the DC-bus voltage and feeds the power."""
    u_dc_ref, p_ext = 650.0, -5e3
    mdl = dc_bus_system(p_ext, u_dc_ref)
    ctrl = control.GridConverterControlSystem(dual_voltage_controller())
    with pytest.raises(ValueError):  # Takes the DC-bus voltage reference
        ctrl.set_power_ref(0)
    ctrl.set_ac_voltage_ref(U_NOM)
    ctrl.set_dc_bus_voltage_ref(lambda t: u_dc_ref + (t > 0.3) * 50)

    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.6)
    assert res.success

    t, u_dc = res.mdl.t, res.mdl.dc_bus.u_dc
    mid, end = (t > 0.25) & (t < 0.3), t > 0.55
    p_g, _ = grid_powers(res, 0.55)
    # The external current is constant, so the external power scales with the voltage
    p_ext_end = p_ext / u_dc_ref * np.mean(u_dc[end])
    assert np.mean(u_dc[mid]) == pytest.approx(u_dc_ref, rel=0.01)
    assert np.mean(u_dc[end]) == pytest.approx(u_dc_ref + 50, rel=0.01)
    p_loss = 1.5 * 0.05 * Z_BASE * np.abs(res.mdl.ac_filter.i_c_ab[end]) ** 2
    assert p_g + np.mean(p_loss) == pytest.approx(p_ext_end, rel=0.03)
    assert np.min(u_dc) > 0.85 * u_dc_ref  # Dip at the power step
    # The estimated external power, excluding the losses, matches the actual one
    fbk, ctrl_end = res.ctrl.fbk, res.ctrl.t > 0.55
    p_ext_est = fbk.p_dis + fbk.p_g + 1.5 * 0.05 * Z_BASE * np.abs(fbk.i_c) ** 2
    assert np.mean(p_ext_est[ctrl_end]) == pytest.approx(p_ext_end, rel=0.03)
    assert_controller_coordinates(res)


def test_dual_voltage_forming_control_law() -> None:
    """
    The dual-voltage-forming mode realizes its control law below the current limit.

    The feedback correction consists of the disturbance power, the error of the DC-bus
    energy, and the error of the voltage magnitude.

    """
    control_law = control.DualVoltageFormingControlLaw(DVF_PARS, i_max=30)
    inner_ctrl = dual_voltage_controller(control_law)
    assert inner_ctrl.grid_forming and inner_ctrl.dc_bus_forming
    u_dc_ref, u_dc, v_c_ref = 655.0, 648.0, 1.01 * U_NOM
    v_c, i_c = 0.98 * U_NOM * np.exp(0.3j), 6 - 2j
    meas = control.Measurements(i_c, v_c, u_dc=u_dc)
    fbk = inner_ctrl.get_feedback(None, meas)
    fbk.v_c, fbk.p_g, fbk.p_dis = v_c, 2e3, 400.0
    ref = inner_ctrl.compute_output(u_dc_ref, v_c_ref, fbk)
    assert abs(ref.i_c) < 0.9 * control_law.i_max
    k_d = 2 * control_law.alpha_p * DVF_PARS.L / (3 * v_c_ref)
    k_w = control_law.alpha_dc * k_d
    e_c = k_d * fbk.p_dis - k_w * 0.5 * 1e-3 * (u_dc_ref**2 - u_dc**2)
    e_c += (1 - 1j * control_law.alpha_v / W_NOM) * (v_c_ref - abs(v_c))
    assert ref.u_c == pytest.approx(v_c + DVF_PARS.R * i_c + e_c * v_c / abs(v_c))


@pytest.mark.parametrize("forming", [True, False])
@pytest.mark.parametrize("alpha_c", [2 * np.pi * 200, 2 * np.pi * 400])
def test_transparent_current_control(forming: bool, alpha_c: float) -> None:
    """
    The control law is realized as such below the current limit.

    If the current exceeds the limit, the feedback correction is proportional to the
    error of the limited current reference.

    """
    par, alpha_p = grid_pars(L=0.2 * L_BASE, R=0.05 * Z_BASE), 1.2 * W_NOM
    p_g_ref, v_c_ref, q_g_ref = 6e3, 1.01 * U_NOM, 2e3

    def compute_output(i_max: float, i_c: complex) -> tuple[Any, Any]:
        control_law = (
            control.GridFormingControlLaw(par, i_max, alpha_p, 2 * W_NOM)
            if forming
            else control.GridFollowingControlLaw(par, i_max, alpha_p)
        )
        observer = control.DisturbanceObserver(par)
        observer.i_c = i_c  # No prediction error
        inner_ctrl = control.ObserverBasedGridController(
            par, control_law, observer, alpha_c
        )
        fbk = inner_ctrl.get_feedback(0j, control.Measurements(i_c, 0j, 650))
        ac_ref = v_c_ref if forming else q_g_ref
        return inner_ctrl.compute_output(p_g_ref, ac_ref, fbk), fbk

    ref, fbk = compute_output(i_max=30, i_c=9 - 2j)
    if forming:
        v_c, k_p = abs(fbk.v_c), 2 * alpha_p * par.L / (3 * v_c_ref)
        e_c = k_p * (p_g_ref - fbk.p_g) + (1 - 2j) * (v_c_ref - v_c)
        e_c *= fbk.v_c / v_c
    else:
        i_pq_ref = 2 / 3 * (p_g_ref - 1j * q_g_ref) / fbk.u_g.conjugate()
        e_c = alpha_p * par.L * (i_pq_ref - fbk.i_c)
    assert abs(ref.i_c) < 0.9 * 30
    assert ref.u_c == pytest.approx(fbk.v_c + par.R * fbk.i_c + e_c)

    ref, fbk = compute_output(i_max=10, i_c=12 - 3j)
    e_c = alpha_c * par.L * (ref.i_c - fbk.i_c)
    assert abs(ref.i_c) < 10 + 1e-9
    assert ref.u_c == pytest.approx(fbk.v_c + par.R * fbk.i_c + e_c)


@pytest.mark.parametrize("mode", ["forming", "following", "unbalanced"])
def test_control_bandwidths(mode: str) -> None:
    """
    The step responses of the controlled variables have the given bandwidths.

    With the sequence separation, this holds for the positive-sequence variables if the
    negative sequence is not controlled.

    """
    i_max, alpha_p, alpha_v, T_s = 30, 0.5 * W_NOM, 1.5 * W_NOM, 25e-6
    par = grid_pars(L=0.2 * L_BASE)
    if mode == "unbalanced":
        inner_ctrl: Any = control.SequenceObserverBasedGridController(
            par, i_max, 25, alpha_p, alpha_v, k_n=0, T_s=T_s
        )
    else:
        control_law = (
            control.GridFormingControlLaw(par, i_max, alpha_p, alpha_v)
            if mode == "forming"
            else control.GridFollowingControlLaw(par, i_max, alpha_p)
        )
        observer = control.DisturbanceObserver(par, T_s=T_s)
        inner_ctrl = control.ObserverBasedGridController(
            par, control_law, observer, T_s=T_s
        )
    ctrl = control.GridConverterControlSystem(inner_ctrl)
    t_p, t_ac, p_step = 0.02, 0.06, 0.1 * S_BASE
    ctrl.set_power_ref(lambda t: (t > t_p) * p_step)
    if mode == "following":
        ctrl.set_reactive_power_ref(lambda t: (t > t_ac) * p_step)
    else:
        ctrl.set_ac_voltage_ref(lambda t: (1 + (t > t_ac) * 0.02) * U_NOM)
    res = model.Simulation(system(), ctrl, show_progress=False).simulate(t_stop=0.1)

    def assert_step(y: np.ndarray, t_0: float, alpha: float) -> None:
        after = (res.ctrl.t > t_0) & (res.ctrl.t < t_0 + 0.04)
        expected = 1 - np.exp(-alpha * (res.ctrl.t[after] - t_0))
        assert y[after] == pytest.approx(expected, abs=0.03)

    fbk, unbalanced = res.ctrl.fbk, mode == "unbalanced"
    assert_step((fbk.p_gp if unbalanced else fbk.p_g) / p_step, t_p, alpha_p)
    if mode == "following":
        assert_step(fbk.q_g / p_step, t_ac, alpha_p)
    else:
        v_c = np.abs(fbk.v_cp if unbalanced else fbk.v_c)
        assert_step((v_c / U_NOM - 1) / 0.02, t_ac, alpha_v)


def test_capacitance_required() -> None:
    """The parts of the dual-voltage-forming mode require the capacitance."""
    par = grid_pars(L=0.3 * L_BASE)
    with pytest.raises(ValueError, match="C_dc"):
        control.DualVoltageFormingControlLaw(par, i_max=30)
    with pytest.raises(ValueError, match="C_dc"):
        control.DisturbanceObserver(par, alpha_o_dc=2 * np.pi * 60)


def test_disturbance_power_required() -> None:
    """The dual-voltage-forming mode requires the estimate of the disturbance power."""
    inner_ctrl = do_controller(
        DVF_PARS, control.DualVoltageFormingControlLaw(DVF_PARS, i_max=30)
    )
    fbk = inner_ctrl.get_feedback(U_NOM, control.Measurements(0j, U_NOM, u_dc=650))
    with pytest.raises(ValueError, match="alpha_o_dc"):
        inner_ctrl.compute_output(650, U_NOM, fbk)


def test_disturbance_power_observer() -> None:
    """
    The estimation error of the disturbance power has the designed pole.

    The current, and thus the grid power, varies. The measured DC-bus voltage is
    computed from the exact energy balance of the capacitor and the lossless inductor.

    """
    L, C_dc, alpha_o_dc, p_ext = 0.3 * L_BASE, 5e-3, 2 * np.pi * 60, 5e3
    T_s = 125e-6
    t = T_s * np.arange(200)
    u_c_ab, i_c_ab = exact_model(U_NOM, 0.0, L, t)
    # Grid power fed during each sampling period, integrated with the trapezoidal rule
    tau = np.linspace(0, T_s, 21)[:, None]
    u_g_ab = U_NOM * np.exp(1j * W_NOM * (t + tau))
    i_ab = i_c_ab + (u_c_ab * tau - (u_g_ab - u_g_ab[0]) / (1j * W_NOM)) / L
    p_g = 1.5 * (u_g_ab * i_ab.conj()).real
    W = np.cumsum(p_ext * T_s - np.trapezoid(p_g, tau, axis=0))
    W_dc = 0.5 * C_dc * 650**2 + np.append(0, W[:-1]) - 0.75 * L * np.abs(i_c_ab) ** 2
    u_dc = np.sqrt(2 * W_dc / C_dc)

    observer = control.DisturbanceObserver(
        grid_pars(L, C_dc=C_dc), 2 * np.pi * 100, alpha_o_dc, T_s
    )
    p_dis = []
    for k in range(len(t)):
        meas = control.Measurements(i_c_ab[k], 0j, u_dc=u_dc[k])
        out = observer.compute_output(u_c_ab[k], meas)
        observer.update(T_s, out)
        p_dis.append(out.p_dis)
    error = p_ext - p_g[0] - p_dis
    expected = p_ext * (1 - alpha_o_dc * T_s) ** np.arange(len(t))
    # The forward Euler update causes a deviation proportional to the sampling period
    assert error == pytest.approx(expected, abs=0.015 * np.ptp(p_g[0]))


def test_disturbance_power_blocked_gates() -> None:
    """
    The disturbance power is estimated also with blocked gates.

    The diodes feed the load of the DC bus. The energy of the DC bus is constant on
    average in steady state, so the mean disturbance power is zero.

    """
    ctrl = control.GridConverterControlSystem(dual_voltage_controller())
    ctrl.set_ac_voltage_ref(U_NOM)
    ctrl.set_dc_bus_voltage_ref(650)
    ctrl.set_enable(False)
    sim = model.Simulation(dc_bus_system(-5e3), ctrl, show_progress=False)
    res = sim.simulate(t_stop=0.2)
    fbk, end = res.ctrl.fbk, res.ctrl.t > 0.16
    assert np.mean(fbk.p_g[end]) < -3e3
    assert np.mean(fbk.p_dis[end]) == pytest.approx(0, abs=50)


@pytest.mark.parametrize("p_ext", [8e3, -8e3])
def test_dual_voltage_forming_sag(p_ext: float) -> None:
    """The DC-bus voltage is controlled at the current limit in a short sag."""
    mdl = dc_bus_system(p_ext)
    mdl.ac_source.e_g = lambda t: U_NOM * np.where((t > 0.2) & (t < 0.25), 0.5, 1)
    ctrl = control.GridConverterControlSystem(dual_voltage_controller())
    ctrl.set_ac_voltage_ref(U_NOM)
    ctrl.set_dc_bus_voltage_ref(650)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.5)

    t, u_dc = res.mdl.t, res.mdl.dc_bus.u_dc
    fbk, ref = res.ctrl.fbk, res.ctrl.ref
    assert np.abs(ref.i_c).max() == pytest.approx(30)
    # The power reference is limited to the active current left by the reactive current
    p_max = 1.5 * np.abs(fbk.v_c) * np.sqrt(np.maximum(30**2 - ref.i_c.imag**2, 0))
    assert np.all(np.abs(ref.p_g) < p_max + 1e-3)
    assert np.abs(u_dc[t > 0.2] - 650).max() < 0.25 * 650
    assert np.mean(u_dc[t > 0.45]) == pytest.approx(650, rel=0.01)


def test_dc_bus_mode_switching() -> None:
    """
    The method of the DC-bus voltage control can be changed during the operation.

    The PI controller is used in the grid-following mode. Its integral state follows the
    power reference of the dual-voltage-forming mode, so the changes are smooth.

    """
    u_dc_ref = 650.0
    following_law = control.GridFollowingControlLaw(DVF_PARS, i_max=30)
    dc_ctrl = control.DCBusVoltageController(C_dc=1e-3, alpha_dc=2 * np.pi * 10)
    inner_ctrl = dual_voltage_controller()
    dual_law = inner_ctrl.control_law
    ctrl = control.GridConverterControlSystem(inner_ctrl, dc_ctrl)
    ctrl.set_dc_bus_voltage_ref(u_dc_ref)
    ctrl.set_ac_voltage_ref(U_NOM)
    sim = model.Simulation(dc_bus_system(5e3), ctrl, show_progress=False)
    sim.simulate(t_stop=0.4)
    inner_ctrl.control_law = following_law
    assert not inner_ctrl.dc_bus_forming
    ctrl.set_reactive_power_ref(0.0)
    sim.simulate(t_stop=0.7)
    inner_ctrl.control_law = dual_law
    res = sim.simulate(t_stop=1.0)

    # The mode changes cause only small transients
    t, u_dc, i_c = res.mdl.t, res.mdl.dc_bus.u_dc, np.abs(res.mdl.ac_filter.i_c_ab)
    for t_0 in (0.4, 0.7):
        before, after = (t > t_0 - 0.01) & (t < t_0), (t > t_0) & (t < t_0 + 0.3)
        assert np.abs(u_dc[after] - u_dc_ref).max() < 0.01 * u_dc_ref
        assert i_c[after].max() < i_c[before].max() + 1
    ref, dual = res.ctrl.ref, (res.ctrl.t < 0.4) | (res.ctrl.t > 0.7)
    assert np.isnan(ref.q_g[dual]).all() and not np.isnan(ref.v_c[dual]).any()
    assert np.isnan(ref.v_c[~dual]).all() and not np.isnan(ref.q_g[~dual]).any()
    assert (ref.u_dc == u_dc_ref).all() and not np.isnan(ref.p_g).any()


def test_dual_voltage_forming_after_power_control() -> None:
    """
    The dual-voltage-forming mode can be taken into use after power control.

    The DC-bus voltage reference is not used in the grid-forming mode, also when the
    gates are blocked.

    """
    inner_ctrl = dual_voltage_controller(
        control.GridFormingControlLaw(DVF_PARS, i_max=30)
    )
    ctrl = control.GridConverterControlSystem(inner_ctrl)
    ctrl.set_ac_voltage_ref(U_NOM)
    ctrl.set_power_ref(lambda t: (t > 0.05) * 4.8e3)
    with pytest.raises(ValueError):  # Takes the active-power reference
        ctrl.set_dc_bus_voltage_ref(650)
    sim = model.Simulation(dc_bus_system(5e3), ctrl, show_progress=False)
    sim.simulate(t_stop=0.1)
    forming_law = inner_ctrl.control_law
    inner_ctrl.control_law = control.DualVoltageFormingControlLaw(DVF_PARS, i_max=30)
    ctrl.set_dc_bus_voltage_ref(650)
    sim.simulate(t_stop=0.4)
    inner_ctrl.control_law = forming_law
    ctrl.set_enable(lambda t: t < 0.41)
    res = sim.simulate(t_stop=0.42)

    t, u_dc = res.mdl.t, res.mdl.dc_bus.u_dc
    assert np.mean(u_dc[(t > 0.35) & (t < 0.4)]) == pytest.approx(650, rel=0.01)
    assert np.abs(res.mdl.ac_filter.i_c_ab).max() < 30
    ref, dual = res.ctrl.ref, (res.ctrl.t > 0.1) & (res.ctrl.t < 0.4)
    assert (ref.u_dc[dual] == 650).all() and np.isnan(ref.u_dc[~dual]).all()


@pytest.mark.parametrize("method", ["observer", "psc"])
def test_grid_forming(method: str) -> None:
    """Grid-forming control tracks the active power reference."""
    if method == "observer":
        par = grid_pars(L=0.35 * L_BASE)
        control_law = control.GridFormingControlLaw(par, i_max=30)
        inner_ctrl: Any = do_controller(par, control_law)
    else:
        inner_ctrl = control.PowerSynchronizationController(
            i_max=30, u_nom=U_NOM, w_nom=W_NOM, R_a=0.2 * Z_BASE
        )
    ctrl = control.GridConverterControlSystem(inner_ctrl)
    p_g_ref = 5e3
    ctrl.set_ac_voltage_ref(U_NOM)
    ctrl.set_power_ref(lambda t: (t > 0.05) * p_g_ref)
    with pytest.raises(ValueError):  # References of other modes are rejected
        ctrl.set_reactive_power_ref(0)

    mdl = system(L_g=0.74 * L_BASE)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.4)

    p_g, _ = grid_powers(res, 0.35)
    assert p_g == pytest.approx(p_g_ref, abs=0.02 * 10e3)
    assert_controller_coordinates(res)
    assert np.isnan(res.ctrl.ref.q_g).all()  # Not in use
    if method == "psc":
        return
    # The post-processed signals are in the same coordinates, aligned with v_c
    end = res.ctrl.t > 0.35
    assert np.abs(res.ctrl.fbk.v_c.imag).max() < 1e-9 * U_NOM
    u_c_err = np.mean(res.ctrl.fbk.u_c[end] - res.ctrl.ref.u_c[end])
    assert abs(u_c_err) < 0.02 * U_NOM


def test_mode_switching() -> None:
    """
    The observer-based controller tracks its references in both modes.

    The mode is switched during the operation by replacing the control law.

    """
    par, i_max = grid_pars(L=0.2 * L_BASE), 1.3 * U_NOM / Z_BASE
    forming_law = control.GridFormingControlLaw(par, i_max)
    following_law = control.GridFollowingControlLaw(par, i_max)
    inner_ctrl = do_controller(par, forming_law)
    assert inner_ctrl.grid_forming
    ctrl = control.GridConverterControlSystem(inner_ctrl)
    p_g_ref, q_g_ref = 5e3, -4e3
    ctrl.set_ac_voltage_ref(U_NOM)
    ctrl.set_power_ref(p_g_ref)
    sim = model.Simulation(system(), ctrl, show_progress=False)
    sim.simulate(t_stop=0.1)
    inner_ctrl.control_law = following_law
    assert not inner_ctrl.grid_forming
    with pytest.raises(ValueError):  # The reference of the other mode is rejected
        ctrl.set_ac_voltage_ref(U_NOM)
    ctrl.set_reactive_power_ref(lambda t: (t > 0.15) * q_g_ref)
    sim.simulate(t_stop=0.25)
    inner_ctrl.control_law = forming_law
    res = sim.simulate(t_stop=0.35)
    assert res.success

    t, ac_filter = res.mdl.t, res.mdl.ac_filter
    s_g = 1.5 * ac_filter.e_g_ab * np.conj(ac_filter.i_g_ab)
    for t_end, q_g in [(0.1, None), (0.15, 0.0), (0.25, q_g_ref), (0.35, None)]:
        end = (t > t_end - 0.02) & (t < t_end)
        assert np.mean(s_g.real[end]) == pytest.approx(p_g_ref, abs=0.02 * 10e3)
        if q_g is not None:
            assert np.mean(s_g.imag[end]) == pytest.approx(q_g, abs=0.02 * 10e3)
    # The mode changes cause no overcurrents, the operating points being close
    i_c = np.abs(ac_filter.i_c_ab)
    for t_0 in (0.1, 0.25):
        i_c_before = i_c[(t > t_0 - 0.01) & (t < t_0)].max()
        i_c_after = i_c[(t > t_0) & (t < t_0 + 0.01)].max()
        assert i_c_after < i_c_before + 0.1 * i_max
    # The reference of the other mode is NaN
    ref, forming = res.ctrl.ref, (res.ctrl.t < 0.1) | (res.ctrl.t > 0.25)
    assert np.isnan(ref.q_g[forming]).all() and not np.isnan(ref.v_c[forming]).any()
    assert np.isnan(ref.v_c[~forming]).all() and not np.isnan(ref.q_g[~forming]).any()
    assert_controller_coordinates(res)


class OwnGridControlLaw(OwnReferenceGenerator):
    """
    Own control law of the grid-following mode.

    Its own signal is complex, i.e., transformed in the post-processing.

    """

    grid_forming = False
    dc_bus_forming = False

    def compute_current_ref(self, *args: Any) -> Any:
        ref = super().compute_current_ref(*args)
        ref.own = ref.i_c
        return ref


def test_observer_based_parts() -> None:
    """
    The observer-based controller needs only the interfaces of its parts.

    The mode is that of the control law, and the parts designed for a sampling period
    must have that of the controller. The own signals of the parts are NaN while the
    gates are blocked.

    """
    par, i_max = grid_pars(L=0.2 * L_BASE), 30

    def new_parts() -> tuple[Any, Any]:
        control_law = control.GridFollowingControlLaw(par, i_max)
        return control_law, control.DisturbanceObserver(par)

    parts = new_parts()
    inner_ctrl = control.ObserverBasedGridController(par, *parts)
    assert not inner_ctrl.grid_forming and not inner_ctrl.dc_bus_forming
    inner_ctrl.control_law = control.GridFormingControlLaw(par, i_max)
    assert inner_ctrl.grid_forming
    with pytest.raises(ValueError, match="sampling period of DisturbanceObserver"):
        control.ObserverBasedGridController(par, *parts, T_s=250e-6)
    # Also a control law that is replaced later must have the same sampling period
    own_law: Any = OwnGridControlLaw(parts[0])
    own_law.T_s = 250e-6
    forming_law = inner_ctrl.control_law
    with pytest.raises(ValueError, match="period of OwnGridControlLaw"):
        inner_ctrl.control_law = own_law
    assert inner_ctrl.control_law is forming_law

    def simulate(*parts: Any) -> SimulationResults:
        ctrl = control.GridConverterControlSystem(
            control.ObserverBasedGridController(par, *parts)
        )
        ctrl.set_power_ref(5e3)
        ctrl.set_reactive_power_ref(-4e3)
        ctrl.set_enable(lambda t: not 0.02 <= t < 0.03)
        res = model.Simulation(system(), ctrl, show_progress=False).simulate(0.05)
        assert res.success
        return res

    i_c_ab = simulate(*new_parts()).mdl.ac_filter.i_c_ab
    control_law, observer = new_parts()
    own_parts: Any = (OwnGridControlLaw(control_law), OwnObserver(observer))
    own_res = simulate(*own_parts)
    np.testing.assert_array_equal(own_res.mdl.ac_filter.i_c_ab, i_c_ab)
    assert all(part.updates == len(own_res.ctrl.t) for part in own_parts)
    ref = own_res.ctrl.ref
    np.testing.assert_array_equal(ref.own[ref.enabled], ref.i_c[ref.enabled])
    assert not ref.enabled.all() and np.isnan(ref.own[~ref.enabled]).all()


@pytest.mark.parametrize("u_dc", [650, 520], ids=["linear", "overmodulation"])
def test_grid_forming_unbalanced(u_dc: float) -> None:
    """
    Sequence-separated grid-forming control suppresses the negative sequence.

    The control also tracks the power reference. Both hold also when the PWM saturates.

    """
    inner_ctrl = control.SequenceObserverBasedGridController(
        grid_pars(L=0.35 * L_BASE), i_max=30, i_d_max=25, T_s=250e-6
    )
    ctrl = control.GridConverterControlSystem(inner_ctrl)
    p_g_ref = 5e3
    ctrl.set_ac_voltage_ref(U_NOM)
    ctrl.set_power_ref(lambda t: (t > 0.05) * p_g_ref)

    e_g_neg = 0.1 * U_NOM
    mdl = system(L_g=0.74 * L_BASE, u_dc=u_dc)
    mdl.ac_source.e_g_neg = e_g_neg
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.4)

    # The observer uses the realized voltage, which avoids a power error in saturation
    p_g, _ = grid_powers(res, 0.36)
    assert p_g == pytest.approx(p_g_ref, abs=0.01 * 10e3)
    assert_controller_coordinates(res)
    # Without the negative-sequence converter voltage, the negative-sequence grid
    # voltage drives the negative-sequence current through the total inductance
    t = 0.36 + 1e-4 * np.arange(400)  # Two fundamental periods, evenly sampled
    i_c_ab = np.interp(t, res.mdl.t, res.mdl.ac_filter.i_c_ab)
    i_n = np.mean(i_c_ab * np.exp(1j * W_NOM * t))
    assert i_n == pytest.approx(-1j * e_g_neg / (W_NOM * 0.94 * L_BASE), rel=0.02)


def exact_model(
    u_gp: complex, u_gn: complex, L: float, t: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """
    Converter voltages and currents of the exact hold-equivalent model.

    The voltages are held over the sampling periods. The grid-voltage sequences are
    `u_gp` and `u_gn`.

    """
    T_s = t[1] - t[0]
    u_c_ab = 0.9 * U_NOM * np.exp(1j * (W_NOM * t + 0.3))
    exp_p = np.exp(1j * W_NOM * t)
    exp_t = np.exp(1j * W_NOM * T_s)
    e_g_int = u_gp * exp_p * (exp_t - 1) - u_gn / exp_p * (1 / exp_t - 1)
    di_c_ab = (T_s * u_c_ab - e_g_int / (1j * W_NOM)) / L
    return u_c_ab, np.concatenate(([0j], np.cumsum(di_c_ab)[:-1]))


def test_observer_zero_frequency() -> None:
    """The coefficients of the observer are continuous at zero frequency."""
    coefficients = []
    for w_nom in (0.0, 1e-6):
        par = control.GridConverterPars(L=3e-3, w_nom=w_nom)
        observer = control.DisturbanceObserver(par)
        coefficients.append((observer.Phi, observer.gamma_c, observer.gamma_g))
    assert coefficients[0] == pytest.approx(coefficients[1], rel=1e-9)


def test_observers() -> None:
    """
    The disturbance observers have the designed estimation-error dynamics.

    The sequence separation is exact in the periodic steady state.

    """
    T_s, L, alpha_o = 125e-6, 0.2 * L_BASE, W_NOM
    t = T_s * np.arange(10)

    # The error of the balanced observer decays at the pole exp(-alpha_o*T_s), also if
    # the converter voltage is unknown and the current is zero
    u_g = 0.8 * U_NOM
    u_c, i_c = exact_model(u_g, 0, L, t)
    u_g_ab = u_g * np.exp(1j * W_NOM * t)
    for known in (True, False):
        observer = control.DisturbanceObserver(grid_pars(L), alpha_o, T_s=T_s)
        err = []
        for k in range(len(t)):
            meas = control.Measurements(i_c[k] if known else 0j, u_g_ab[k], 650)
            out = observer.compute_output(u_c[k] if known else None, meas)
            observer.update(T_s, out)
            err.append(u_g - out.u_g)
        e = np.array(err)
        assert e[1:] == pytest.approx(np.exp(-alpha_o * T_s) * e[:-1], abs=1e-9 * U_NOM)

    # The error of the sequence observer has the poles set by w_o and zeta_o, given here
    # in continuous time in stationary coordinates
    u_gp, u_gn = 0.8 * U_NOM, 0.2j * U_NOM
    u_c, i_c = exact_model(u_gp, u_gn, L, t)
    for w_o, zeta_o, s_ab in [
        (W_NOM, 1.0, W_NOM * np.array([-1, -1])),
        (0.5 * W_NOM, 0.7, 0.5 * W_NOM * (-0.7 + np.array([1, -1]) * 0.51**0.5 * 1j)),
    ]:
        observer, err = SequenceObserver(grid_pars(L), w_o, zeta_o, T_s), []
        for u_c_ab, i_c_ab, t_k in zip(u_c, i_c, t, strict=True):
            out = observer.compute_output(u_c_ab, control.Measurements(i_c_ab, 0j, 650))
            observer.update(T_s, out)
            err.append([u_gp - out.u_gp, u_gn * np.exp(-2j * W_NOM * t_k) - out.u_gn])
        e = np.array(err)
        z_1, z_2 = np.exp((s_ab - 1j * W_NOM) * T_s)
        e_pred = (z_1 + z_2) * e[1:-1] - z_1 * z_2 * e[:-2]
        assert e[2:] == pytest.approx(e_pred, abs=1e-9 * U_NOM)

    # Exact sequence separation
    observer = SequenceObserver(grid_pars(L), W_NOM, 1.0, T_s)
    i_cp, i_cn, seq = 10.0, 4j, []
    for t_k in T_s * np.arange(1000):
        i_c_ab = i_cp * np.exp(1j * W_NOM * t_k) + i_cn * np.exp(-1j * W_NOM * t_k)
        out = observer.compute_output(0j, control.Measurements(i_c_ab, 0j, 650))
        observer.update(T_s, out)
        seq.append((out.i_cp, out.i_cn * np.exp(2j * W_NOM * t_k)))
    assert seq[-1] == pytest.approx((i_cp, i_cn))


@pytest.mark.parametrize(("L_g", "e_g_sag"), [(0.74, 0.5), (0.2, 0.3)])
def test_grid_forming_sag(L_g: float, e_g_sag: float) -> None:
    """Grid-forming control maintains synchronism at the current limit in a sag."""
    par, i_max = grid_pars(L=0.35 * L_BASE), 1.3 * U_NOM / Z_BASE
    control_law = control.GridFormingControlLaw(par, i_max)
    ctrl = control.GridConverterControlSystem(do_controller(par, control_law))
    p_g_ref = 10e3
    ctrl.set_ac_voltage_ref(U_NOM)
    ctrl.set_power_ref(p_g_ref)
    mdl = system(L_g=L_g * L_BASE)
    mdl.ac_source.e_g = lambda t: U_NOM * np.where((t > 0.2) & (t < 0.5), e_g_sag, 1)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.8)

    fbk, t = res.ctrl.fbk, res.ctrl.t
    sag = (t > 0.45) & (t < 0.5)
    assert np.abs(fbk.i_c[sag]) == pytest.approx(i_max, rel=0.01)
    # The angle from the grid voltage is constant in the sag, and no pole slips occur
    delta = np.unwrap(fbk.theta_c - W_NOM * t)
    assert np.ptp(delta[sag]) < 0.05
    assert abs(delta[-1] - delta[t < 0.2][-1]) < np.pi
    assert grid_powers(res, 0.75)[0] == pytest.approx(p_g_ref, rel=0.02)


def test_power_references_follow_current_limit() -> None:
    """The power references correspond to the limited current reference."""
    inner_ctrl = control.CurrentVectorController(*gfl_parts(10, L_BASE))
    observer = control.PLL(u_nom=300.0)
    fbk = observer.compute_output(0j, control.Measurements(0j, 300.0, u_dc=650))
    ref = inner_ctrl.compute_output(9e3, 3e3, fbk)
    assert abs(ref.i_c) == pytest.approx(10)
    s_g = 1.5 * fbk.u_g * ref.i_c.conjugate()
    assert (ref.p_g, ref.q_g) == pytest.approx((s_g.real, s_g.imag))
    assert abs(ref.p_g + 1j * ref.q_g) == pytest.approx(1.5 * 300 * 10)

    psc = control.PowerSynchronizationController(i_max=10, u_nom=U_NOM, w_nom=W_NOM)
    for p_g_ref in (9e3, -9e3, 1e3):
        fbk_psc = psc.get_feedback(0j, control.Measurements(0j, 0j, u_dc=650))
        fbk_psc.u_c = U_NOM
        ref = psc.compute_output(p_g_ref, U_NOM, fbk_psc)
        p_max = 1.5 * U_NOM * 10
        assert ref.p_g == pytest.approx(np.clip(p_g_ref, -p_max, p_max))
        # The droop uses the power reference before the limitation
        assert fbk_psc.w_c == pytest.approx(W_NOM + psc.k_p_psc * p_g_ref)


def test_missing_converter_voltage() -> None:
    """The signals that need the realized converter voltage are NaN without it."""
    meas = control.Measurements(0j, U_NOM, u_dc=650)
    gfl = control.CurrentVectorController(*gfl_parts(30, L_BASE))
    fbk = gfl.get_feedback(0j, meas)
    gfl.update(gfl.compute_output(1e3, 0.0, fbk), fbk)
    fbk = gfl.get_feedback(0j, meas)
    assert np.isnan(gfl.compute_output(1e3, 0.0, fbk).u_c)

    psc = control.PowerSynchronizationController(i_max=30, u_nom=U_NOM, w_nom=W_NOM)
    fbk_psc = psc.get_feedback(0j, meas)
    assert np.isnan(fbk_psc.p_g) and np.isnan(fbk_psc.w_c)  # Given by the control law
    psc.compute_output(1e3, U_NOM, fbk_psc)
    assert np.isnan(fbk_psc.p_g) and np.isnan(fbk_psc.w_c)


def test_power_reference_limiter() -> None:
    """
    The reactive current is prioritized in the maximum active power.

    The maximum active power is zero at zero voltage.

    """
    limiter = PowerReferenceLimiter(i_d_max=10, alpha_l=1e3, u_nom=300)
    limiter.update(1e-3, 300 + 0j, 6j, 0j)
    assert limiter.p_max == pytest.approx(1.5 * 300 * 8)
    limiter.update(1e-3, 0j, 0j, 0j)
    assert limiter.p_max == 0


@pytest.mark.parametrize("part", ["current_ctrl", "observer"])
def test_different_sampling_periods(part: str) -> None:
    """
    The sampling periods of the parts must equal that of the controller.

    This applies to a control law and an observer designed for a sampling period.

    """
    reference_gen, current_ctrl = gfl_parts(30, 1e-3)
    parts: dict[str, Any] = {"current_ctrl": current_ctrl, "observer": control.PLL()}
    parts[part] = SimpleNamespace(T_s=250e-6)
    with pytest.raises(ValueError, match="sampling period of SimpleNamespace"):
        control.CurrentVectorController(reference_gen, **parts)
