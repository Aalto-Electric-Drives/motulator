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
    assert_arguments_stored,
    grid_source,
)

from motulator.common.model import SimulationResults
from motulator.grid import control, model
from motulator.grid.control._common import PowerReferenceLimiter
from motulator.grid.control._gfm_observer import DisturbanceObserver
from motulator.grid.control._gfm_sequence_observer import SequenceObserver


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
    """The frequency estimate has a double pole at `-alpha_pll`, and the voltage is
    filtered with the bandwidth `2*alpha_pll`."""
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


def test_own_parts() -> None:
    """The grid-following controller needs only the interfaces of its parts and the
    required signals of the observer. Own parts give the same response as the default
    ones, and their own signals are saved also while the gates are blocked."""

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


def test_dual_voltage_forming() -> None:
    """Dual-voltage-forming control tracks the DC-bus voltage and feeds the power."""
    u_dc_ref, p_ext = 650.0, -5e3
    converter = model.VoltageSourceConverter()
    dc_bus = model.DCBus(C_dc=1e-3, u_dc=u_dc_ref)
    dc_bus.set_external_dc_current(lambda t: (t > 0.05) * p_ext / u_dc_ref)
    R_f = 0.05 * Z_BASE
    mdl = model.GridConverterSystem(
        converter,
        model.LFilter(L_f=0.15 * L_BASE, R_f=R_f, L_g=0.6 * L_BASE),
        grid_source(),
        dc_bus=dc_bus,
    )
    inner_ctrl = control.DualVoltageFormingController(
        i_max=30, L=0.3 * L_BASE, C_dc=1e-3, R=R_f, u_nom=U_NOM, w_nom=W_NOM
    )
    with pytest.raises(ValueError):  # The inner controller controls the DC-bus voltage
        dc_ctrl = control.DCBusVoltageController(C_dc=1e-3, alpha_dc=2 * np.pi * 30)
        control.GridConverterControlSystem(inner_ctrl, dc_ctrl)
    ctrl = control.GridConverterControlSystem(inner_ctrl)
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
    assert p_g + 1.5 * R_f * np.mean(np.abs(res.mdl.ac_filter.i_c_ab[end]) ** 2) == (
        pytest.approx(p_ext_end, rel=0.03)
    )
    assert np.min(u_dc) > 0.85 * u_dc_ref  # Dip at the power step
    # The estimated external power, excluding the losses, matches the actual one
    fbk, ctrl_end = res.ctrl.fbk, res.ctrl.t > 0.55
    p_ext_est = fbk.p_dis + fbk.p_g + 1.5 * R_f * np.abs(fbk.i_c) ** 2
    assert np.mean(p_ext_est[ctrl_end]) == pytest.approx(p_ext_end, rel=0.03)
    assert_controller_coordinates(res)


@pytest.mark.parametrize("method", ["observer", "psc"])
def test_grid_forming(method: str) -> None:
    """Grid-forming control tracks the active power reference."""
    if method == "observer":
        inner_ctrl: Any = control.ObserverBasedGridFormingController(
            i_max=30, L=0.35 * L_BASE, u_nom=U_NOM, w_nom=W_NOM, R_a=0.2 * Z_BASE
        )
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


@pytest.mark.parametrize("u_dc", [650, 520], ids=["linear", "overmodulation"])
def test_grid_forming_unbalanced(u_dc: float) -> None:
    """Sequence-separated grid-forming control suppresses the negative sequence and
    tracks the power reference, also when the PWM saturates."""
    inner_ctrl = control.SequenceObserverBasedGridFormingController(
        i_max=30, i_d_max=25, L=0.35 * L_BASE, u_nom=U_NOM, w_nom=W_NOM, T_s=250e-6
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
    """Converter voltages held over the sampling periods and the currents of the exact
    hold-equivalent model, with the grid-voltage sequences `u_gp` and `u_gn`."""
    T_s = t[1] - t[0]
    u_c_ab = 0.9 * U_NOM * np.exp(1j * (W_NOM * t + 0.3))
    exp_p = np.exp(1j * W_NOM * t)
    exp_t = np.exp(1j * W_NOM * T_s)
    e_g_int = u_gp * exp_p * (exp_t - 1) - u_gn / exp_p * (1 / exp_t - 1)
    di_c_ab = (T_s * u_c_ab - e_g_int / (1j * W_NOM)) / L
    return u_c_ab, np.concatenate(([0j], np.cumsum(di_c_ab)[:-1]))


def test_observers() -> None:
    """The disturbance observers have the designed estimation-error dynamics, and the
    sequence separation is exact in the periodic steady state."""
    T_s, L, alpha_o = 125e-6, 0.2 * L_BASE, W_NOM
    t = T_s * np.arange(10)

    # The error of the balanced observer decays at the pole exp(-alpha_o*T_s)
    u_g, err = 0.8 * U_NOM, []
    observer = DisturbanceObserver(U_NOM, W_NOM, L, 0.0, alpha_o, T_s)
    for u_c_ab, i_c_ab in zip(*exact_model(u_g, 0, L, t), strict=True):
        out = observer.compute_output(u_c_ab, control.Measurements(i_c_ab, 0j, 650))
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
        observer, err = SequenceObserver(U_NOM, W_NOM, L, w_o, zeta_o, T_s), []
        for u_c_ab, i_c_ab, t_k in zip(u_c, i_c, t, strict=True):
            out = observer.compute_output(u_c_ab, control.Measurements(i_c_ab, 0j, 650))
            observer.update(T_s, out)
            err.append([u_gp - out.u_gp, u_gn * np.exp(-2j * W_NOM * t_k) - out.u_gn])
        e = np.array(err)
        z_1, z_2 = np.exp((s_ab - 1j * W_NOM) * T_s)
        e_pred = (z_1 + z_2) * e[1:-1] - z_1 * z_2 * e[:-2]
        assert e[2:] == pytest.approx(e_pred, abs=1e-9 * U_NOM)

    # Exact sequence separation
    observer = SequenceObserver(U_NOM, W_NOM, L, W_NOM, 1.0, T_s)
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
    i_max = 1.3 * U_NOM / Z_BASE
    inner_ctrl = control.ObserverBasedGridFormingController(
        i_max=i_max, L=0.35 * L_BASE, u_nom=U_NOM, w_nom=W_NOM, R_a=0.2 * Z_BASE
    )
    ctrl = control.GridConverterControlSystem(inner_ctrl)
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
        fbk_psc = control.PowerSynchronizationFeedbacks(i_c=0j, theta_c=0.0, u_c=U_NOM)
        ref = psc.compute_output(p_g_ref, U_NOM, fbk_psc)
        p_max = 1.5 * U_NOM * 10
        assert ref.p_g == pytest.approx(np.clip(p_g_ref, -p_max, p_max))
        # The droop uses the power reference before the limitation
        assert fbk_psc.w_c == pytest.approx(W_NOM + psc.k_p_psc * p_g_ref)


def test_power_reference_limiter() -> None:
    """The reactive current is prioritized in the maximum active power, which is zero
    at zero voltage."""
    limiter = PowerReferenceLimiter(i_d_max=10, alpha_l=1e3, u_nom=300)
    limiter.update(1e-3, 300 + 0j, 6j)
    assert limiter.p_max == pytest.approx(1.5 * 300 * 8)
    limiter.update(1e-3, 0j, 0j)
    assert limiter.p_max == 0


def test_controllers_store_arguments() -> None:
    """The controllers and their parts store their arguments, e.g., for exporting
    them."""
    nom = {"u_nom": 300.0, "w_nom": 310.0}
    cases: list[tuple[Any, dict[str, float]]] = [
        (
            control.ObserverBasedGridFormingController,
            {"i_max": 30, "L": 1e-3, "R": 0.1, "R_a": 2, "k_v": 3}
            | {"alpha_o": 300, "alpha_c": 900, "T_s": 1e-4},
        ),
        (
            control.SequenceObserverBasedGridFormingController,
            {"i_max": 30, "i_d_max": 25, "L": 1e-3, "R": 0.1, "R_a": 2, "k_v": 3}
            | {"k_n": 4, "alpha_c": 900, "alpha_l": 200, "w_o": 300, "zeta_o": 0.8}
            | {"T_s": 1e-4},
        ),
        (
            control.DualVoltageFormingController,
            {"i_max": 30, "L": 1e-3, "C_dc": 1e-3, "R": 0.1, "k_d": 0.02, "k_v": 3}
            | {"alpha_dc": 40, "alpha_o": 300, "alpha_o_dc": 200, "alpha_c": 900}
            | {"T_s": 1e-4},
        ),
        (
            control.PowerSynchronizationController,
            {"i_max": 30, "R": 0.1, "R_a": 2, "w_b": 20, "T_s": 1e-4},
        ),
    ]
    for controller, kwargs in cases:
        assert_arguments_stored(controller, **kwargs, **nom)
    # Default gains
    ctrl = control.ObserverBasedGridFormingController(i_max=30, L=1e-3, **nom)
    assert (ctrl.R_a, ctrl.k_v) == (0.25 * 300 / 30, 2 * np.pi * 50 / 310)
    ctrl = control.SequenceObserverBasedGridFormingController(30, 25, L=1e-3, **nom)
    assert ctrl.R_a == 0.2 * 300 / 30
    assert control.PowerSynchronizationController(30, **nom).R_a == 0.25 * 300 / 30
    ctrl = control.DualVoltageFormingController(30, L=1e-3, C_dc=1e-3, **nom)
    assert (ctrl.k_d, ctrl.k_v) == (1 / (1.5 * 30), 2 * np.pi * 100 / 310)
    reference_gen = assert_arguments_stored(control.CurrentReferenceGenerator, i_max=30)
    pll = assert_arguments_stored(control.PLL, u_nom=300, w_nom=310, alpha_pll=100)
    law = assert_arguments_stored(
        control.CurrentController, L=1e-3, alpha_c=900, alpha_i=500
    )
    assert_arguments_stored(
        control.CurrentVectorController,
        reference_gen=reference_gen,
        current_ctrl=law,
        observer=pll,
        T_s=1e-4,
    )


@pytest.mark.parametrize("part", ["current_ctrl", "observer"])
def test_different_sampling_periods(part: str) -> None:
    """A control law and an observer designed for a sampling period must have that of
    the controller."""
    reference_gen, current_ctrl = gfl_parts(30, 1e-3)
    parts: dict[str, Any] = {"current_ctrl": current_ctrl, "observer": control.PLL()}
    parts[part] = SimpleNamespace(T_s=250e-6)
    with pytest.raises(ValueError, match="sampling period of SimpleNamespace"):
        control.CurrentVectorController(reference_gen, **parts)
