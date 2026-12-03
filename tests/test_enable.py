"""
Tests for gate blocking.

The tests check the physical behavior of a converter with blocked gates (open circuit,
passive rectification through the diodes) and the standby operation of the control
systems (synchronization with blocked gates and the restart), with loose tolerances.

"""

from math import pi

import numpy as np
import pytest
from helpers import im_par, ipmsm_par

import motulator.drive.control.im as im_control
import motulator.drive.control.sm as sm_control
from motulator.common.control import ComplexPIController, DiscreteComplexController
from motulator.common.model import CompositeModel, Simulation, SolverCfg
from motulator.common.utils import abc2complex
from motulator.drive import model as drive_model
from motulator.grid import control as grid_control
from motulator.grid import model as grid_model


def position_sensor() -> drive_model.DriveSensors:
    """Sensors of a sensored synchronous machine drive."""
    return drive_model.DriveSensors(theta_M=drive_model.Sensor())


def spinning_pmsm(
    w_M: float, u_dc: float | None, u_th: float = 0.0, pwm: bool = False
) -> drive_model.Drive:
    """2.2-kW IPMSM driven by an external shaft, with a constant or capacitive bus."""
    modulator = drive_model.CarrierComparison() if pwm else None
    converter = drive_model.VoltageSourceConverter(u_dc, modulator, u_th=u_th)
    dc_bus = None
    if u_dc is None:
        dc_bus = drive_model.DCBus(C_dc=2e-3, u_dc=540)
    mechanics = drive_model.ExternalRotorSpeed(w_M)
    par = ipmsm_par()
    machine = drive_model.SynchronousMachine(par)
    return drive_model.Drive(
        machine, mechanics, converter, dc_bus=dc_bus, sensors=position_sensor()
    )


def pmsm_cvc(
    sensorless: bool = True, discrete: bool = False, T_s: float = 125e-6
) -> sm_control.VectorControlSystem:
    """Current-vector control with a speed controller."""
    par = ipmsm_par()
    cfg = sm_control.CurrentVectorControllerCfg(
        i_s_max=6.5, sensorless=sensorless, discrete=discrete, T_s=T_s
    )
    return sm_control.VectorControlSystem(
        sm_control.CurrentVectorController(par, cfg),
        sm_control.SpeedController(J=0.015, alpha_s=2 * pi * 4),
    )


@pytest.mark.parametrize(
    "pwm, discrete", [(False, False), (True, False), (False, True)]
)
def test_open_circuit(pwm: bool, discrete: bool) -> None:
    """A spinning machine with blocked gates has no current and the EMF at terminals."""
    mdl = spinning_pmsm(w_M=100, u_dc=540, pwm=pwm)
    ctrl = pmsm_cvc(sensorless=False, discrete=discrete)
    ctrl.set_speed_ref(100)
    ctrl.set_enable(False)
    res = Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.05)
    assert res.success
    machine, converter = res.mdl.machine, res.mdl.converter
    assert np.max(np.abs(machine.i_s_ab)) < 1e-6
    emf = 1j * 3 * 100 * 0.545 * np.exp(1j * machine.theta_m)
    np.testing.assert_allclose(converter.u_c_ab, emf, atol=1e-6)
    assert not np.any(converter.enabled)
    assert not np.any(res.ctrl.ref.enabled)
    # The converter voltage is not measured: the feedback voltage is the open-circuit
    # voltage of the observer model, which converges to the EMF as the speed estimate
    # does, and the current controller tracks it in standby
    assert abs(res.ctrl.fbk.u_s[-1]) == pytest.approx(3 * 100 * 0.545, rel=1e-3)
    assert res.ctrl.ref.u_s[-1] == pytest.approx(res.ctrl.fbk.u_s[-1], abs=1)


def test_enable_sampled_once() -> None:
    """The gate enable is evaluated once per sampling instant, so that the converter and
    the control system use the same value, also for an enable with a state."""
    calls: list[float] = []

    def enable(t: float) -> bool:
        calls.append(t)
        return len(calls) % 2 == 0  # Alternates at every evaluation

    mdl = spinning_pmsm(w_M=0, u_dc=540)
    ctrl = pmsm_cvc(sensorless=False)
    ctrl.set_speed_ref(0)
    ctrl.set_enable(enable)
    res = Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=1e-3)
    assert calls == list(res.ctrl.t)
    # Gate enable of the converter within each sampling period
    k = np.searchsorted(res.ctrl.t, res.mdl.t, side="right") - 1
    within = ~np.isin(res.mdl.t, res.ctrl.t)
    np.testing.assert_array_equal(
        res.mdl.converter.enabled[within], res.ctrl.ref.enabled[k[within]]
    )


def test_enable_direct_call() -> None:
    """A direct call of the control system evaluates the gate enable itself."""
    mdl = spinning_pmsm(w_M=0, u_dc=540)
    ctrl = pmsm_cvc(sensorless=False)
    ctrl.set_speed_ref(0)
    ctrl.set_enable(lambda t: t > 0)
    ctrl(mdl)
    ctrl(mdl)
    np.testing.assert_array_equal(ctrl.post_process().ref.enabled, [False, True])


# The long sampling period with a single evaluation point per period gives integration
# intervals with several diode transitions and no solution points
@pytest.mark.parametrize("N_eval, T_s", [(0, 125e-6), (1, 1e-3)])
def test_passive_rectification(N_eval: int, T_s: float) -> None:
    """Above the diode turn-on, the machine charges the DC bus through the diodes."""
    mdl = spinning_pmsm(w_M=400, u_dc=None, u_th=1.5)
    ctrl = pmsm_cvc(sensorless=False, T_s=T_s)
    ctrl.set_speed_ref(400)
    ctrl.set_enable(False)
    res = Simulation(mdl, ctrl, show_progress=False).simulate(0.01, N_eval=N_eval)
    assert res.success
    converter, dc_bus = res.mdl.converter, res.mdl.dc_bus
    assert dc_bus.u_dc[-1] > 560
    assert np.min(converter.i_dc_int) < -5
    assert np.all(converter.i_dc_int < 1e-6)
    # The AC power equals the DC power, the diode drops included
    p_ac = 1.5 * np.real(converter.u_c_ab * np.conj(converter.i_c_ab))
    p_dc = (converter.u_dc + 2 * 1.5) * converter.i_dc_int
    np.testing.assert_allclose(p_ac, p_dc, atol=1)


def test_two_blocked_converters() -> None:
    """Two converters with blocked gates on a shared DC bus have their own events."""
    converters = [drive_model.VoltageSourceConverter() for _ in range(2)]
    dc_bus = drive_model.DCBus(C_dc=2e-3, u_dc=540)
    models, ctrls = {}, {}
    for name, converter, w_M in zip(
        ["gen", "idle"], converters, [400, 100], strict=True
    ):
        mechanics = drive_model.ExternalRotorSpeed(w_M)
        machine = drive_model.SynchronousMachine(ipmsm_par())
        models[name] = drive_model.Drive(
            machine, mechanics, converter, dc_bus=dc_bus, sensors=position_sensor()
        )
        ctrls[name] = pmsm_cvc(sensorless=False)
        ctrls[name].set_speed_ref(w_M)
        ctrls[name].set_enable(False)
    mdl = CompositeModel(models)
    res = Simulation(mdl, ctrls, show_progress=False).simulate(t_stop=0.01)
    assert res.success
    assert res.mdl.gen.dc_bus.u_dc[-1] > 560
    assert np.max(np.abs(res.mdl.idle.machine.i_s_ab)) < 1e-6


@pytest.mark.parametrize("system", ["drive", "grid"])
def test_discharged_dc_bus(system: str) -> None:
    """A discharged DC bus is charged with blocked gates, the PWM compensation set."""
    converter = drive_model.VoltageSourceConverter(u_th=1.5)
    dc_bus = drive_model.DCBus(C_dc=1e-3, u_dc=0)
    d_err = sm_control.InverterNonlinearity(t_d=1e-6, u_th=1.5)
    if system == "drive":
        mechanics = drive_model.ExternalRotorSpeed(100)
        machine = drive_model.SynchronousMachine(ipmsm_par())
        mdl = drive_model.Drive(
            machine, mechanics, converter, dc_bus=dc_bus, sensors=position_sensor()
        )
        ctrl = pmsm_cvc(sensorless=False)
        ctrl.pwm = sm_control.PWM(d_err=d_err)
        ctrl.set_speed_ref(100)
    else:
        mdl = grid_model.GridConverterSystem(
            converter,
            grid_model.LFilter(L_f=10e-3),
            grid_model.ThreePhaseSource(w_g=2 * pi * 50, e_g=np.sqrt(2 / 3) * 400),
            dc_bus=dc_bus,
        )
        cfg = grid_control.CurrentVectorControllerCfg(i_max=30, L=10e-3)
        ctrl = grid_control.GridConverterControlSystem(
            grid_control.CurrentVectorController(cfg), pwm=grid_control.PWM(d_err=d_err)
        )
        ctrl.set_power_ref(0)
        ctrl.set_reactive_power_ref(0)
    ctrl.set_enable(False)
    res = Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.005)
    assert res.success
    assert res.mdl.dc_bus.u_dc[-1] > 10


def test_standby_feedforward_current() -> None:
    """With blocked gates, the PWM compensation uses the measured currents, so it
    vanishes in the standby duty ratios once the current has decayed."""

    def sign(i: np.ndarray) -> np.ndarray:
        return np.tanh(i / 0.1)  # Smooth, insensitive to numerical residuals

    mdl = drive_model.Drive(
        drive_model.SynchronousMachine(ipmsm_par()),
        drive_model.MechanicalSystem(J=0.015),
        drive_model.VoltageSourceConverter(540, drive_model.ZOH(t_d=2e-6), sign=sign),
        sensors=position_sensor(),
    )
    ctrl = pmsm_cvc(sensorless=False)
    d_err = sm_control.InverterNonlinearity(t_d=2e-6, sign=sign)
    ctrl.pwm = sm_control.PWM(d_err=d_err)
    ctrl.set_speed_ref(2 * pi * 15)
    ctrl.set_enable(lambda t: t < 0.1)
    mdl.mechanics.set_external_load_torque(5)
    res = Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.11)
    assert res.success
    standby = res.ctrl.t > 0.105
    ref, fbk = res.ctrl.ref, res.ctrl.fbk
    assert np.max(np.abs(fbk.i_s[standby])) < 1e-6
    # The duty ratios equal those of the limited voltage reference, whose angle is
    # advanced in the modulation
    u_c_ab = 540 * abc2complex(ref.d_abc[standby].T)
    theta = fbk.theta_c + ctrl.inner_ctrl.k_comp * ref.T_s * fbk.w_c
    u_c_ab_lim = np.exp(1j * theta[standby]) * ref.u_s_lim[standby]
    assert u_c_ab == pytest.approx(u_c_ab_lim, abs=1e-6)


@pytest.mark.parametrize("sensorless", [True, False])
def test_drive_restart(sensorless: bool) -> None:
    """The drive starts from standby and restarts after coasting with blocked gates."""
    par = ipmsm_par()
    mechanics = drive_model.MechanicalSystem(J=0.015)
    mdl = drive_model.Drive(
        drive_model.SynchronousMachine(par),
        mechanics,
        drive_model.VoltageSourceConverter(u_dc=540),
        sensors=None if sensorless else position_sensor(),
    )
    ctrl = pmsm_cvc(sensorless)
    ctrl.set_speed_ref(lambda t: (t > 0.02) * 2 * pi * 30)
    ctrl.set_enable(lambda t: 0.02 <= t < 0.3 or t >= 0.35)
    mechanics.set_external_load_torque(lambda t: (t > 0.2) * 5)
    res = Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.6)
    assert res.success
    t, w_M = res.mdl.t, res.mdl.mechanics.w_M
    i_s = np.abs(res.mdl.machine.i_s_ab)
    # Standby before the start and coasting with the gates blocked, the current having
    # decayed through the diodes
    assert np.max(i_s[t < 0.02]) < 1e-6
    assert np.max(i_s[(t > 0.31) & (t < 0.35)]) < 1e-6
    assert np.interp(0.35, t, w_M) < 0.95 * np.interp(0.3, t, w_M)
    # The flying start: the standby output and the first output after the release are
    # the zero vector, and the catch at the second step gives the speed. The speed
    # estimate holds while the current decays through the diodes.
    if sensorless:
        k = np.searchsorted(res.ctrl.t, 0.3)
        w_M_hold = res.ctrl.fbk.w_M[k - 1 : k + 16]
        assert w_M_hold == pytest.approx(w_M_hold[0], rel=0.01)
        k = np.searchsorted(res.ctrl.t, 0.35)
        assert res.ctrl.ref.d_abc[k - 1 : k + 1] == pytest.approx(0.5)
        w_M_est = res.ctrl.fbk.w_M[k + 1]
        assert w_M_est == pytest.approx(np.interp(res.ctrl.t[k + 1], t, w_M), rel=0.02)
    # Restart and speed tracking
    assert np.interp(0.6, t, w_M) == pytest.approx(2 * pi * 30, rel=0.05)
    assert np.max(i_s[t > 0.35]) < 1.1 * 6.5


@pytest.mark.parametrize("ctrl_type", ["cvc", "discrete_cvc", "fvc"])
def test_flying_start_zero_torque(ctrl_type: str) -> None:
    """A sensorless drive released with zero torque after a decelerating coast draws no
    current beyond the short-circuit pulse of the zero-voltage periods."""
    par = ipmsm_par()
    mechanics = drive_model.MechanicalSystem(J=0.015)
    mdl = drive_model.Drive(
        drive_model.SynchronousMachine(par),
        mechanics,
        drive_model.VoltageSourceConverter(u_dc=540),
    )
    if ctrl_type == "fvc":
        vector_ctrl = sm_control.FluxVectorController(
            par, sm_control.FluxVectorControllerCfg(i_s_max=6.5)
        )
    else:
        cfg = sm_control.CurrentVectorControllerCfg(
            i_s_max=6.5, discrete=ctrl_type == "discrete_cvc"
        )
        vector_ctrl = sm_control.CurrentVectorController(par, cfg)
    ctrl = sm_control.VectorControlSystem(vector_ctrl)
    ctrl.set_torque_ref(lambda t: (t < 0.3) * 8.0)
    ctrl.set_enable(lambda t: t < 0.3 or t >= 0.43)
    mechanics.set_external_load_torque(lambda t: (t > 0.3) * 10.0)
    res = Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.48)
    assert res.success
    t, w_M = res.mdl.t, res.mdl.mechanics.w_M
    # The machine decelerates while coasting, so the open-circuit model of the observer
    # and the integral state of the current controller are off at the release
    w_M_rel = np.interp(0.43, t, w_M)
    assert w_M_rel < 0.5 * np.interp(0.3, t, w_M)
    # The catch at the second sampling instant after the release
    k = np.searchsorted(res.ctrl.t, 0.43) + 1
    assert np.flatnonzero(res.ctrl.fbk.caught).tolist() == [k]
    assert res.ctrl.fbk.w_M[k] == pytest.approx(w_M_rel, rel=0.02)
    theta_m = np.interp(res.ctrl.t[k], t, res.mdl.machine.theta_m)
    assert abs(np.angle(np.exp(1j * (res.ctrl.fbk.theta_m[k] - theta_m)))) < 0.05
    # The back-EMF drives the current during the two zero-voltage periods, after which
    # the control continues with zero torque from the initialized states
    i_sc = 2 * 3 * w_M_rel * 0.545 * 125e-6 / 0.051
    assert np.max(np.abs(res.mdl.machine.i_s_ab[t > 0.43])) < 1.2 * i_sc


def test_catch_with_residual_current() -> None:
    """The flying start leaves the estimates if the current has not decayed, since the
    resistive decay of the current would be taken for the back-EMF."""
    par = ipmsm_par()
    machine = drive_model.SynchronousMachine(par)
    machine.state.psi_s_dq = complex(par.psi_s_dq(5 + 0j))  # Residual d-axis current
    mechanics = drive_model.ExternalRotorSpeed(0)
    mdl = drive_model.Drive(
        machine, mechanics, drive_model.VoltageSourceConverter(u_dc=540)
    )
    vector_ctrl = sm_control.CurrentVectorController(
        par, sm_control.CurrentVectorControllerCfg(i_s_max=6.5)
    )
    vector_ctrl.observer.flux_observer.psi_s = machine.state.psi_s_dq
    ctrl = sm_control.VectorControlSystem(vector_ctrl)
    ctrl.set_torque_ref(0)
    ctrl.set_enable(lambda t: t >= 125e-6)  # Blocked for one sampling period
    res = Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=1e-3)
    assert res.success
    assert abs(res.ctrl.fbk.i_s[1]) > 3  # The current has not decayed at the release
    assert np.max(np.abs(res.ctrl.fbk.w_M)) < 0.1
    assert np.max(np.abs(res.ctrl.fbk.theta_m)) < 0.01


def test_catch_without_magnets() -> None:
    """The flying start leaves the estimates of a machine without magnets."""
    par = drive_model.SynchronousMachinePars(
        n_p=2, R_s=0.54, L_d=41.5e-3, L_q=6.2e-3, psi_f=0
    )
    ctrl = sm_control.CurrentVectorController(
        par, sm_control.CurrentVectorControllerCfg(i_s_max=10, psi_s_min=0.5)
    )
    observer = ctrl.observer
    observer.w_M = 100
    observer.flux_observer.theta_m = 1
    assert not observer.catch(delta_i_s_ab=1j, i_s_ab=1j, T_s=125e-6)
    assert observer.w_M == 100
    assert observer.flux_observer.theta_m == 1


@pytest.mark.parametrize("discrete", [False, True])
def test_controller_preset(discrete: bool) -> None:
    """The preset integral state (used after the catch) is the steady state, in which
    the output with zero reference and feedback holds."""
    T_s, u, w_c = 125e-6, 100j, 300.0
    ctrl: ComplexPIController | DiscreteComplexController
    if discrete:
        ctrl = DiscreteComplexController(alpha_c=2 * pi * 200, T_s=T_s)
    else:
        ctrl = ComplexPIController(k_p=2500, k_i=1.6e6, k_t=1250)
    ctrl.preset(u, w_c)
    if isinstance(ctrl, DiscreteComplexController):
        ctrl.u_lim = u  # The steady state includes the previous output
    for _ in range(3):
        assert ctrl.compute_output(0j, 0j) == pytest.approx(u)
        ctrl.update(T_s, u, w_c)


@pytest.mark.parametrize("sensorless", [False, True])
@pytest.mark.parametrize("ctrl_type", ["cvc", "fvc"])
def test_induction_machine_restart(ctrl_type: str, sensorless: bool) -> None:
    """An induction machine drive starts and restarts after its flux has decayed within
    the current limit, the flux estimate decaying with it (the speed estimate of a
    sensorless drive holds, which suffices here, since the unloaded machine keeps its
    speed)."""
    par = im_par()
    mechanics = drive_model.MechanicalSystem(J=0.015)
    sensors = None if sensorless else drive_model.DriveSensors(w_M=drive_model.Sensor())
    mdl = drive_model.Drive(
        drive_model.InductionMachine(par),
        mechanics,
        drive_model.VoltageSourceConverter(u_dc=540),
        sensors=sensors,
    )
    if ctrl_type == "fvc":
        vector_ctrl = im_control.FluxVectorController(
            par,
            im_control.FluxVectorControllerCfg(
                psi_s_nom=0.9, i_s_max=7, sensorless=sensorless
            ),
        )
    else:
        cfg = im_control.CurrentVectorControllerCfg(
            psi_s_nom=0.9, i_s_max=7, sensorless=sensorless
        )
        vector_ctrl = im_control.CurrentVectorController(par, cfg)
    ctrl = im_control.VectorControlSystem(
        vector_ctrl, im_control.SpeedController(J=0.015, alpha_s=2 * pi * 4)
    )
    ctrl.set_speed_ref(2 * pi * 30)
    ctrl.set_enable(lambda t: t < 0.3 or t >= 0.5)
    res = Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.8)
    assert res.success
    t, w_M = res.mdl.t, res.mdl.mechanics.w_M
    assert np.max(np.abs(res.mdl.machine.i_s_ab)) < 1.05 * 7
    assert np.max(np.abs(res.mdl.machine.i_s_ab[(t > 0.35) & (t < 0.5)])) < 1e-6
    psi_R = np.abs(res.mdl.machine.psi_r_dq[np.searchsorted(t, 0.5)])
    assert psi_R < 0.2
    k = np.searchsorted(res.ctrl.t, 0.5) - 1
    assert np.abs(res.ctrl.fbk.psi_r[k]) == pytest.approx(psi_R, abs=0.02)
    assert np.interp(0.8, t, w_M) == pytest.approx(2 * pi * 30, rel=0.05)


def test_signal_injection_start() -> None:
    """A signal-injection drive starts from standby."""
    par = ipmsm_par()
    mdl = drive_model.Drive(
        drive_model.SynchronousMachine(par),
        drive_model.MechanicalSystem(J=0.015),
        drive_model.VoltageSourceConverter(u_dc=540),
    )
    cfg = sm_control.CurrentVectorControllerCfg(i_s_max=6.5, alpha_o=2 * pi * 40)
    ctrl = sm_control.VectorControlSystem(
        sm_control.SignalInjectionController(par, cfg),
        sm_control.SpeedController(J=0.015, alpha_s=2 * pi * 4),
    )
    ctrl.set_speed_ref(lambda t: (t > 0.02) * 20)
    ctrl.set_enable(lambda t: t >= 0.02)
    res = Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.4)
    assert res.success
    assert res.mdl.mechanics.w_M[-1] == pytest.approx(20, rel=0.05)


def test_signal_injection_coast() -> None:
    """The angle estimate of a signal-injection drive follows the speed estimate while
    the gates are blocked."""
    par = ipmsm_par()
    mdl = drive_model.Drive(
        drive_model.SynchronousMachine(par),
        drive_model.MechanicalSystem(J=0.015),
        drive_model.VoltageSourceConverter(u_dc=540),
    )
    cfg = sm_control.CurrentVectorControllerCfg(i_s_max=6.5, J=0.015)
    ctrl = sm_control.VectorControlSystem(
        sm_control.SignalInjectionController(par, cfg),
        sm_control.SpeedController(J=0.015, alpha_s=2 * pi * 4),
    )
    ctrl.set_speed_ref(lambda t: (t > 0.02) * 2 * pi)  # Electrical 3 Hz
    ctrl.set_enable(lambda t: t >= 0.02 and not 0.3 <= t < 0.33)
    mdl.mechanics.set_external_load_torque(lambda t: (t > 0.15) * 5)
    res = Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.7)
    assert res.success
    t = res.ctrl.t
    w_M = np.interp(t, res.mdl.t, res.mdl.mechanics.w_M)
    theta_m = np.interp(t, res.mdl.t, np.unwrap(res.mdl.machine.theta_m))
    # The load reverses the coasting drive, which the speed estimate of the mechanical
    # model follows
    assert np.interp(0.33, t, w_M) < 0
    blocked = (t >= 0.3) & (t < 0.33)
    assert np.max(np.abs(res.ctrl.fbk.w_M[blocked] - w_M[blocked])) < 0.5
    err = np.angle(np.exp(1j * (theta_m - res.ctrl.fbk.theta_m)))
    assert np.max(np.abs(err)) < np.radians(2)
    assert np.mean(w_M[t > 0.65]) == pytest.approx(2 * pi, rel=0.05)


def test_grid_converter_startup() -> None:
    """The DC bus is charged through the diodes and the PLL locks with blocked gates."""
    U_NOM, W_NOM = np.sqrt(2 / 3) * 400, 2 * pi * 50
    Z_BASE = U_NOM / (np.sqrt(2) * 14.5)
    L_BASE, R = Z_BASE / W_NOM, 0.02 * Z_BASE
    converter = grid_model.VoltageSourceConverter()
    dc_bus = grid_model.DCBus(C_dc=1e-3, u_dc=500)
    ac_filter = grid_model.LCLFilter(
        L_fc=0.1 * L_BASE, L_fg=0.05 * L_BASE, C_f=0.1e-3, R_fc=R, R_fg=R
    )
    mdl = grid_model.GridConverterSystem(
        converter,
        ac_filter,
        grid_model.ThreePhaseSource(w_g=W_NOM, e_g=U_NOM),
        dc_bus=dc_bus,
    )
    cfg = grid_control.CurrentVectorControllerCfg(i_max=30, L=0.15 * L_BASE)
    dc_ctrl = grid_control.DCBusVoltageController(
        C_dc=1e-3, alpha_dc=2 * pi * 30, p_max=10e3
    )
    ctrl = grid_control.GridConverterControlSystem(
        grid_control.CurrentVectorController(cfg), dc_ctrl
    )
    ctrl.set_dc_bus_voltage_ref(650)
    ctrl.set_reactive_power_ref(0)
    ctrl.set_enable(lambda t: t >= 0.04)
    cfg_solver = SolverCfg(rtol=1e-5, atol=1e-8)
    res = Simulation(mdl, ctrl, show_progress=False, cfg=cfg_solver).simulate(0.12)
    assert res.success
    t = res.mdl.t
    # Charging through the diodes at least to the peak line-to-line voltage (the filter
    # rings, so the DC-bus voltage overshoots), then no current
    u_dc = np.interp(0.039, t, res.mdl.dc_bus.u_dc)
    assert np.sqrt(2) * 400 < u_dc < 1.2 * np.sqrt(2) * 400
    assert np.max(np.abs(res.mdl.ac_filter.i_c_ab[(t > 0.035) & (t < 0.04)])) < 1e-6
    # The PLL has locked before the gates are released
    k = np.searchsorted(res.ctrl.t, 0.04)
    theta_g = np.angle(np.interp(res.ctrl.t[k], t, res.mdl.ac_filter.e_g_ab))
    assert abs(np.angle(np.exp(1j * (res.ctrl.fbk.theta_c[k] - theta_g)))) < pi / 180
    # DC-bus voltage control after the start
    assert res.mdl.dc_bus.u_dc[-1] == pytest.approx(650, rel=0.01)


def test_unsupported_controllers() -> None:
    """Controllers without a standby output reject gate blocking."""
    cfg = grid_control.PowerSynchronizationControllerCfg(i_max=20)
    ctrl = grid_control.GridConverterControlSystem(
        grid_control.PowerSynchronizationController(cfg)
    )
    ctrl.set_power_ref(0)
    ctrl.set_ac_voltage_ref(np.sqrt(2 / 3) * 400)
    ctrl.set_enable(False)
    mdl = grid_model.GridConverterSystem(
        grid_model.VoltageSourceConverter(u_dc=650),
        grid_model.LFilter(L_f=10e-3),
        grid_model.ThreePhaseSource(w_g=2 * pi * 50, e_g=np.sqrt(2 / 3) * 400),
    )
    with pytest.raises(TypeError):
        Simulation(mdl, ctrl, show_progress=False).simulate(0.001)
