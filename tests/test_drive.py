"""
Closed-loop tests for machine drives.

The tests check physical properties of the closed-loop response (speed tracking, torque
balance, and speed estimation) with loose tolerances. They catch broken interfaces and
sign errors but tolerate retuning of the controllers. The published models and
parameters are from the following references.

[Tuo2010] Tuovinen, Hinkkanen, Luomi, "Modeling of saturation due to main and leakage
flux interaction in induction machines," IEEE Trans. Ind. Appl., 2010,
https://doi.org/10.1109/TIA.2010.2045210

[Mol2021] Mölsä, Tiitinen, Saarakkala, Peretti, Hinkkanen, "Standstill identification of
an induction motor model including deep-bar and saturation characteristics," IEEE Trans.
Ind. Appl., 2021, https://doi.org/10.1109/TIA.2021.3089458

[Hin2010] Hinkkanen, Harnefors, Luomi, "Reduced-order flux observers with
stator-resistance adaptation for speed-sensorless induction motor drives," IEEE Trans.
Power Electron., 2010, https://doi.org/10.1109/TPEL.2009.2039650

"""

import pickle
from dataclasses import replace
from math import inf, pi, tanh
from typing import Any

import numpy as np
import pytest
from helpers import (
    im_deep_bar_par,
    im_mutual_par,
    im_par,
    im_sat_par,
    ipmsm_par,
    op_par,
)

import motulator.drive.control.im as im_control
import motulator.drive.control.sm as sm_control
from motulator.common.control import DiscreteComplexController, InverterNonlinearity
from motulator.drive import model
from motulator.drive.control import _sm_flux_vector
from motulator.drive.utils import ControlLoci, MagneticModel

T_STOP = 0.6
T_LOAD = 0.3


def ipmsm_drive(
    pwm: bool, G_c: float = 0.0, sensored: bool = False, sampling_delay: float = 0.0
) -> model.Drive:
    """2.2-kW IPMSM drive, with a position sensor if `sensored`."""
    par = ipmsm_par(G_c)
    modulator = model.CarrierComparison(sampling_delay=sampling_delay) if pwm else None
    sensors = model.DriveSensors(theta_M=model.Sensor()) if sensored else None
    return model.Drive(
        model.SynchronousMachine(par),
        model.MechanicalSystem(J=0.015),
        model.VoltageSourceConverter(u_dc=540, modulator=modulator),
        sensors=sensors,
    )


def im_drive(G_c: float = 0.0, sensored: bool = False) -> model.Drive:
    """2.2-kW induction machine drive, with a speed sensor if `sensored`."""
    par = im_par(G_c)
    sensors = model.DriveSensors(w_M=model.Sensor()) if sensored else None
    return model.Drive(
        model.InductionMachine(par),
        model.MechanicalSystem(J=0.015),
        model.VoltageSourceConverter(u_dc=540),
        sensors=sensors,
    )


def ipmsm_fvc(sensorless: bool) -> sm_control.VectorControlSystem:
    par = ipmsm_par()
    cfg = sm_control.FluxVectorControllerCfg(i_s_max=6.5, sensorless=sensorless)
    return sm_control.VectorControlSystem(
        sm_control.FluxVectorController(par, cfg),
        sm_control.SpeedController(J=0.015, alpha_s=2 * pi * 4),
    )


def ipmsm_cvc(sensorless: bool) -> sm_control.VectorControlSystem:
    par = ipmsm_par()
    cfg = sm_control.CurrentVectorControllerCfg(i_s_max=6.5, sensorless=sensorless)
    return sm_control.VectorControlSystem(
        sm_control.CurrentVectorController(par, cfg),
        sm_control.SpeedController(J=0.015, alpha_s=2 * pi * 4),
    )


def ipmsm_cvc_discrete() -> sm_control.VectorControlSystem:
    par = ipmsm_par()
    cfg = sm_control.CurrentVectorControllerCfg(i_s_max=6.5, discrete=True)
    return sm_control.VectorControlSystem(
        sm_control.CurrentVectorController(par, cfg),
        sm_control.SpeedController(J=0.015, alpha_s=2 * pi * 4),
    )


def ipmsm_signal_inj(N_inj: int = 1) -> sm_control.VectorControlSystem:
    par = ipmsm_par()
    # Signal injection is always sensorless, regardless of the cfg. The sampling period
    # is scaled to keep the injection frequency at 4 kHz.
    cfg = sm_control.CurrentVectorControllerCfg(
        i_s_max=6.5, alpha_o=2 * pi * 40, sensorless=False, T_s=125e-6 / N_inj
    )
    return sm_control.VectorControlSystem(
        sm_control.SignalInjectionController(par, cfg, N_inj=N_inj),
        sm_control.SpeedController(J=0.015, alpha_s=2 * pi * 4),
    )


def im_cvc() -> im_control.VectorControlSystem:
    cfg = im_control.CurrentVectorControllerCfg(
        psi_s_nom=1.04, i_s_max=10.6, sensorless=True
    )
    return im_control.VectorControlSystem(
        im_control.CurrentVectorController(im_par(), cfg),
        im_control.SpeedController(J=0.015, alpha_s=2 * pi * 4),
    )


def im_cvc_discrete() -> im_control.VectorControlSystem:
    cfg = im_control.CurrentVectorControllerCfg(
        psi_s_nom=1.04, i_s_max=10.6, sensorless=True, discrete=True
    )
    return im_control.VectorControlSystem(
        im_control.CurrentVectorController(im_par(), cfg),
        im_control.SpeedController(J=0.015, alpha_s=2 * pi * 4),
    )


def im_fvc() -> im_control.VectorControlSystem:
    cfg = im_control.FluxVectorControllerCfg(
        psi_s_nom=1.04, i_s_max=10.6, sensorless=True
    )
    return im_control.VectorControlSystem(
        im_control.FluxVectorController(im_par(), cfg),
        im_control.SpeedController(J=0.015, alpha_s=2 * pi * 4),
    )


CASES = {
    "ipmsm_fvc_sensorless": (lambda: ipmsm_drive(False), lambda: ipmsm_fvc(True)),
    "ipmsm_fvc_sensored": (
        lambda: ipmsm_drive(False, sensored=True),
        lambda: ipmsm_fvc(False),
    ),
    "ipmsm_fvc_pwm": (lambda: ipmsm_drive(True), lambda: ipmsm_fvc(True)),
    "ipmsm_fvc_pwm_sampling_delay": (
        lambda: ipmsm_drive(True, sampling_delay=20e-6),
        lambda: ipmsm_fvc(True),
    ),
    "ipmsm_cvc_sensorless": (lambda: ipmsm_drive(False), lambda: ipmsm_cvc(True)),
    "ipmsm_cvc_sensored": (
        lambda: ipmsm_drive(False, sensored=True),
        lambda: ipmsm_cvc(False),
    ),
    "ipmsm_cvc_discrete": (lambda: ipmsm_drive(False), ipmsm_cvc_discrete),
    "ipmsm_signal_inj": (lambda: ipmsm_drive(False), ipmsm_signal_inj),
    "ipmsm_signal_inj_n3": (lambda: ipmsm_drive(False), lambda: ipmsm_signal_inj(3)),
    "im_cvc_sensorless": (im_drive, im_cvc),
    "im_cvc_discrete": (im_drive, im_cvc_discrete),
    "im_fvc_sensorless": (im_drive, im_fvc),
}


@pytest.mark.parametrize("case", CASES)
def test_speed_control(case: str) -> None:
    """Speed follows the reference, and the torque balances the load in steady state."""
    make_mdl, make_ctrl = CASES[case]
    mdl, ctrl = make_mdl(), make_ctrl()
    w_M_ref, tau_L = 50.0, 7.0  # About half of the nominal speed and torque

    ctrl.set_speed_ref(lambda t: (t > 0.05) * w_M_ref)
    mdl.mechanics.set_external_load_torque(lambda t: (t > T_LOAD) * tau_L)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=T_STOP)
    assert res.success

    # Averages over the last 50 ms, which remove the ripple caused by PWM
    end = res.mdl.t > T_STOP - 0.05
    w_M = np.mean(res.mdl.machine.w_M[end])
    tau_M = np.mean(res.mdl.machine.tau_M[end])
    ctrl_end = res.ctrl.t > T_STOP - 0.05
    w_M_est = np.mean(res.ctrl.fbk.w_M[ctrl_end])
    tau_M_ref = np.mean(res.ctrl.ref.tau_M[ctrl_end])

    assert w_M == pytest.approx(w_M_ref, rel=0.02)
    assert tau_M == pytest.approx(tau_L, abs=0.05 * 14)
    assert w_M_est == pytest.approx(w_M, rel=0.02)
    # The speed controller would hide errors in the torque control loop, so check the
    # torque reference too
    assert tau_M_ref == pytest.approx(tau_M, abs=0.05 * 14)
    assert_controller_coordinates(res)


def assert_controller_coordinates(res: Any) -> None:
    """The post-processed controller signals are in coordinates at the angle theta_c."""
    i_s_ab = res.mdl.machine.i_s_ab
    i_s_ab_meas = np.interp(res.ctrl.t, res.mdl.t, i_s_ab.real) + 1j * np.interp(
        res.ctrl.t, res.mdl.t, i_s_ab.imag
    )
    i_s_ab_ctrl = np.exp(1j * res.ctrl.fbk.theta_c) * res.ctrl.fbk.i_s
    assert i_s_ab_ctrl == pytest.approx(i_s_ab_meas, abs=1e-3 * np.max(np.abs(i_s_ab)))


def test_models_and_control_systems_can_be_pickled() -> None:
    """Models and control systems can be pickled, e.g., for parallel simulations."""
    for make_mdl, make_ctrl in CASES.values():
        pickle.dumps((make_mdl(), make_ctrl()))


@pytest.mark.filterwarnings("ignore:overflow:RuntimeWarning")
@pytest.mark.parametrize("t_fail", [0.0, 0.02])
def test_numerical_failure_is_flagged(t_fail: float) -> None:
    """A numerical failure stops the simulation and is flagged in the results."""
    mdl = ipmsm_drive(pwm=False, sensored=True)
    ctrl = ipmsm_fvc(sensorless=False)
    ctrl.set_speed_ref(0.0)
    mdl.mechanics.set_external_load_torque(lambda t: (t >= t_fail) * 1e300)
    sim = model.Simulation(mdl, ctrl, show_progress=False)
    with pytest.warns(RuntimeWarning, match="Simulation stopped"):
        res = sim.simulate(t_stop=0.05)

    assert not res.success
    assert np.all(res.mdl.t < t_fail + 0.01)  # Also no samples if failing at once
    assert t_fail == 0 or res.mdl.t[-1] > t_fail - 0.01


def test_observer_based_vhz() -> None:
    """Observer-based V/Hz control of an induction machine reaches the speed."""
    cfg = im_control.ObserverBasedVHzControllerCfg(psi_s_nom=1.04, i_s_max=10.6)
    ctrl = im_control.VHzControlSystem(
        im_control.ObserverBasedVHzController(im_par(), cfg), slew_rate=2 * pi * 120
    )
    mdl = im_drive()
    w_M_ref, tau_L = 50.0, 7.0

    ctrl.set_speed_ref(lambda t: (t > 0.05) * w_M_ref)
    mdl.mechanics.set_external_load_torque(lambda t: (t > T_LOAD) * tau_L)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=T_STOP)

    end = res.mdl.t > T_STOP - 0.05
    # V/Hz control has no speed controller, so the slip is allowed for
    assert np.mean(res.mdl.machine.w_M[end]) == pytest.approx(w_M_ref, rel=0.05)
    assert np.mean(res.mdl.machine.tau_M[end]) == pytest.approx(tau_L, abs=0.05 * 14)
    assert_controller_coordinates(res)


def test_open_loop_vhz() -> None:
    """Open-loop V/Hz control applies the voltage reference ``1j*w_s*psi_s_nom``, and
    the induction machine runs below the speed reference by the slip."""
    vhz_ctrl = im_control.OpenLoopVHzController(
        n_p=2, u_s_ref=lambda w_s: 1j * w_s * 1.04
    )
    ctrl = im_control.VHzControlSystem(vhz_ctrl, slew_rate=2 * pi * 120)
    mdl = im_drive()
    w_M_ref, tau_L = 100.0, 7.0

    ctrl.set_speed_ref(lambda t: (t > 0.05) * w_M_ref)
    mdl.mechanics.set_external_load_torque(lambda t: (t > T_LOAD) * tau_L)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=T_STOP)

    w_s = 2 * res.ctrl.ref.w_M
    np.testing.assert_allclose(res.ctrl.ref.u_s, 1j * w_s * 1.04)
    end = res.mdl.t > T_STOP - 0.05
    w_M = np.mean(res.mdl.machine.w_M[end])
    assert 0.95 * w_M_ref < w_M < w_M_ref
    assert np.mean(res.mdl.machine.tau_M[end]) == pytest.approx(tau_L, abs=0.05 * 14)


def test_open_loop_vhz_resistance_compensation() -> None:
    """A V/Hz curve that includes the resistive voltage drop at no load keeps the stator
    flux linkage at its nominal value at a low speed."""
    par, psi_s_nom = im_par(), 1.04
    L_s = par.L_sgm + par.L_M
    vhz_ctrl = im_control.OpenLoopVHzController(
        n_p=2, u_s_ref=lambda w_s: (par.R_s / L_s + 1j * w_s) * psi_s_nom
    )
    ctrl = im_control.VHzControlSystem(vhz_ctrl, slew_rate=2 * pi * 120)
    mdl = im_drive()

    ctrl.set_speed_ref(lambda t: (t > 0.05) * 10.0)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=T_STOP)

    end = res.mdl.t > T_STOP - 0.05
    psi_s = np.mean(np.abs(res.mdl.machine.psi_s_ab[end]))
    assert psi_s == pytest.approx(psi_s_nom, rel=0.02)


@pytest.mark.parametrize("machine", ["im", "ipmsm"])
def test_core_losses(machine: str) -> None:
    """With core losses, the post-processed stator current satisfies the stator voltage
    equation integrated by the solver."""
    G_c = 1 / 400  # Core-loss conductance (S)
    if machine == "im":
        mdl, ctrl = im_drive(G_c), im_fvc()
    else:
        mdl, ctrl = ipmsm_drive(False, G_c), ipmsm_fvc(True)
    ctrl.set_speed_ref(lambda t: (t > 0.05) * 50.0)
    mdl.mechanics.set_external_load_torque(lambda t: (t > 0.15) * 7.0)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.2)

    # Stator voltage equation in stationary coordinates, integrated with the trapezoidal
    # rule. Without the core-loss current, the error would be about 0.01 Vs.
    ts = res.mdl
    e = ts.machine.u_s_ab - mdl.machine.par.R_s * ts.machine.i_s_ab
    psi_s_ab = ts.machine.psi_s_ab[0] + np.cumsum(
        0.5 * (e[1:] + e[:-1]) * np.diff(ts.t)
    )
    assert ts.machine.psi_s_ab[1:] == pytest.approx(psi_s_ab, abs=1e-3)
    # The DC current is computed from the corrected stator current
    assert ts.converter.i_c_ab == pytest.approx(ts.machine.i_s_ab)


def speed_observer_gain(machine: str, ctrl: str, **kwargs) -> float:
    """
    Speed-estimation gain k_w of the observer created by the configuration.

    The sampling period is short, so the gains equal those of the continuous-time design
    (the poles are matched to the sampling period). The configuration is modified by
    `replace()`, so the defaults must not be resolved at its creation.
    """
    kwargs["T_s"] = 1e-7
    if machine == "sm":
        par = ipmsm_par()
        if ctrl == "fvc":
            cfg = replace(sm_control.FluxVectorControllerCfg(i_s_max=6.5), **kwargs)
            observer = sm_control.FluxVectorController(par, cfg).observer
        else:
            cfg = replace(sm_control.CurrentVectorControllerCfg(i_s_max=6.5), **kwargs)
            observer = sm_control.CurrentVectorController(par, cfg).observer
    elif ctrl == "fvc":
        cfg = im_control.FluxVectorControllerCfg(psi_s_nom=1.04, i_s_max=10.6)
        cfg = replace(cfg, **kwargs)
        observer = im_control.FluxVectorController(im_par(), cfg).observer
    else:
        cfg = im_control.CurrentVectorControllerCfg(psi_s_nom=1.04, i_s_max=10.6)
        cfg = replace(cfg, **kwargs)
        observer = im_control.CurrentVectorController(im_par(), cfg).observer
    return observer.speed_observer.k_w


@pytest.mark.parametrize("sensorless", [True, False])
@pytest.mark.parametrize("machine", ["sm", "im"])
def test_default_speed_observer_gain(machine: str, sensorless: bool) -> None:
    """Default speed-estimation gain is the same in FVC and CVC, with and without J."""
    k_w = [
        speed_observer_gain(machine, ctrl, sensorless=sensorless, J=J)
        for ctrl in ("fvc", "cvc")
        for J in (None, 0.015)
    ]
    assert k_w == pytest.approx([k_w[0]] * len(k_w), rel=1e-3)
    # The documented defaults
    alpha_o = 2 * pi * (400 if not sensorless else 50 if machine == "sm" else 60)
    assert k_w[0] == pytest.approx(alpha_o**2 if machine == "sm" else alpha_o, rel=1e-3)
    # An explicitly given alpha_o is used as such
    alpha_o = 2 * pi * 20
    k_w_explicit = speed_observer_gain(
        machine, "cvc", sensorless=sensorless, alpha_o=alpha_o
    )
    assert k_w_explicit == pytest.approx(
        alpha_o**2 if machine == "sm" else alpha_o, rel=1e-3
    )


def test_pm_flux_adaptation_keeps_parameters() -> None:
    """PM-flux adaptation does not modify the parameter object given by the user."""
    par = ipmsm_par()
    cfg = sm_control.CurrentVectorControllerCfg(i_s_max=6.5, k_f=lambda w_m: 1.0)
    ctrl = sm_control.VectorControlSystem(
        sm_control.CurrentVectorController(par, cfg),
        sm_control.SpeedController(J=0.015, alpha_s=2 * pi * 4),
    )
    # The same parameter object is used in the system model
    mdl = model.Drive(
        model.SynchronousMachine(par),
        model.MechanicalSystem(J=0.015),
        model.VoltageSourceConverter(u_dc=540),
    )
    ctrl.set_speed_ref(lambda t: (t > 0.05) * 50)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.2)

    assert par.psi_f == 0.545
    assert res.ctrl.fbk.psi_f[-1] != 0.545  # The estimate is adapted


@pytest.mark.parametrize("online_ref", [False, True])
def test_syrm_torque_step_at_start(online_ref: bool) -> None:
    """A torque step at start-up magnetizes the SyRM within the current limit."""
    par = sm_control.SynchronousMachinePars(
        n_p=2, R_s=0.54, L_d=41.5e-3, L_q=6.2e-3, psi_f=0
    )
    cfg = sm_control.CurrentVectorControllerCfg(
        i_s_max=30, psi_s_min=0.2, online_ref=online_ref
    )
    ctrl = sm_control.VectorControlSystem(sm_control.CurrentVectorController(par, cfg))
    mdl = model.Drive(
        model.SynchronousMachine(par),
        model.MechanicalSystem(J=0.015),
        model.VoltageSourceConverter(u_dc=540),
    )
    ctrl.set_torque_ref(lambda t: 10.0)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.1)

    assert np.max(np.abs(res.mdl.machine.i_s_ab)) < 30
    assert res.mdl.machine.tau_M[-1] == pytest.approx(10.0, rel=0.05)
    # A SyRM cannot produce torque without flux
    with pytest.raises(ValueError):
        sm_control.CurrentVectorController(par, replace(cfg, psi_s_min=None))


def test_syrm_fvc_magnetizes_with_flux_map_offset() -> None:
    """Sensorless FVC magnetizes a SyRM at start-up, also if the flux map of the
    controller has a small negative d-axis offset at zero current."""
    par = model.SynchronousMachinePars(
        n_p=2, R_s=0.54, L_d=41.5e-3, L_q=6.2e-3, psi_f=0
    )

    def psi_s_dq_fcn(i_s_dq: complex | np.ndarray) -> complex | np.ndarray:
        return par.L_d * np.real(i_s_dq) + 1j * par.L_q * np.imag(i_s_dq) - 5e-4

    est_par = sm_control.SaturatedSynchronousMachinePars(
        n_p=2, R_s=0.54, psi_s_dq_fcn=psi_s_dq_fcn
    )
    assert est_par.psi_f == 0  # The offset is below the PM-flux threshold
    cfg = sm_control.FluxVectorControllerCfg(i_s_max=30, psi_s_min=0.2)
    ctrl = sm_control.VectorControlSystem(sm_control.FluxVectorController(est_par, cfg))
    ctrl.set_torque_ref(lambda t: 0.0)
    mdl = model.Drive(
        model.SynchronousMachine(par),
        model.MechanicalSystem(J=0.015),
        model.VoltageSourceConverter(u_dc=540),
    )
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.05)
    assert abs(res.mdl.machine.psi_s_ab[-1]) == pytest.approx(0.2, rel=0.05)


@pytest.mark.parametrize("two_mass", [False, True])
def test_scalar_mechanics_functions(two_mass: bool) -> None:
    """The load torque and friction functions are called with scalar arguments."""

    def B_L(w: float) -> float:
        return 0.01 * tanh(w)

    def tau_L(t: float) -> float:
        return 7.0 if t > 0.05 else 0.0

    mechanics = (
        model.TwoMassMechanicalSystem(J_M=0.005, J_L=0.01, K_S=700, C_S=0.01, B_L=B_L)
        if two_mass
        else model.MechanicalSystem(J=0.015, B_L=B_L)
    )
    par = ipmsm_par()
    mdl = model.Drive(
        model.SynchronousMachine(par),
        mechanics,
        model.VoltageSourceConverter(u_dc=540),
        sensors=model.DriveSensors(theta_M=model.Sensor()),
    )
    ctrl = ipmsm_cvc(sensorless=False)
    ctrl.set_speed_ref(lambda t: 20.0)
    mdl.mechanics.set_external_load_torque(tau_L)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.1)

    assert res.success
    w_L = (res.mdl.mechanics.w_L if two_mass else res.mdl.mechanics.w_M)[-1]
    assert res.mdl.mechanics.tau_L_tot[-1] == pytest.approx(7.0 + B_L(w_L) * w_L)


def test_rotor_angle_with_long_solver_steps() -> None:
    """The rotor angles are exact also when a solver step spans a large angle."""
    par = ipmsm_par()
    w_M = 300.0  # Electrical angle of 0.9 rad per sampling period
    machine, mechanics = model.SynchronousMachine(par), model.ExternalRotorSpeed(w_M)
    mdl = model.Drive(machine, mechanics, model.VoltageSourceConverter(u_dc=540))
    cfg = sm_control.CurrentVectorControllerCfg(i_s_max=6.5, T_s=1e-3, discrete=True)
    ctrl = sm_control.VectorControlSystem(sm_control.CurrentVectorController(par, cfg))
    ctrl.set_torque_ref(3.0)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.3)

    theta_M = np.unwrap(res.mdl.mechanics.theta_M)
    assert theta_M == pytest.approx(w_M * res.mdl.t, abs=1e-9)
    err = np.angle(np.exp(1j * (res.mdl.machine.theta_m - par.n_p * theta_M)))
    assert err == pytest.approx(0, abs=1e-9)
    # The angle states are kept within [-pi, pi) between the integration intervals
    assert abs(mechanics.state.theta_M) <= pi
    assert abs(machine.state.theta_m) <= pi


@pytest.mark.parametrize("w", [0, 2000, -6000])
def test_discrete_current_control(w: float) -> None:
    """Designed dynamics in the linear range and recovery from voltage limitation."""
    T_s, L, alpha_c = 200e-6, 0.01, 2 * pi * 500
    ctrl = DiscreteComplexController(alpha_c, T_s)  # Controls the flux linkage L*i
    ctrl.w_c = w  # Initial angular speed of the coordinates
    pwm = sm_control.PWM()
    psi_ab, u_ab, theta = 0j, 0j, 0.0

    def run(i_ref: float, n: int, u_dc: float) -> np.ndarray:
        # Exact hold-equivalent plant for R_s = 0 in stationary coordinates
        nonlocal psi_ab, u_ab, theta
        i = np.zeros(n, complex)
        for k in range(n):
            i[k] = np.exp(-1j * theta) * psi_ab / L
            u_ref = ctrl.compute_output(L * i_ref, L * i[k])
            _, u_lim_ab = pwm.compute_output(T_s, np.exp(1j * theta) * u_ref, u_dc, w)
            ctrl.update(T_s, np.exp(-1j * theta) * u_lim_ab, w)
            psi_ab, theta = psi_ab + T_s * u_ab, theta + w * T_s
            u_ab = u_lim_ab  # Computational delay
        return i

    # Step in the linear range, compared with (1 - beta)/(z*(z - beta))
    i = run(1, 50, 1000)
    beta = np.exp(-alpha_c * T_s)
    k = np.arange(50)
    assert i == pytest.approx(np.where(k > 1, 1 - beta ** (k - 1.0), 0), abs=1e-9)
    # Unreachable reference under voltage limitation, then back to zero
    run(50, 1000, 173)
    i = run(0, 500, 173)
    assert abs(ctrl.u_i) < 1e-3
    assert abs(i[-1]) < 1e-3


def test_discrete_current_control_angle_estimate() -> None:
    """The discrete-time design does not disturb the rotor angle estimate."""
    w_M = 300.0
    mdl = model.Drive(
        model.SynchronousMachine(ipmsm_par()),
        model.ExternalRotorSpeed(w_M),
        model.VoltageSourceConverter(u_dc=540),
    )
    par = ipmsm_par()
    cfg = sm_control.CurrentVectorControllerCfg(i_s_max=6.5, discrete=True)
    vector_ctrl = sm_control.CurrentVectorController(par, cfg)
    vector_ctrl.observer.w_M = w_M
    ctrl = sm_control.VectorControlSystem(vector_ctrl)
    ctrl.set_torque_ref(7.0)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.2)

    end = res.ctrl.t > 0.15
    theta_m = np.interp(res.ctrl.t, res.mdl.t, np.unwrap(res.mdl.machine.theta_m))
    err = np.angle(np.exp(1j * (res.ctrl.fbk.theta_m - theta_m)))
    assert np.degrees(np.mean(err[end])) == pytest.approx(0, abs=0.5)


def test_discrete_current_control_dead_time() -> None:
    """The feedforward compensation of the dead time and the threshold voltage causes no
    steady-state error."""
    T_s, t_d, u_th, w_M = 200e-6, 4e-6, 1.5, 75.0
    mdl = model.Drive(
        model.InductionMachine(im_par()),
        model.ExternalRotorSpeed(w_M),
        model.VoltageSourceConverter(540, model.CarrierComparison(t_d=t_d), u_th=u_th),
    )
    cfg = im_control.CurrentVectorControllerCfg(
        psi_s_nom=1.04, i_s_max=10.6, T_s=T_s, discrete=True
    )
    vector_ctrl = im_control.CurrentVectorController(im_par(), cfg)
    vector_ctrl.observer.w_M = w_M
    pwm = im_control.PWM(d_err=InverterNonlinearity(t_d, u_th))
    ctrl = im_control.VectorControlSystem(vector_ctrl, pwm=pwm)
    ctrl.set_torque_ref(0.0)  # Constant magnetizing current
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.2)

    end = res.ctrl.t > 0.15
    err = np.mean(res.ctrl.fbk.i_s[end] - res.ctrl.ref.i_s[end])
    assert abs(err) == pytest.approx(0, abs=0.05)  # Below 1 % of the nominal current
    # The angle of the voltage reference of the discrete-time design is not advanced,
    # also with a PWM given by the user
    u_s_ab_ref = np.exp(1j * res.ctrl.fbk.theta_c[-1]) * res.ctrl.ref.u_s[-1]
    assert ctrl.pwm.limited_voltage == pytest.approx(u_s_ab_ref)


@pytest.mark.parametrize("psi_f", [0.0, 0.05, 0.5])
def test_pm_flux_of_single_precision_map(psi_f: float) -> None:
    """The PM-flux linkage is found also if the map is evaluated in single precision."""

    def i_s_dq_fcn(psi_s_dq: complex | np.ndarray) -> complex:
        psi = np.complex64(psi_s_dq)
        return complex((psi.real - np.float32(psi_f)) / 0.02 + 1j * psi.imag / 0.05)

    par = model.SaturatedSynchronousMachinePars(n_p=2, R_s=0.5, i_s_dq_fcn=i_s_dq_fcn)
    assert par.psi_f == pytest.approx(psi_f, abs=1e-6)
    repr(par)  # Fields set only for a flux map have defaults


@pytest.mark.parametrize("psi_f", [0.0, 0.5])
def test_const_current_locus_default_range(psi_f: float) -> None:
    """The default current-limit locus covers the motoring quadrant of the machine."""
    par = model.SynchronousMachinePars(
        n_p=2, R_s=0.5, L_d=0.04 if psi_f == 0 else 0.02, L_q=0.006, psi_f=psi_f
    )
    locus = ControlLoci(par).compute_const_current_locus(10.0)
    assert np.all(locus.tau_M >= -1e-9)
    assert np.max(locus.tau_M) > 0


@pytest.mark.parametrize("psi_max", [0.8, np.inf], ids=["nan", "no_root"])
def test_pm_flux_without_solution(psi_max: float) -> None:
    """An error is raised if the d-axis current has no zero in the domain of the map."""

    def i_s_dq_fcn(psi_s_dq: complex | np.ndarray) -> complex:
        psi = complex(psi_s_dq)
        i_d = (psi.real - 2e3) / 0.02 if psi.real < psi_max else np.nan
        return complex(i_d, psi.imag / 0.05)

    with pytest.raises(ValueError):
        model.SaturatedSynchronousMachinePars(n_p=2, R_s=0.5, i_s_dq_fcn=i_s_dq_fcn)


def test_flux_map_inversion_outside_domain() -> None:
    """An error is raised if the current solved from the flux map is outside the
    domain of the map."""

    def psi_s_dq_fcn(i_s_dq: complex | np.ndarray) -> complex | np.ndarray:
        return np.where(abs(i_s_dq) <= 1, 0.1 * i_s_dq, np.nan)

    par = model.SaturatedSynchronousMachinePars(
        n_p=2, R_s=0.5, psi_s_dq_fcn=psi_s_dq_fcn
    )
    with pytest.raises(ValueError, match="not invertible"):
        par.iterate_i_s_dq(0.2 + 0j)


@pytest.mark.parametrize(
    "d_range",
    [
        np.linspace(-10, 10, 21),
        np.array([-10, -4, -1, 0, 2, 10]),
        np.linspace(10, -10, 21),
    ],
    ids=["uniform", "nonuniform", "descending"],
)
def test_flux_map_lookup(d_range: np.ndarray) -> None:
    """Scalar and 2-D lookups equal the 1-D lookups, also outside the grid."""
    d, q = np.meshgrid(np.linspace(-12, 12, 25), np.linspace(-6, 16, 23), indexing="ij")
    i_s_dq = d + 1j * q
    flux_map = MagneticModel(i_s_dq, 0.05 * i_s_dq / (1 + 0.01 * abs(i_s_dq) ** 2))
    flux_map = flux_map.create_interpolated_model(d_range, np.linspace(-5, 15, 11))
    rng = np.random.default_rng(0)
    i_s_dq = rng.uniform(-15, 15, 50) + 1j * rng.uniform(-10, 20, 50)
    psi_s_dq = np.asarray(flux_map(i_s_dq))
    assert [flux_map(i) for i in i_s_dq] == pytest.approx(psi_s_dq)
    assert flux_map(i_s_dq.reshape(5, 10)) == pytest.approx(psi_s_dq.reshape(5, 10))


@pytest.mark.parametrize("w_M", [-500.0, 500.0])
def test_sm_flux_observer_update(w_M: float) -> None:
    """The flux update integrates the ongoing-period voltage in stator coordinates."""
    par = sm_control.SynchronousMachinePars(n_p=2, R_s=0, L_d=0.03, L_q=0.01, psi_f=0)
    observer = sm_control.FluxObserver(par, 0, lambda w_m: 0, lambda w_m: 0)
    T_s, u_s_ab = 125e-6, 100 * np.exp(1j)
    psi_s_ab = 0j
    for _ in range(10):
        out = observer.compute_output(u_s_ab, 0j, w_M)
        assert np.exp(1j * out.theta_c) * out.psi_s == pytest.approx(psi_s_ab)
        observer.update(T_s, out)
        psi_s_ab += T_s * u_s_ab


def test_sm_flux_observer_q_axis_factor() -> None:
    """The factor c_q compensates for an overestimated q-axis inductance in the position
    error signal, which otherwise drives the angle estimate behind the rotor. Without
    the voltage, the error signals are zero."""
    c_q, i_s = 0.9, 2 + 5j
    par = sm_control.SynchronousMachinePars(n_p=2, R_s=0, L_d=0.03, L_q=0.05, psi_f=0.5)
    est_par = sm_control.SynchronousMachinePars(
        n_p=2, R_s=0, L_d=0.03, L_q=0.05 / c_q, psi_f=0.5
    )
    out = []
    for factor in (1.0, c_q):
        observer = sm_control.FluxObserver(
            est_par, 0, lambda w_m: 0, lambda w_m: 0, factor
        )
        observer.psi_s = complex(par.psi_s_dq(i_s))  # Flux linkage of the machine
        out.append(observer.compute_output(0j, i_s, 0.0))
    assert out[0].eps < 0
    assert out[1].eps == pytest.approx(0, abs=1e-12)
    assert (out[1].e_o, out[1].eps_f) == (out[0].e_o, out[0].eps_f)
    out_unknown = observer.compute_output(None, i_s, 0.0)
    assert (out_unknown.eps, out_unknown.eps_f) == (0, 0)


def test_im_flux_observer_at_low_sampling_rate() -> None:
    """The flux estimate is accurate even if w_s*T_s = 0.3 (50 Hz at 1 kHz)."""
    w_M = 150.0
    par = im_par()
    mdl = model.Drive(
        model.InductionMachine(par),
        model.ExternalRotorSpeed(lambda t: w_M),
        model.VoltageSourceConverter(u_dc=540),
    )
    cfg = im_control.FluxVectorControllerCfg(psi_s_nom=1.04, i_s_max=10.6, T_s=1e-3)
    vector_ctrl = im_control.FluxVectorController(im_par(), cfg)
    vector_ctrl.observer.w_M = w_M
    ctrl = im_control.VectorControlSystem(vector_ctrl)
    ctrl.set_torque_ref(lambda t: 7.0)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.5)

    end = res.ctrl.t > 0.4
    psi_s = np.interp(res.ctrl.t, res.mdl.t, np.abs(res.mdl.machine.psi_s_ab))
    assert abs(res.ctrl.fbk.psi_s[end]) == pytest.approx(psi_s[end], rel=5e-3)


@pytest.mark.parametrize("w_M_ref", [100.0, 300.0], ids=["nominal", "weakened"])
@pytest.mark.parametrize("controller", ["fvc", "cvc", "cvc_discrete"])
def test_im_vector_control_with_saturation(controller: str, w_M_ref: float) -> None:
    """With the main-flux saturation in the control parameters, sensorless vector
    control estimates the speed of the saturated machine without a steady-state error,
    both at the nominal flux and in field weakening."""
    par = im_sat_par()
    mdl = model.Drive(
        model.InductionMachine(par),
        model.MechanicalSystem(J=0.015),
        model.VoltageSourceConverter(u_dc=540),
    )
    vector_ctrl: im_control.FluxVectorController | im_control.CurrentVectorController
    if controller == "fvc":
        cfg = im_control.FluxVectorControllerCfg(
            psi_s_nom=0.99, i_s_max=10.6, J=0.015, alpha_i=0
        )
        vector_ctrl = im_control.FluxVectorController(par, cfg)
    else:
        cfg = im_control.CurrentVectorControllerCfg(
            psi_s_nom=0.99, i_s_max=10.6, J=0.015, discrete=controller == "cvc_discrete"
        )
        vector_ctrl = im_control.CurrentVectorController(par, cfg)
    ctrl = im_control.VectorControlSystem(
        vector_ctrl, im_control.SpeedController(J=0.015, alpha_s=2 * pi * 4)
    )
    ctrl.set_speed_ref(lambda t: (t > 0.05) * w_M_ref)
    mdl.mechanics.set_external_load_torque(lambda t: (t > T_LOAD) * 3.5)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=T_STOP)

    end = res.mdl.t > T_STOP - 0.05
    w_M = np.mean(res.mdl.machine.w_M[end])
    w_M_est = np.mean(res.ctrl.fbk.w_M[res.ctrl.t > T_STOP - 0.05])
    assert w_M == pytest.approx(w_M_ref, rel=0.01)
    assert w_M_est == pytest.approx(w_M, abs=0.1)


@pytest.mark.parametrize("controller", ["fvc", "cvc"])
def test_im_vector_control_with_mutual_saturation(controller: str) -> None:
    """With the mutual saturation model of [Tuo2010] in the control parameters,
    sensorless vector control estimates the speed of the machine accurately under
    load."""
    par = im_mutual_par()
    mdl = model.Drive(
        model.InductionMachine(par),
        model.MechanicalSystem(J=0.015),
        model.VoltageSourceConverter(u_dc=540),
    )
    vector_ctrl: im_control.FluxVectorController | im_control.CurrentVectorController
    if controller == "fvc":
        cfg = im_control.FluxVectorControllerCfg(
            psi_s_nom=0.99, i_s_max=10.6, J=0.015, alpha_i=0
        )
        vector_ctrl = im_control.FluxVectorController(par, cfg)
    else:
        cfg = im_control.CurrentVectorControllerCfg(
            psi_s_nom=0.99, i_s_max=10.6, J=0.015
        )
        vector_ctrl = im_control.CurrentVectorController(par, cfg)
    ctrl = im_control.VectorControlSystem(
        vector_ctrl, im_control.SpeedController(J=0.015, alpha_s=2 * pi * 4)
    )
    ctrl.set_speed_ref(lambda t: (t > 0.05) * 100.0)
    mdl.mechanics.set_external_load_torque(lambda t: (t > T_LOAD) * 7.0)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=T_STOP)

    end = res.mdl.t > T_STOP - 0.05
    w_M = np.mean(res.mdl.machine.w_M[end])
    w_M_est = np.mean(res.ctrl.fbk.w_M[res.ctrl.t > T_STOP - 0.05])
    assert w_M == pytest.approx(100.0, rel=0.01)
    assert w_M_est == pytest.approx(w_M, abs=0.02)


def test_im_current_model_with_deep_bars() -> None:
    """The current model of the observer includes the cage. Driven by the measured
    speed, it follows the rotor flux of the 5.6-kW deep-bar machine of [Mol2021] through
    torque steps."""
    par = im_deep_bar_par()
    mdl = model.Drive(
        model.InductionMachine(par),
        model.ExternalRotorSpeed(lambda t: 100.0),
        model.VoltageSourceConverter(u_dc=650),
        sensors=model.DriveSensors(w_M=model.Sensor()),
    )
    cfg = im_control.CurrentVectorControllerCfg(
        psi_s_nom=1.0, i_s_max=20, sensorless=False, k_o=lambda w_m, alpha: 1
    )
    ctrl = im_control.VectorControlSystem(im_control.CurrentVectorController(par, cfg))
    ctrl.set_torque_ref(lambda t: (t > 0.3) * 20.0 * np.sign(np.sin(2 * pi * 10 * t)))
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.6)

    t, ts = res.ctrl.t, res.mdl.machine
    psi_r_ab = ts.exp_j_theta_m * ts.psi_r_dq
    psi_r = np.interp(t, res.mdl.t, psi_r_ab.real) + 1j * np.interp(
        t, res.mdl.t, psi_r_ab.imag
    )
    psi_r_est = np.exp(1j * res.ctrl.fbk.theta_c) * res.ctrl.fbk.psi_r
    steps = t > 0.3
    assert np.ptp(res.ctrl.fbk.tau_M[steps]) > 35
    assert np.abs(psi_r_est - psi_r)[steps] == pytest.approx(0, abs=5e-3)


def test_im_cvc_magnetizes_with_overestimated_leakage() -> None:
    """Sensorless current-vector control builds up the flux from zero, also if the
    leakage inductance is overestimated."""
    par = im_par()
    mdl = im_drive()
    cfg = im_control.CurrentVectorControllerCfg(psi_s_nom=1.04, i_s_max=10.6)
    vector_ctrl = im_control.CurrentVectorController(
        replace(par, L_sgm=1.2 * par.L_sgm), cfg
    )
    ctrl = im_control.VectorControlSystem(
        vector_ctrl, im_control.SpeedController(J=0.015, alpha_s=2 * pi * 4)
    )
    ctrl.set_speed_ref(lambda t: 0.0)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.15)

    assert abs(res.mdl.machine.psi_r_dq[-1]) > 0.7


def test_im_cvc_magnetizes_with_deep_bars() -> None:
    """Sensorless current-vector control builds up the flux of the 5.6-kW deep-bar
    machine of [Mol2021] from zero. At the start, the stator flux is below the flux of
    the leakage inductance of the operating point, which includes the cage."""
    par = im_deep_bar_par()
    mdl = model.Drive(
        model.InductionMachine(par),
        model.MechanicalSystem(J=0.1),
        model.VoltageSourceConverter(u_dc=650),
    )
    cfg = im_control.CurrentVectorControllerCfg(psi_s_nom=1.0, i_s_max=20)
    ctrl = im_control.VectorControlSystem(
        im_control.CurrentVectorController(par, cfg),
        im_control.SpeedController(J=0.1, alpha_s=2 * pi * 4),
    )
    ctrl.set_speed_ref(lambda t: 0.0)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.2)

    assert abs(res.mdl.machine.psi_r_dq[-1]) > 0.5


def test_im_slip_frequency_with_deep_bars() -> None:
    """The observer computes the slip angular frequency from the DC resistance of the
    cage, so the high-frequency resistance of the ladder of rectangular bars does not
    amplify the noise of the measured current in the stator angular frequency. The
    parameters are those of the 5.6-kW machine of [Mol2020] (Table I), with the
    unsaturated stator inductance and the fully saturated inductance of the slot
    bridges."""
    cage = model.CageImpedance.from_rectangular_bars(R_0=0.16, L_0=6e-3, N=6)
    par = model.InductionMachinePars(n_p=2, R_s=1.0, R_r=cage, L_ell=15e-3, L_s=0.18)
    sensors = model.DriveSensors(
        i_c=model.Sensor(std=0.05, rng=np.random.default_rng(0)), w_M=model.Sensor()
    )
    mdl = model.Drive(
        model.InductionMachine(par),
        model.MechanicalSystem(J=0.1),
        model.VoltageSourceConverter(u_dc=650),
        sensors=sensors,
    )
    cfg = im_control.CurrentVectorControllerCfg(
        psi_s_nom=1.0, i_s_max=20, sensorless=False
    )
    ctrl = im_control.VectorControlSystem(
        im_control.CurrentVectorController(par, cfg),
        im_control.SpeedController(J=0.1, alpha_s=2 * pi * 4),
    )
    ctrl.set_speed_ref(lambda t: 0.0)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.2)

    assert np.std(res.ctrl.fbk.w_s[res.ctrl.t > 0.05]) < 0.5


def test_im_flux_observer_unknown_voltage_with_deep_bars() -> None:
    """With an unknown voltage, the observer gives the stator voltage of its current
    model at a constant stator current, including the transients of the cage branches.
    The parameters are those of the 5.6-kW machine of [Mol2020] (Table I), with the
    unsaturated stator inductance and the fully saturated inductance of the slot
    bridges."""
    cage = model.CageImpedance.from_rectangular_bars(R_0=0.16, L_0=6e-3, N=6)
    par = model.InductionMachinePars(n_p=2, R_s=1.0, R_r=cage, L_ell=15e-3, L_s=0.18)
    observer = im_control.FluxObserver(par, lambda w_m, alpha: 0)
    out = observer.compute_output(None, 1.0, 0.0)
    T_s = 1e-9
    observer.update(T_s, out)
    psi_s = par.hybrid_map(out.i_s, observer._psi_r_pred)[0]
    u_s = par.R_s * out.i_s + (psi_s - out.psi_s) / T_s
    assert out.u_s_zoh == pytest.approx(u_s, rel=1e-3)


def test_im_flux_observer_current_model() -> None:
    """The gain k_o = 1 with h = 1 gives the current model, also if T_s varies."""
    par = im_control.InductionMachineInvGammaPars(
        n_p=2, R_s=0, R_R=2.1, L_sgm=0.021, L_M=0.224
    )
    observer = im_control.FluxObserver(par, lambda w_m, alpha: 1)
    T_s, i_s = [1e-3, 2e-3, 0.5e-3, 1e-3] * 5, 5.0
    psi_r = []
    for T in T_s:
        # At zero speed and with zero voltage, the voltage model keeps the flux constant
        out = observer.compute_output(0j, i_s, 0, 0, 1)
        psi_r.append(out.psi_r)
        observer.update(T, out)
    for k in range(len(T_s) - 1):
        cm = psi_r[k] + T_s[k] * (par.R_R * i_s - par.alpha * psi_r[k])
        assert psi_r[k + 1] == pytest.approx(cm)


@pytest.mark.parametrize("magnetics", ["gamma", "inv_gamma", "saturated", "mutual"])
def test_im_fvc_at_zero_rotor_flux(magnetics: str) -> None:
    """In sensorless operation at standstill, the rotor flux estimate is zero at the
    first sample with a stator current, in both representations of the same machine and
    with saturation. There, the slip angular frequency estimate is zero, and the flux
    and torque controller controls the flux magnitude only, i.e., its voltage reference
    does not depend on the torque reference."""
    k = 0.245 / (0.245 + 0.023)  # Magnetic coupling factor of the Γ model
    par = {
        "gamma": model.InductionMachinePars(
            n_p=2, R_s=3.7, R_r=2.5, L_ell=0.023, L_s=0.245
        ),
        "inv_gamma": model.InductionMachineInvGammaPars(
            n_p=2, R_s=3.7, R_R=k**2 * 2.5, L_sgm=k * 0.023, L_M=k * 0.245
        ),
        "saturated": im_sat_par(),
        "mutual": im_mutual_par(),
    }[magnetics]
    cfg = im_control.FluxVectorControllerCfg(psi_s_nom=1.04, i_s_max=10.6)
    vector_ctrl = im_control.FluxVectorController(par, cfg)
    observer = vector_ctrl.observer.flux_observer
    for u_s, i_s in [(0j, 0j), (100 + 300j, 0j), (100 + 300j, 3j)]:
        fbk = observer.compute_output(u_s, i_s, 0)
        observer.update(125e-6, fbk)
    lin = par.linearize_hybrid_map(fbk.i_s, fbk.psi_r)
    u_s_ref = [
        vector_ctrl.flux_torque_ctrl.compute_output(1.04, tau_M_ref, fbk, lin)
        for tau_M_ref in (0.0, 14.6)
    ]

    assert fbk.psi_r == 0
    assert fbk.w_r == 0
    assert u_s_ref[0] == u_s_ref[1]


def test_im_flux_observer_after_unknown_voltage() -> None:
    """The flux estimate follows the current model while the voltage is unknown and at
    the first sampling instant after that, so the estimation error is zero also in a
    rotating machine."""
    observer = im_control.FluxObserver(im_par(), lambda w_m, alpha: 1)
    observer.psi_s = 1.0
    for u_s_ab in [None, None, None, 0j]:
        out = observer.compute_output(u_s_ab, 0j, 300.0)
        assert out.e_o == 0
        observer.update(125e-6, out)


def test_im_stator_resistance_adaptation_is_stabilizing() -> None:
    """With the default sensorless gain, the adaptation rate makes the linearized
    estimation-error dynamics (43) of [Hin2010] stable in the motoring, plugging, and
    regenerating modes. The flux-producing current is 1 A, so the adaptation gain of
    [Hin2010] equals the rate."""
    adaptation = im_control.StatorResistanceAdaptation()
    alpha, n_rates = 9.4, 0
    for w_m in np.linspace(-75, 75, 16):
        for w_r in np.linspace(-20, 20, 8):
            w_s = w_m + w_r
            G = 2 * (0.5 * alpha + 0.2 * abs(w_m)) / (alpha - 1j * w_m)
            k_R = adaptation._rate(alpha, w_m, w_s, G)
            if k_R == 0:
                continue
            assert k_R * w_s * w_r < 0
            g1, g2, i_sq = G.real, G.imag, w_r / alpha
            A = np.array(
                [
                    [-g1 * alpha, -g1 * w_m + w_s, g1 - 1],
                    [-g2 * alpha - w_s, -g2 * w_m, g2 - i_sq],
                    [-k_R * alpha, -k_R * w_m, k_R],
                ]
            )
            assert np.max(np.real(np.linalg.eigvals(A))) < 0
            n_rates += 1
    assert n_rates > 50


@pytest.mark.parametrize("controller", ["fvc", "cvc"])
def test_im_stator_resistance_adaptation(controller: str) -> None:
    """In sensorless control at a low speed under the rated load, the stator resistance
    estimate converges from 0.9*R_s to R_s, and the torque estimate follows its
    reference, also without the integral action of the flux-vector control."""
    par = im_par()
    mdl = im_drive()
    est_par = replace(par, R_s=0.9 * par.R_s)
    adaptation = im_control.StatorResistanceAdaptation(k_R=1.0)
    vector_ctrl: im_control.FluxVectorController | im_control.CurrentVectorController
    if controller == "fvc":
        cfg = im_control.FluxVectorControllerCfg(
            psi_s_nom=1.04, i_s_max=10.6, alpha_i=0, R_s_adaptation=adaptation
        )
        vector_ctrl = im_control.FluxVectorController(est_par, cfg)
    else:
        cfg = im_control.CurrentVectorControllerCfg(
            psi_s_nom=1.04, i_s_max=10.6, R_s_adaptation=adaptation
        )
        vector_ctrl = im_control.CurrentVectorController(est_par, cfg)
    ctrl = im_control.VectorControlSystem(
        vector_ctrl, im_control.SpeedController(J=0.015, alpha_s=2 * pi * 4)
    )
    ctrl.set_speed_ref(lambda t: (t > 0.05) * 10.0)
    mdl.mechanics.set_external_load_torque(lambda t: (t > 0.2) * 14.6)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.8)

    end = res.ctrl.t > 0.7
    tau_M_err = np.mean(res.ctrl.ref.tau_M[end] - res.ctrl.fbk.tau_M[end])
    assert res.ctrl.fbk.R_s[-1] == pytest.approx(par.R_s, rel=0.01)
    assert abs(tau_M_err) < 0.1


def test_im_noisy_start_with_resistance_adaptation() -> None:
    """In a sensorless start of the 5.6-kW deep-bar machine of [Mol2021] with
    current-measurement noise, the stator resistance estimate does not follow the noise
    while the rotor flux builds up."""
    par = im_deep_bar_par()
    mdl = model.Drive(
        model.InductionMachine(par),
        model.MechanicalSystem(J=0.1),
        model.VoltageSourceConverter(u_dc=650),
        sensors=model.DriveSensors(
            i_c=model.Sensor(std=0.13, rng=np.random.default_rng(0))
        ),
    )
    cfg = im_control.CurrentVectorControllerCfg(
        psi_s_nom=1.0,
        i_s_max=20,
        R_s_adaptation=im_control.StatorResistanceAdaptation(),
    )
    est_par = replace(par, R_s=0.9 * par.R_s)
    ctrl = im_control.VectorControlSystem(
        im_control.CurrentVectorController(est_par, cfg),
        im_control.SpeedController(J=0.1, alpha_s=2 * pi * 4),
    )
    ctrl.set_speed_ref(0.0)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.3)

    assert np.max(np.abs(res.ctrl.fbk.R_s / par.R_s - 0.9)) < 0.02
    assert abs(res.mdl.machine.psi_r_dq[-1]) > 0.5


@pytest.mark.parametrize("magnetics", ["inv_gamma", "gamma", "mutual"])
def test_im_reference_generators_at_operating_point(magnetics: str) -> None:
    """At an operating point on the current limit, the limited torque reference of the
    flux-vector control equals the torque. Given the torque of the operating point and
    its flux-producing current, the current reference of the current-vector control
    equals the current. Both hold also with magnetic saturation."""
    par = {"inv_gamma": im_par(), "gamma": im_sat_par(), "mutual": im_mutual_par()}[
        magnetics
    ]
    i_s, psi_r = 4 + 9j, 0.9 + 0j
    psi_s = par.hybrid_map(i_s, psi_r)[0]
    tau_M = 1.5 * par.n_p * (i_s * psi_s.conjugate()).imag
    inv = op_par(par, i_s, psi_r)
    fbk = im_control.ObserverOutputs(i_s=i_s, psi_s=psi_s, psi_r=psi_r, u_dc=540)

    ref_gen = im_control.ReferenceGenerator(abs(psi_s), abs(i_s), inf, 0.9, 0.9)
    psi_s_ref, tau_M_ref = ref_gen.compute_output(2 * tau_M, fbk, inv)
    assert psi_s_ref == pytest.approx(abs(psi_s))
    assert tau_M_ref == pytest.approx(tau_M, rel=1e-12)

    cur_gen = im_control.CurrentReferenceGenerator(
        par, 0.9, 20, 2 * pi * 50, 0.95, None
    )
    psi_R = psi_s - inv.L_sgm * i_s  # Rotor flux of the inverse-Γ model
    cur_gen.i_sd_ref = (i_s * psi_R.conjugate()).real / abs(psi_R)
    i_s_ref, tau_M_ref = cur_gen.compute_output(tau_M, fbk, inv)
    assert i_s_ref == pytest.approx(i_s, rel=1e-12)
    assert tau_M_ref == pytest.approx(tau_M, rel=1e-12)


@pytest.mark.parametrize("J", [None, 0.015])
@pytest.mark.parametrize("machine", ["sm", "im"])
def test_speed_observer_poles(machine: str, J: float | None) -> None:
    """The poles of the sensored estimation-error dynamics are at exp(-alpha_o*T_s)."""
    T_s, alpha_o = 1e-3, 2 * pi * 400
    if machine == "im":
        observer = im_control.SpeedFluxObserver(
            im_par(), alpha_o, T_s, lambda w_m, alpha: 1, J
        )
        k_w, k_tau = observer.speed_observer.k_w, observer.speed_observer.k_tau
        # States: speed and load-torque estimation errors
        A = np.array([[-k_w, -1 / (J or 1)], [k_tau, 0]])
    else:
        par = ipmsm_par()
        observer = sm_control.SpeedFluxObserver(
            par, alpha_o, T_s, lambda w_m: 0, lambda w_m: 0, J
        )
        k_theta = observer.flux_observer.k_theta
        k_w, k_tau = observer.speed_observer.k_w, observer.speed_observer.k_tau
        # States: angle, speed, and load-torque estimation errors
        A = np.array([[-k_theta, 1, 0], [-k_w, 0, -1 / (J or 1)], [k_tau, 0, 0]])
    if J is None:  # No load-torque estimation
        A = A[:-1, :-1]
    # The states are updated using the forward Euler method
    z = np.linalg.eigvals(np.eye(len(A)) + T_s * A)
    assert z == pytest.approx(np.full(len(A), np.exp(-alpha_o * T_s)), abs=1e-4)


@pytest.mark.parametrize("machine", ["sm", "im"])
def test_sensored_speed_control_at_low_sampling_rate(machine: str) -> None:
    """The default sensored speed estimation is stable at T_s = 1 ms."""
    if machine == "im":
        cfg = im_control.FluxVectorControllerCfg(
            psi_s_nom=1.04, i_s_max=10.6, sensorless=False, T_s=1e-3
        )
        vector_ctrl = im_control.FluxVectorController(im_par(), cfg)
        mdl = im_drive(sensored=True)
    else:
        par = ipmsm_par()
        cfg = sm_control.FluxVectorControllerCfg(
            i_s_max=6.5, sensorless=False, T_s=1e-3
        )
        vector_ctrl = sm_control.FluxVectorController(par, cfg)
        mdl = ipmsm_drive(False, sensored=True)
    ctrl = im_control.VectorControlSystem(
        vector_ctrl, im_control.SpeedController(J=0.015, alpha_s=2 * pi * 4)
    )
    ctrl.set_speed_ref(lambda t: 50.0 * (t > 0.05))
    mdl.mechanics.set_external_load_torque(lambda t: 7.0 * (t > 0.3))
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.6)

    end = res.ctrl.t > 0.55
    w_M = np.interp(res.ctrl.t, res.mdl.t, res.mdl.machine.w_M)
    assert np.mean(w_M[end]) == pytest.approx(50.0, abs=0.5)
    assert res.ctrl.fbk.w_M[end] == pytest.approx(w_M[end], abs=0.5)


def test_flux_torque_controller_without_torque_control() -> None:
    """Without torque controllability, the torque reference is ignored."""
    # PM machine at a high flux and a small load angle (c_tau < 0): the flux is reduced
    par = ipmsm_par()
    ctrl = _sm_flux_vector.FluxTorqueController(par, alpha_psi=100.0, alpha_tau=10.0)
    psi_s = 2.5 + 0j
    fbk = sm_control.ObserverOutputs(psi_s=psi_s, i_s=(psi_s - par.psi_f) / par.L_d)
    u_s = [
        ctrl.compute_output(psi_s_ref, tau_M_ref, fbk)
        for psi_s_ref in (1.0, 3.0)
        for tau_M_ref in (0.0, 10.0)
    ]
    assert u_s == pytest.approx([par.R_s * fbk.i_s - 100 * abs(psi_s)] * 4)


def test_reference_of_other_mode_is_rejected() -> None:
    """The control mode is given by the speed controller, not by the references."""
    with pytest.raises(ValueError):  # The speed controller gives the torque reference
        ipmsm_fvc(sensorless=True).set_torque_ref(1.0)
    par = ipmsm_par()
    cfg = sm_control.FluxVectorControllerCfg(i_s_max=6.5)
    ctrl = sm_control.VectorControlSystem(sm_control.FluxVectorController(par, cfg))
    with pytest.raises(ValueError):  # Speed control requires the speed controller
        ctrl.set_speed_ref(1.0)
    # Missing references are reported in both modes
    for system in (ctrl, ipmsm_fvc(sensorless=True)):
        sim = model.Simulation(ipmsm_drive(pwm=False), system, show_progress=False)
        with pytest.raises(ValueError, match="reference must be set"):
            sim.simulate(t_stop=0.001)


def test_online_reference_after_deep_field_weakening() -> None:
    """After deep field weakening, the online torque limit follows the lookup table."""
    args = (ipmsm_par(), 6.5, None, inf, 0.9, 0.85, 2 * pi * 100)
    ref_gen = sm_control.ReferenceGeneratorOnline(*args)
    T_s, u_dc = 250e-6, 540.0
    # The voltage limit leaves no torque at the current limit
    for _ in range(100):
        ref_gen.compute_flux_and_torque_refs(14.0, 2000.0, u_dc)
        ref_gen.update(T_s)
    assert ref_gen.tau_M_ref == pytest.approx(0, abs=1e-6)
    tau_M = []
    for _ in range(400):
        tau_M.append(ref_gen.compute_flux_and_torque_refs(14.0, 890.0, u_dc)[1])
        ref_gen.update(T_s)
    lut = sm_control.ReferenceGenerator(*args)
    tau_M_lut = lut.compute_flux_and_torque_refs(14.0, 890.0, u_dc)[1]
    assert max(tau_M) < 2 * tau_M_lut
    assert tau_M[-1] == pytest.approx(tau_M_lut, rel=0.1)


def test_zero_field_weakening_gain() -> None:
    """The field-weakening gain zero is used as such."""
    ref_gen = im_control.CurrentReferenceGenerator(im_par(), 1.04, 10.6, 314, 0.95, 0)
    assert ref_gen.k_fw == 0


@pytest.mark.parametrize(
    ("machine", "controller", "cfg"),
    [
        (
            "sm",
            sm_control.FluxVectorController,
            sm_control.FluxVectorControllerCfg(i_s_max=6.5),
        ),
        (
            "sm",
            sm_control.CurrentVectorController,
            sm_control.CurrentVectorControllerCfg(i_s_max=6.5),
        ),
        (
            "sm",
            sm_control.ObserverBasedVHzController,
            sm_control.ObserverBasedVHzControllerCfg(i_s_max=6.5),
        ),
        (
            # Stored by the constructor of CurrentVectorController
            "sm",
            sm_control.SignalInjectionController,
            sm_control.CurrentVectorControllerCfg(i_s_max=6.5),
        ),
        (
            "im",
            im_control.FluxVectorController,
            im_control.FluxVectorControllerCfg(psi_s_nom=1.04, i_s_max=10.6),
        ),
        (
            "im",
            im_control.CurrentVectorController,
            im_control.CurrentVectorControllerCfg(psi_s_nom=1.04, i_s_max=10.6),
        ),
        (
            "im",
            im_control.ObserverBasedVHzController,
            im_control.ObserverBasedVHzControllerCfg(psi_s_nom=1.04, i_s_max=10.6),
        ),
    ],
    ids=["sm_fvc", "sm_cvc", "sm_vhz", "sm_signal_inj", "im_fvc", "im_cvc", "im_vhz"],
)
def test_controller_stores_cfg(machine: str, controller: Any, cfg: Any) -> None:
    """The controller stores its configuration (e.g., for exporting the controller)."""
    par: Any = im_par()
    if machine == "sm":
        par = ipmsm_par()
    assert controller(par, cfg).cfg is cfg


def test_speed_controller_stores_arguments() -> None:
    """The speed controller stores its arguments (e.g., for exporting the controller):
    the inertia and the bandwidth, and the resolved integral action bandwidth and the
    torque limit of the PI controller."""
    ctrl = sm_control.SpeedController(J=0.015, alpha_s=25.0)
    assert (ctrl.J, ctrl.alpha_s, ctrl.alpha_i, ctrl.u_max) == (0.015, 25.0, 25.0, inf)
    ctrl = sm_control.SpeedController(J=0.015, alpha_s=25.0, alpha_i=5.0, tau_M_max=14)
    assert (ctrl.J, ctrl.alpha_s, ctrl.alpha_i, ctrl.u_max) == (0.015, 25.0, 5.0, 14)
