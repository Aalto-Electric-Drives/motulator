"""
Closed-loop tests for machine drives.

The tests check physical properties of the closed-loop response (speed tracking, torque
balance, and speed estimation) with loose tolerances. They catch broken interfaces and
sign errors but tolerate retuning of the controllers.

[Hin2010] Hinkkanen, Harnefors, Luomi, "Reduced-order flux observers with
stator-resistance adaptation for speed-sensorless induction motor drives," IEEE Trans.
Power Electron., 2010, https://doi.org/10.1109/TPEL.2009.2039650

"""

import pickle
from dataclasses import replace
from math import inf, pi, sqrt, tanh
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest
from helpers import (
    OwnControlLaw,
    OwnObserver,
    OwnReferenceGenerator,
    assert_arguments_stored,
    im_deep_bar_par,
    im_drive,
    im_mutual_gamma_par,
    im_mutual_par,
    im_par,
    im_rect_bar_par,
    im_sat_par,
    ipmsm_cvc,
    ipmsm_par,
    op_par,
    position_sensor,
    sm_drive,
    speed_control,
    syrm_par,
)

import motulator.drive.control.im as im_control
import motulator.drive.control.sm as sm_control
from motulator.common.control import DiscreteComplexController, InverterNonlinearity
from motulator.drive import model
from motulator.drive.commissioning import (
    CurrentStep,
    PulseTest,
    PulseTestController,
    SingleAxisTestController,
)
from motulator.drive.control._im_observers import sensorless_k_o
from motulator.drive.utils import ControlLoci, MachineCharacteristics, MagneticModel

T_STOP = 0.6
T_LOAD = 0.3
TAU_TOL = 0.05 * 14  # About 5 % of the rated torques of the 2.2-kW machines (Nm)


def ipmsm_fvc(sensorless: bool) -> sm_control.VectorControlSystem:
    par = ipmsm_par()
    reference_gen = sm_control.ReferenceGenerator(par, i_s_max=6.5)
    observer = sm_control.SpeedFluxObserver(par, sensorless=sensorless)
    return speed_control(
        sm_control.FluxVectorController(par, reference_gen, observer=observer)
    )


def ipmsm_signal_inj(ctrl_type: str, N_inj: int = 1) -> sm_control.VectorControlSystem:
    par = ipmsm_par()
    T_s = 125e-6 / N_inj  # The injection frequency is 4 kHz
    reference_gen = sm_control.ReferenceGenerator(par, i_s_max=6.5)
    observer = sm_control.SignalInjectionObserver(
        par, N_inj=N_inj, alpha_o=2 * pi * 40, T_s=T_s
    )
    if ctrl_type == "fvc":
        return speed_control(
            sm_control.FluxVectorController(
                par, reference_gen, observer=observer, T_s=T_s
            )
        )
    current_ctrl = (
        sm_control.DiscreteCurrentController(par, T_s=T_s)
        if ctrl_type == "cvc_discrete"
        else None
    )
    return speed_control(
        sm_control.CurrentVectorController(
            par, reference_gen, current_ctrl=current_ctrl, observer=observer, T_s=T_s
        )
    )


def im_cvc(discrete: bool = False) -> im_control.VectorControlSystem:
    par = im_par()
    reference_gen = im_control.CurrentReferenceGenerator(par, 1.04, i_s_max=10.6)
    current_ctrl = im_control.DiscreteCurrentController(par) if discrete else None
    return speed_control(
        im_control.CurrentVectorController(
            par, reference_gen, current_ctrl=current_ctrl
        )
    )


def im_fvc() -> im_control.VectorControlSystem:
    par = im_par()
    reference_gen = im_control.FluxReferenceGenerator(par, psi_s_nom=1.04, i_s_max=10.6)
    return speed_control(im_control.FluxVectorController(par, reference_gen))


CASES = {
    "ipmsm_fvc_sensorless": (sm_drive, lambda: ipmsm_fvc(True)),
    "ipmsm_fvc_sensored": (
        lambda: sm_drive(sensors=position_sensor()),
        lambda: ipmsm_fvc(False),
    ),
    "ipmsm_fvc_pwm_sampling_delay": (
        lambda: sm_drive(
            converter=model.VoltageSourceConverter(
                u_dc=540, modulator=model.CarrierComparison(sampling_delay=20e-6)
            )
        ),
        lambda: ipmsm_fvc(True),
    ),
    "ipmsm_cvc_sensorless": (sm_drive, ipmsm_cvc),
    "ipmsm_cvc_sensored": (
        lambda: sm_drive(sensors=position_sensor()),
        lambda: ipmsm_cvc(False),
    ),
    "ipmsm_cvc_discrete": (sm_drive, lambda: ipmsm_cvc(discrete=True)),
    "ipmsm_fvc_signal_inj": (sm_drive, lambda: ipmsm_signal_inj("fvc")),
    "ipmsm_cvc_signal_inj_n3": (sm_drive, lambda: ipmsm_signal_inj("cvc", 3)),
    "ipmsm_cvc_discrete_signal_inj": (
        sm_drive,
        lambda: ipmsm_signal_inj("cvc_discrete"),
    ),
    "im_cvc_sensorless": (im_drive, im_cvc),
    "im_cvc_discrete": (im_drive, lambda: im_cvc(discrete=True)),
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
    assert tau_M == pytest.approx(tau_L, abs=TAU_TOL)
    assert w_M_est == pytest.approx(w_M, rel=0.02)
    # The speed controller would hide errors in the torque control loop, so check the
    # torque reference too
    assert tau_M_ref == pytest.approx(tau_M, abs=TAU_TOL)
    if case.startswith("ipmsm"):
        theta_m = np.interp(res.ctrl.t, res.mdl.t, np.unwrap(res.mdl.machine.theta_m))
        err = np.angle(np.exp(1j * (res.ctrl.fbk.theta_m - theta_m)))
        assert np.mean(err[ctrl_end]) == pytest.approx(0, abs=0.05)
    assert_controller_coordinates(res)


def assert_controller_coordinates(res: Any) -> None:
    """The post-processed controller signals are in coordinates at the angle theta_c."""
    i_s_ab = res.mdl.machine.i_s_ab
    i_s_ab_meas = np.interp(res.ctrl.t, res.mdl.t, i_s_ab)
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
    mdl = sm_drive(sensors=position_sensor())
    ctrl = ipmsm_fvc(sensorless=False)
    ctrl.set_speed_ref(0.0)
    mdl.mechanics.set_external_load_torque(lambda t: (t >= t_fail) * 1e300)
    sim = model.Simulation(mdl, ctrl, show_progress=False)
    with pytest.warns(RuntimeWarning, match="Simulation stopped"):
        res = sim.simulate(t_stop=0.05)

    assert not res.success
    assert np.all(res.mdl.t < t_fail + 0.01)  # Also no samples if failing at once
    assert t_fail == 0 or res.mdl.t[-1] > t_fail - 0.01


@pytest.mark.parametrize("machine", ["sm", "im"])
def test_observer_based_vhz(machine: str) -> None:
    """Observer-based V/Hz control reaches the speed."""
    control, make_mdl, par, args, (flux_gen, _) = PARTS_CASES[machine]
    vhz_ctrl = control.ObserverBasedVHzController(par, flux_gen(par, *args))
    ctrl = control.VHzControlSystem(vhz_ctrl, slew_rate=2 * pi * 120)
    mdl = make_mdl()
    w_M_ref, tau_L = 50.0, 7.0

    ctrl.set_speed_ref(lambda t: (t > 0.05) * w_M_ref)
    mdl.mechanics.set_external_load_torque(lambda t: (t > T_LOAD) * tau_L)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=T_STOP)

    end = res.mdl.t > T_STOP - 0.05
    # V/Hz control has no speed controller, so the slip is allowed for
    assert np.mean(res.mdl.machine.w_M[end]) == pytest.approx(w_M_ref, rel=0.05)
    assert np.mean(res.mdl.machine.tau_M[end]) == pytest.approx(tau_L, abs=TAU_TOL)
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
    assert np.mean(res.mdl.machine.tau_M[end]) == pytest.approx(tau_L, abs=TAU_TOL)


@pytest.mark.parametrize("machine", ["im", "ipmsm"])
def test_core_losses(machine: str) -> None:
    """With core losses, the post-processed stator current satisfies the stator voltage
    equation integrated by the solver."""
    G_c = 1 / 400  # Core-loss conductance (S)
    if machine == "im":
        mdl, ctrl = im_drive(im_par(G_c)), im_fvc()
    else:
        mdl, ctrl = sm_drive(ipmsm_par(G_c)), ipmsm_fvc(True)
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


@pytest.mark.parametrize("machine", ["sm", "im"])
def test_default_speed_observer_gain(machine: str) -> None:
    """The default speed-estimation gain is the same with and without J. The default
    gains are larger in the sensored mode."""
    k_w, k_o = [], []
    for sensorless in (True, False):
        for J in (None, 0.015):
            if machine == "sm":
                observer = sm_control.SpeedFluxObserver(
                    ipmsm_par(), sensorless, J=J, T_s=1e-7
                )
                k_o.append(observer.flux_observer.k_o(0.0))
            else:
                observer = im_control.SpeedFluxObserver(
                    im_par(), sensorless, J=J, T_s=1e-7
                )
                k_o.append(abs(observer.flux_observer.k_o(0.0, 10.0)))
            k_w.append(observer.speed_observer.k_w)
    assert k_w[1] == pytest.approx(k_w[0], rel=1e-3)
    assert k_w[3] == pytest.approx(k_w[2], rel=1e-3)
    assert k_w[2] > k_w[0]
    assert k_o[2] > k_o[0]


def test_pm_flux_adaptation_keeps_parameters() -> None:
    """PM-flux adaptation does not modify the parameter object given by the user."""
    par = ipmsm_par()
    observer = sm_control.SpeedFluxObserver(par, k_f=lambda w_m: 1.0)
    for _ in range(2):
        out = observer.compute_output(100j, sm_control.Measurements(2 + 3j, 540))
        observer.update(125e-6, out)

    assert observer.flux_observer.psi_f != 0.545  # The estimate is adapted
    assert par.psi_f == 0.545


@pytest.mark.parametrize(
    "ref_gen_type", [sm_control.ReferenceGenerator, sm_control.ReferenceGeneratorOnline]
)
def test_syrm_torque_step_at_start(
    ref_gen_type: type[
        sm_control.ReferenceGenerator | sm_control.ReferenceGeneratorOnline
    ],
) -> None:
    """A torque step at start-up magnetizes the SyRM within the current limit."""
    par = syrm_par()
    reference_gen = ref_gen_type(par, i_s_max=30, psi_s_min=0.2)
    vector_ctrl = sm_control.CurrentVectorController(par, reference_gen)
    ctrl = sm_control.VectorControlSystem(vector_ctrl)
    mdl = sm_drive(par)
    ctrl.set_torque_ref(lambda t: 10.0)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.1)

    assert np.max(np.abs(res.mdl.machine.i_s_ab)) < 30
    assert res.mdl.machine.tau_M[-1] == pytest.approx(10.0, rel=0.05)
    # A SyRM cannot produce torque without flux
    with pytest.raises(ValueError):
        ref_gen_type(par, i_s_max=30)


def test_syrm_fvc_magnetizes_with_flux_map_offset() -> None:
    """Sensorless FVC magnetizes a SyRM at start-up, also if the flux map of the
    controller has a small negative d-axis offset at zero current."""
    par = syrm_par()

    def psi_s_dq_fcn(i_s_dq: complex | np.ndarray) -> complex | np.ndarray:
        return par.L_d * np.real(i_s_dq) + 1j * par.L_q * np.imag(i_s_dq) - 5e-4

    est_par = sm_control.SaturatedSynchronousMachinePars(
        n_p=par.n_p, R_s=par.R_s, psi_s_dq_fcn=psi_s_dq_fcn
    )
    assert est_par.psi_f == 0  # The offset is below the PM-flux threshold
    reference_gen = sm_control.ReferenceGenerator(est_par, i_s_max=30, psi_s_min=0.2)
    vector_ctrl = sm_control.FluxVectorController(est_par, reference_gen)
    ctrl = sm_control.VectorControlSystem(vector_ctrl)
    ctrl.set_torque_ref(lambda t: 0.0)
    mdl = sm_drive(par)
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
    mdl = sm_drive(mechanics=mechanics, sensors=position_sensor())
    ctrl = ipmsm_cvc(sensorless=False)
    ctrl.set_speed_ref(lambda t: 20.0)
    mdl.mechanics.set_external_load_torque(tau_L)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.1)

    assert res.success
    w_L = (res.mdl.mechanics.w_L if two_mass else res.mdl.mechanics.w_M)[-1]
    assert res.mdl.mechanics.tau_L_tot[-1] == pytest.approx(7.0 + B_L(w_L) * w_L)


def test_rotor_angle_with_long_solver_steps() -> None:
    """The rotor angles are exact also when a solver step spans a large angle."""
    par, T_s = ipmsm_par(), 1e-3
    w_M = 300.0  # Electrical angle of 0.9 rad per sampling period
    mdl = sm_drive(par, model.ExternalRotorSpeed(w_M))
    vector_ctrl = sm_control.CurrentVectorController(
        par,
        sm_control.ReferenceGenerator(par, i_s_max=6.5),
        current_ctrl=sm_control.DiscreteCurrentController(par, T_s=T_s),
        T_s=T_s,
    )
    ctrl = sm_control.VectorControlSystem(vector_ctrl)
    ctrl.set_torque_ref(3.0)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.3)

    theta_M = np.unwrap(res.mdl.mechanics.theta_M)
    assert theta_M == pytest.approx(w_M * res.mdl.t, abs=1e-9)
    err = np.angle(np.exp(1j * (res.mdl.machine.theta_m - par.n_p * theta_M)))
    assert err == pytest.approx(0, abs=1e-9)
    # The angle states are kept within [-pi, pi) between the integration intervals
    assert abs(mdl.mechanics.state.theta_M) <= pi
    assert abs(mdl.machine.state.theta_m) <= pi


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
    mdl = sm_drive(mechanics=model.ExternalRotorSpeed(w_M))
    par = ipmsm_par()
    reference_gen = sm_control.ReferenceGenerator(par, i_s_max=6.5)
    current_ctrl = sm_control.DiscreteCurrentController(par)
    observer = sm_control.SpeedFluxObserver(par)
    observer.w_M = w_M
    vector_ctrl = sm_control.CurrentVectorController(
        par, reference_gen, current_ctrl=current_ctrl, observer=observer
    )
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
    par, T_s, t_d, u_th, w_M = im_par(), 200e-6, 4e-6, 1.5, 75.0
    mdl = model.Drive(
        model.InductionMachine(par),
        model.ExternalRotorSpeed(w_M),
        model.VoltageSourceConverter(540, model.CarrierComparison(t_d=t_d), u_th=u_th),
    )
    reference_gen = im_control.CurrentReferenceGenerator(par, 1.04, i_s_max=10.6)
    current_ctrl = im_control.DiscreteCurrentController(par, T_s=T_s)
    observer = im_control.SpeedFluxObserver(par, T_s=T_s)
    observer.w_M = w_M
    vector_ctrl = im_control.CurrentVectorController(
        par, reference_gen, current_ctrl=current_ctrl, observer=observer, T_s=T_s
    )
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
        observer = sm_control.SpeedFluxObserver(est_par, c_q=factor).flux_observer
        observer.psi_s = complex(par.psi_s_dq(i_s))  # Flux linkage of the machine
        out.append(observer.compute_output(0j, i_s, 0.0))
    assert out[0].eps < 0
    assert out[1].eps == pytest.approx(0, abs=1e-12)
    assert (out[1].e_o, out[1].eps_f) == (out[0].e_o, out[0].eps_f)
    out_unknown = observer.compute_output(None, i_s, 0.0)
    assert (out_unknown.eps, out_unknown.eps_f) == (0, 0)


# Control module, drive model, machine parameters, and the settings and types of the
# reference generators for flux-vector and current-vector control
PARTS_CASES = {
    "sm": (
        sm_control,
        sm_drive,
        ipmsm_par(),
        (6.5,),
        (sm_control.ReferenceGenerator, sm_control.ReferenceGenerator),
    ),
    "im": (
        im_control,
        im_drive,
        im_par(),
        (1.04, 10.6),
        (im_control.FluxReferenceGenerator, im_control.CurrentReferenceGenerator),
    ),
}


@pytest.mark.parametrize("sensorless", [True, False])
@pytest.mark.parametrize("ctrl_type", ["fvc", "cvc"])
@pytest.mark.parametrize("machine", ["sm", "im"])
def test_own_parts(machine: str, ctrl_type: str, sensorless: bool) -> None:
    """The vector controllers need only the interfaces of their parts and the required
    signals of the observer. Own parts give the same response as the default ones, and
    their own signals are saved at every sampling instant. The references that are not
    in use are NaN."""
    T_s = 250e-6
    control, make_mdl, par, args, (flux_gen, current_gen) = PARTS_CASES[machine]
    if ctrl_type == "fvc":
        reference_gen_type = flux_gen
        controller = control.FluxVectorController
        control_law_type = control.FluxTorqueController
    else:
        reference_gen_type = current_gen
        controller = control.CurrentVectorController
        control_law_type = control.CurrentController

    def simulate(own: bool) -> np.ndarray:
        reference_gen: Any = reference_gen_type(par, *args)
        control_law, observer = None, None
        if own or not sensorless:
            observer = control.SpeedFluxObserver(par, sensorless, T_s=T_s)
        if own:
            reference_gen = OwnReferenceGenerator(reference_gen)
            control_law = OwnControlLaw(control_law_type(par))
            observer = OwnObserver(observer, sensorless)
        own_parts: Any = (reference_gen, control_law, observer) if own else ()
        vector_ctrl = controller(par, reference_gen, control_law, observer, T_s)
        assert vector_ctrl.sensorless == sensorless
        sensors = model.DriveSensors(w_M=model.Sensor(), theta_M=model.Sensor())
        ctrl = control.VectorControlSystem(vector_ctrl)
        ctrl.set_torque_ref(5.0)
        ctrl.set_enable(lambda t: t >= 0.01)
        sim = model.Simulation(make_mdl(sensors=sensors), ctrl, show_progress=False)
        res = sim.simulate(t_stop=0.06)
        assert res.success
        assert not own or len(res.ctrl.ref.own) == len(res.ctrl.t)
        assert all(part.updates == len(res.ctrl.t) for part in own_parts)
        ref = res.ctrl.ref
        assert np.isnan(ref.w_M).all()
        assert np.isnan(ref.i_s).all() == (ctrl_type == "fvc")
        assert np.isnan(ref.psi_s).all() == (machine == "im" and ctrl_type == "cvc")
        return res.mdl.machine.i_s_ab

    np.testing.assert_array_equal(simulate(own=True), simulate(own=False))


@pytest.mark.parametrize("machine", ["sm", "im"])
def test_own_reference_generator_vhz(machine: str) -> None:
    """Observer-based V/Hz control needs only the interface of the reference generator,
    whose own signals are saved at every sampling instant."""
    control, make_mdl, par, args, (flux_gen, _) = PARTS_CASES[machine]

    def simulate(own: bool) -> np.ndarray:
        reference_gen: Any = flux_gen(par, *args)
        if own:
            reference_gen = OwnReferenceGenerator(reference_gen)
        vhz_ctrl = control.ObserverBasedVHzController(par, reference_gen)
        ctrl = control.VHzControlSystem(vhz_ctrl, slew_rate=2 * pi * 120)
        ctrl.set_speed_ref(50.0)
        ctrl.set_enable(lambda t: t >= 0.01)
        sim = model.Simulation(make_mdl(), ctrl, show_progress=False)
        res = sim.simulate(t_stop=0.06)
        assert res.success
        assert not own or len(res.ctrl.ref.own) == len(res.ctrl.t)
        assert not own or reference_gen.updates == len(res.ctrl.t)
        return res.mdl.machine.i_s_ab

    np.testing.assert_array_equal(simulate(own=True), simulate(own=False))


@pytest.mark.parametrize("machine", ["sm", "im"])
def test_wrong_control_law(machine: str) -> None:
    """The simulation stops if the control law uses a reference that is not given. The
    sample that shows the missing reference is saved."""
    control, make_mdl, par, args, (flux_gen, _) = PARTS_CASES[machine]
    vector_ctrl = control.FluxVectorController(
        par, flux_gen(par, *args), flux_torque_ctrl=control.CurrentController(par)
    )
    ctrl = control.VectorControlSystem(vector_ctrl)
    ctrl.set_torque_ref(5.0)
    with pytest.warns(RuntimeWarning, match="duty ratios are NaN"):
        res = model.Simulation(make_mdl(), ctrl, show_progress=False).simulate(0.01)
    assert not res.success
    assert np.isnan(res.ctrl.ref.i_s[-1])


@pytest.mark.parametrize("part", ["control_law", "observer"])
@pytest.mark.parametrize(
    "controller", ["CurrentVectorController", "FluxVectorController"]
)
@pytest.mark.parametrize("machine", ["sm", "im"])
def test_different_sampling_periods(machine: str, controller: str, part: str) -> None:
    """A control law and an observer designed for a sampling period must have that of
    the controller."""
    control, _, par, args, (flux_gen, current_gen) = PARTS_CASES[machine]
    gen = flux_gen if controller == "FluxVectorController" else current_gen
    own_part: Any = SimpleNamespace(T_s=250e-6)
    parts = (own_part, None) if part == "control_law" else (None, own_part)
    with pytest.raises(ValueError, match="sampling period of SimpleNamespace"):
        getattr(control, controller)(par, gen(par, *args), *parts)


@pytest.mark.parametrize(("N_inj", "k_restart"), [(1, 35), (3, 40)])
def test_signal_injection_observer(N_inj: int, k_restart: int) -> None:
    """The injected voltage is a square wave, which is zero while the converter voltage
    is unknown. The error signal corresponds to the angle error, and it is zero until
    enough samples are available."""
    par, T_s, theta_m, U_inj = ipmsm_par(), 125e-6, 0.1, 100
    # The zero bandwidth keeps the angle estimate at zero
    observer = sm_control.SignalInjectionObserver(par, U_inj, N_inj, 0, T_s=T_s)
    psi_s, u_sd_inj, eps = complex(par.psi_f), [0.0], []
    for k in range(60):
        u_c_ab = None if k in (30, 31) else 0j
        i_s_ab = np.exp(1j * theta_m) * par.i_s_dq(psi_s)
        out = observer.compute_output(u_c_ab, sm_control.Measurements(i_s_ab, u_dc=540))
        observer.update(T_s, out)
        if u_c_ab is not None:  # The voltage is applied after one sampling period
            psi_s += T_s * np.exp(-1j * theta_m) * u_sd_inj[-1]
        u_sd_inj.append(out.u_sd_inj)
        eps.append(out.eps)
    square_wave = [(-1) ** (k // N_inj) * U_inj for k in range(60)]
    assert u_sd_inj[1:] == square_wave[:30] + [0, 0] + square_wave[32:]
    eps_ref = np.full(60, np.sin(2 * theta_m) / (2 * par.n_p))
    eps_ref[: 2 * N_inj + 1] = eps_ref[30:k_restart] = 0
    assert eps == pytest.approx(eps_ref)


@pytest.mark.parametrize(
    ("controller", "control_law", "k_comp"),
    [
        ("CurrentVectorController", "CurrentController", 1.5),
        ("CurrentVectorController", "DiscreteCurrentController", 0.0),
        ("FluxVectorController", "FluxTorqueController", 1.5),
        ("FluxVectorController", "OwnControlLaw", 0.0),
    ],
)
def test_delay_compensation_of_injected_voltage(
    controller: str, control_law: str, k_comp: float
) -> None:
    """The vector controllers advance the injected voltage by 1.5 sampling periods,
    including the advance `k_comp` of the control law in the coordinate transformation.
    A control law that takes the delays into account itself has `k_comp = 0`."""
    par = ipmsm_par()
    reference_gen = sm_control.ReferenceGenerator(par, i_s_max=6.5)
    law: Any
    if control_law == "OwnControlLaw":
        law = OwnControlLaw(sm_control.FluxTorqueController(par))
        law.k_comp = 0.0
    else:
        law = getattr(sm_control, control_law)(par)
    ctrl = getattr(sm_control, controller)(par, reference_gen, law)
    assert ctrl.k_comp == law.k_comp == k_comp
    fbk = ctrl.get_feedback(0j, sm_control.Measurements(0j, u_dc=540))
    fbk.w_c = 2 * pi * 100
    u_s = ctrl.compute_output(0.0, fbk).u_s
    fbk.u_sd_inj = 100.0
    delta_u_s = ctrl.compute_output(0.0, fbk).u_s - u_s
    advance = np.angle(delta_u_s) + law.k_comp * 125e-6 * fbk.w_c
    assert abs(delta_u_s) == pytest.approx(100)
    assert advance == pytest.approx(1.5 * 125e-6 * fbk.w_c)


def test_sensored_observers() -> None:
    """The measured rotor angle (synchronous machines) or speed (induction machines)
    alone gives the error signal of the sensored observers, which do not run without
    it."""
    angle_meas = sm_control.Measurements(1 + 2j, u_dc=540, theta_M=0.1)
    speed_meas = sm_control.Measurements(1 + 2j, u_dc=540, w_M=5.0)
    observer = sm_control.SpeedFluxObserver(ipmsm_par(), sensorless=False)
    assert observer.compute_output(100j, angle_meas).eps == pytest.approx(0.1)
    with pytest.raises(ValueError, match="Rotor angle"):
        observer.compute_output(100j, speed_meas)
    observer = im_control.SpeedFluxObserver(im_par(), sensorless=False)
    assert observer.compute_output(100j, speed_meas).eps == pytest.approx(5.0)
    with pytest.raises(ValueError, match="Rotor speed"):
        observer.compute_output(100j, angle_meas)


def test_im_flux_observer_at_low_sampling_rate() -> None:
    """The flux estimate is accurate even if w_s*T_s = 0.3 (50 Hz at 1 kHz)."""
    par, T_s, w_M = im_par(), 1e-3, 150.0
    mdl = model.Drive(
        model.InductionMachine(par),
        model.ExternalRotorSpeed(lambda t: w_M),
        model.VoltageSourceConverter(u_dc=540),
    )
    reference_gen = im_control.FluxReferenceGenerator(par, psi_s_nom=1.04, i_s_max=10.6)
    observer = im_control.SpeedFluxObserver(par, T_s=T_s)
    observer.w_M = w_M
    vector_ctrl = im_control.FluxVectorController(
        par, reference_gen, observer=observer, T_s=T_s
    )
    ctrl = im_control.VectorControlSystem(vector_ctrl)
    ctrl.set_torque_ref(lambda t: 7.0)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.5)

    end = res.ctrl.t > 0.4
    psi_s = np.interp(res.ctrl.t, res.mdl.t, np.abs(res.mdl.machine.psi_s_ab))
    assert abs(res.ctrl.fbk.psi_s[end]) == pytest.approx(psi_s[end], rel=5e-3)


@pytest.mark.parametrize(
    ("magnetics", "controller"),
    [
        ("gamma", "fvc"),
        ("gamma", "cvc"),
        ("gamma", "cvc_discrete"),
        ("mutual", "fvc"),
        ("mutual", "cvc"),
    ],
)
def test_im_vector_control_with_saturation(magnetics: str, controller: str) -> None:
    """Sensorless vector control with the Γ-model parameters tracks the speed and
    estimates the speed and the torque under load, with the main-flux saturation in
    field weakening and with the mutual saturation of the current map of
    `im_mutual_par` in the machine model."""
    # Speed reference, load torque, and tolerance of the speed estimate
    if magnetics == "gamma":
        par = im_sat_par()
        mdl, w_M_ref, tau_L, tol = im_drive(par), 300.0, 3.5, 0.1
    else:
        par = im_mutual_gamma_par()
        mdl, w_M_ref, tau_L, tol = im_drive(im_mutual_par()), 100.0, 7.0, 0.1
    vector_ctrl: im_control.FluxVectorController | im_control.CurrentVectorController
    observer = im_control.SpeedFluxObserver(par, J=0.015)
    if controller == "fvc":
        vector_ctrl = im_control.FluxVectorController(
            par,
            im_control.FluxReferenceGenerator(par, psi_s_nom=0.99, i_s_max=10.6),
            flux_torque_ctrl=im_control.FluxTorqueController(par, alpha_i=0),
            observer=observer,
        )
    else:
        vector_ctrl = im_control.CurrentVectorController(
            par,
            im_control.CurrentReferenceGenerator(par, psi_s_nom=0.99, i_s_max=10.6),
            current_ctrl=im_control.DiscreteCurrentController(par)
            if controller == "cvc_discrete"
            else im_control.CurrentController(par),
            observer=observer,
        )
    ctrl = speed_control(vector_ctrl)
    ctrl.set_speed_ref(lambda t: (t > 0.05) * w_M_ref)
    mdl.mechanics.set_external_load_torque(lambda t: (t > T_LOAD) * tau_L)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=T_STOP)

    end, end_ctrl = res.mdl.t > T_STOP - 0.05, res.ctrl.t > T_STOP - 0.05
    w_M = np.mean(res.mdl.machine.w_M[end])
    assert w_M == pytest.approx(w_M_ref, rel=0.01)
    assert np.mean(res.ctrl.fbk.w_M[end_ctrl]) == pytest.approx(w_M, abs=tol)
    # Torque estimation error at the sampling instants
    tau_M = np.interp(res.ctrl.t, res.mdl.t, res.mdl.machine.tau_M)
    e_tau = (res.ctrl.fbk.tau_M - tau_M)[end_ctrl]
    assert np.sqrt(np.mean(e_tau**2)) < 0.02 * tau_L


def test_im_current_model_with_deep_bars() -> None:
    """The current model of the observer includes the cage. Driven by the measured
    speed, it follows the rotor flux of the deep-bar machine of `im_deep_bar_par`
    through torque steps."""
    par = im_deep_bar_par()
    mdl = model.Drive(
        model.InductionMachine(par),
        model.ExternalRotorSpeed(lambda t: 100.0),
        model.VoltageSourceConverter(u_dc=650),
        sensors=model.DriveSensors(w_M=model.Sensor()),
    )
    reference_gen = im_control.CurrentReferenceGenerator(par, 1.0, i_s_max=20)
    observer = im_control.SpeedFluxObserver(
        par, sensorless=False, k_o=lambda w_m, alpha: 1
    )
    vector_ctrl = im_control.CurrentVectorController(
        par, reference_gen, observer=observer
    )
    ctrl = im_control.VectorControlSystem(vector_ctrl)
    ctrl.set_torque_ref(lambda t: (t > 0.3) * 20.0 * np.sign(np.sin(2 * pi * 10 * t)))
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.6)

    t, ts = res.ctrl.t, res.mdl.machine
    psi_r = np.interp(t, res.mdl.t, ts.exp_j_theta_m * ts.psi_r_dq)
    psi_r_est = np.exp(1j * res.ctrl.fbk.theta_c) * res.ctrl.fbk.psi_r
    steps = t > 0.3
    assert np.ptp(res.ctrl.fbk.tau_M[steps]) > 35
    assert np.abs(psi_r_est - psi_r)[steps] == pytest.approx(0, abs=5e-3)


def test_im_cvc_magnetizes_with_overestimated_leakage() -> None:
    """Sensorless current-vector control builds up the flux from zero, also if the
    leakage inductance is overestimated."""
    par = im_par()
    mdl = im_drive()
    est_par = replace(par, L_sgm=1.2 * par.L_sgm)
    reference_gen = im_control.CurrentReferenceGenerator(est_par, 1.04, i_s_max=10.6)
    ctrl = speed_control(im_control.CurrentVectorController(est_par, reference_gen))
    ctrl.set_speed_ref(lambda t: 0.0)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.15)

    assert abs(res.mdl.machine.psi_r_dq[-1]) > 0.7


def test_im_cvc_magnetizes_with_deep_bars() -> None:
    """Sensorless current-vector control builds up the flux of the deep-bar machine of
    `im_deep_bar_par` from zero. At the start, the stator flux is below the flux of the
    leakage inductance of the operating point, which includes the cage."""
    par = im_deep_bar_par()
    mdl = model.Drive(
        model.InductionMachine(par),
        model.MechanicalSystem(J=0.1),
        model.VoltageSourceConverter(u_dc=650),
    )
    reference_gen = im_control.CurrentReferenceGenerator(par, 1.0, i_s_max=20)
    ctrl = speed_control(im_control.CurrentVectorController(par, reference_gen), J=0.1)
    ctrl.set_speed_ref(lambda t: 0.0)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.2)

    assert abs(res.mdl.machine.psi_r_dq[-1]) > 0.5


def test_im_slip_frequency_with_deep_bars() -> None:
    """With the ladder of rectangular bars of `im_rect_bar_par`, the current-measurement
    noise is not amplified in the stator angular frequency estimate."""
    par = im_rect_bar_par()
    sensors = model.DriveSensors(
        i_c=model.Sensor(std=0.05, rng=np.random.default_rng(0)), w_M=model.Sensor()
    )
    mdl = model.Drive(
        model.InductionMachine(par),
        model.MechanicalSystem(J=0.1),
        model.VoltageSourceConverter(u_dc=650),
        sensors=sensors,
    )
    reference_gen = im_control.CurrentReferenceGenerator(par, 1.0, i_s_max=20)
    observer = im_control.SpeedFluxObserver(par, sensorless=False)
    vector_ctrl = im_control.CurrentVectorController(
        par, reference_gen, observer=observer
    )
    ctrl = speed_control(vector_ctrl, J=0.1)
    ctrl.set_speed_ref(lambda t: 0.0)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.2)

    assert np.std(res.ctrl.fbk.w_s[res.ctrl.t > 0.05]) < 0.5


def test_im_flux_observer_unknown_voltage_with_deep_bars() -> None:
    """With an unknown voltage, the observer gives the stator voltage of its current
    model at a constant stator current, including the transients of the cage."""
    par = im_rect_bar_par()
    observer = im_control.FluxObserver(par, lambda w_m, alpha: 0)
    out = observer.compute_output(None, 1.0, 0.0)
    T_s = 1e-9
    observer.update(T_s, out)
    psi_s = par.psi_s(out.i_s, observer._psi_r_pred)
    u_s = par.R_s * out.i_s + (psi_s - out.psi_s) / T_s
    assert out.u_s_zoh == pytest.approx(u_s, rel=1e-3)


def test_im_flux_observer_current_model() -> None:
    """The gain k_o = 1 with h = 1 gives the current model, also if T_s varies."""
    par = im_control.InductionMachineInvGammaPars(
        n_p=2, R_s=0, R_R=2.1, L_sgm=0.021, L_M=0.224
    )
    gamma = par.L_M / (par.L_M + par.L_sgm)
    observer = im_control.FluxObserver(par, lambda w_m, alpha: 1)
    T_s, i_s = [1e-3, 2e-3, 0.5e-3, 1e-3] * 5, 5.0
    psi_r = []
    for T in T_s:
        # At zero speed and with zero voltage, the voltage model keeps the flux constant
        out = observer.compute_output(0j, i_s, 0, 0, 1)
        psi_r.append(gamma * out.psi_r)  # Rotor flux of the inverse-Γ model
        observer.update(T, out)
    for k in range(len(T_s) - 1):
        cm = psi_r[k] + T_s[k] * (par.R_R * i_s - par.alpha * psi_r[k])
        assert psi_r[k + 1] == pytest.approx(cm)


@pytest.mark.parametrize("magnetics", ["inv_gamma", "gamma"])
def test_im_fvc_at_zero_rotor_flux(magnetics: str) -> None:
    """In sensorless operation at standstill, the rotor flux estimate and the slip
    angular frequency estimate are zero at the first sample with a stator current, and
    the voltage reference of the flux-vector control does not depend on the torque
    reference."""
    par = {"inv_gamma": im_par(), "gamma": im_sat_par()}[magnetics]
    flux_torque_ctrl = im_control.FluxTorqueController(par)
    observer = im_control.FluxObserver(par, sensorless_k_o)
    for u_s, i_s in [(0j, 0j), (100 + 300j, 0j), (100 + 300j, 3j)]:
        fbk = observer.compute_output(u_s, i_s, 0)
        observer.update(125e-6, fbk)
    u_s_ref = [
        flux_torque_ctrl.compute_output(
            im_control.References(tau_M=tau_M_ref, psi_s=1.04), fbk
        )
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
    regenerating modes."""
    adaptation = im_control.StatorResistanceAdaptation(psi_r_min=0.5)
    alpha, n_rates = 9.4, 0
    for w_m in np.linspace(-75, 75, 16):
        for w_r in np.linspace(-20, 20, 8):
            w_s = w_m + w_r
            G = 2 * sensorless_k_o(w_m, alpha)
            k_R = adaptation._rate(alpha, w_m, w_s, G)
            if k_R == 0:
                continue
            assert k_R * w_s * w_r < 0
            g1, g2, i_sq = G.real, G.imag, w_r / alpha
            # The flux-producing current is 1 A, so the adaptation gain of [Hin2010]
            # equals the rate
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
    observer = im_control.SpeedFluxObserver(
        est_par,
        R_s_adaptation=im_control.StatorResistanceAdaptation(psi_r_min=0.5, k_R=1.0),
    )
    vector_ctrl: im_control.FluxVectorController | im_control.CurrentVectorController
    if controller == "fvc":
        vector_ctrl = im_control.FluxVectorController(
            est_par,
            im_control.FluxReferenceGenerator(est_par, psi_s_nom=1.04, i_s_max=10.6),
            flux_torque_ctrl=im_control.FluxTorqueController(est_par, alpha_i=0),
            observer=observer,
        )
    else:
        vector_ctrl = im_control.CurrentVectorController(
            est_par,
            im_control.CurrentReferenceGenerator(est_par, 1.04, i_s_max=10.6),
            observer=observer,
        )
    ctrl = speed_control(vector_ctrl)
    ctrl.set_speed_ref(lambda t: (t > 0.05) * 10.0)
    mdl.mechanics.set_external_load_torque(lambda t: (t > 0.2) * 14.6)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.8)

    end = res.ctrl.t > 0.7
    tau_M_err = np.mean(res.ctrl.ref.tau_M[end] - res.ctrl.fbk.tau_M[end])
    assert res.ctrl.fbk.R_s[-1] == pytest.approx(par.R_s, rel=0.01)
    assert abs(tau_M_err) < 0.1


def test_im_noisy_start_with_resistance_adaptation() -> None:
    """In a sensorless start of the deep-bar machine of `im_deep_bar_par` with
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
    est_par = replace(par, R_s=0.9 * par.R_s)
    reference_gen = im_control.CurrentReferenceGenerator(est_par, 1.0, i_s_max=20)
    R_s_adaptation = im_control.StatorResistanceAdaptation(psi_r_min=0.5)
    observer = im_control.SpeedFluxObserver(est_par, R_s_adaptation=R_s_adaptation)
    vector_ctrl = im_control.CurrentVectorController(
        est_par, reference_gen, observer=observer
    )
    ctrl = speed_control(vector_ctrl, J=0.1)
    ctrl.set_speed_ref(0.0)
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.3)

    assert np.max(np.abs(res.ctrl.fbk.R_s / par.R_s - 0.9)) < 0.02
    assert abs(res.mdl.machine.psi_r_dq[-1]) > 0.5


@pytest.mark.parametrize("magnetics", ["inv_gamma", "gamma"])
def test_im_reference_generators_at_operating_point(magnetics: str) -> None:
    """At an operating point on the current limit, the limited torque reference of the
    flux-vector control equals the torque. Given the torque of the operating point and
    its flux-producing current, the current reference of the current-vector control
    equals the current. Both hold also with magnetic saturation."""
    par = {"inv_gamma": im_par(), "gamma": im_sat_par()}[magnetics]
    i_s, psi_r = 4 + 9j, 0.9 + 0j
    psi_s = par.gamma_pars().psi_s(i_s, psi_r)
    tau_M = 1.5 * par.n_p * (i_s * psi_s.conjugate()).imag
    inv = op_par(par, abs(psi_s))
    fbk = im_control.ObserverOutputs(
        i_s=i_s,
        u_s_zoh=0j,
        psi_s=psi_s,
        psi_r=psi_r,
        tau_M=tau_M,
        w_c=0.0,
        w_s=0.0,
        w_m=0.0,
        w_M=0.0,
        theta_c=0.0,
        R_s=par.R_s,
        u_dc=540,
    )

    ref_gen = im_control.FluxReferenceGenerator(par, abs(psi_s), abs(i_s))
    ref = ref_gen.compute_flux_and_torque_refs(2 * tau_M, fbk)
    assert ref.psi_s == pytest.approx(abs(psi_s))
    assert ref.tau_M == pytest.approx(tau_M, rel=1e-12)

    cur_gen = im_control.CurrentReferenceGenerator(par, psi_s_nom=0.9, i_s_max=20)
    psi_R = psi_s - inv.L_sgm * i_s  # Rotor flux of the inverse-Γ model
    cur_gen.i_sd_ref = (i_s * psi_R.conjugate()).real / abs(psi_R)
    ref = cur_gen.compute_current_ref(tau_M, fbk)
    assert ref.i_s == pytest.approx(i_s, rel=1e-12)
    assert ref.tau_M == pytest.approx(tau_M, rel=1e-12)


@pytest.mark.parametrize("J", [None, 0.015])
@pytest.mark.parametrize("machine", ["sm", "im"])
def test_speed_observer_poles(machine: str, J: float | None) -> None:
    """The poles of the sensored estimation-error dynamics are at exp(-alpha_o*T_s)."""
    T_s, alpha_o = 1e-3, 2 * pi * 400
    if machine == "im":
        observer = im_control.SpeedFluxObserver(
            im_par(), sensorless=False, alpha_o=alpha_o, J=J, T_s=T_s
        )
        k_w, k_tau = observer.speed_observer.k_w, observer.speed_observer.k_tau
        # States: speed and load-torque estimation errors
        A = np.array([[-k_w, -1 / (J or 1)], [k_tau, 0]])
    else:
        observer = sm_control.SpeedFluxObserver(
            ipmsm_par(), sensorless=False, alpha_o=alpha_o, J=J, T_s=T_s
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


@pytest.mark.parametrize("J", [None, 0.015])
@pytest.mark.parametrize("machine", ["sm", "im"])
def test_sensored_speed_control_at_low_sampling_rate(
    machine: str, J: float | None
) -> None:
    """The default sensored speed estimation is stable at T_s = 1 ms. The load torque is
    estimated if the inertia is given."""
    T_s = 1e-3
    if machine == "im":
        par = im_par()
        reference_gen = im_control.FluxReferenceGenerator(
            par, psi_s_nom=1.04, i_s_max=10.6
        )
        observer = im_control.SpeedFluxObserver(par, sensorless=False, J=J, T_s=T_s)
        vector_ctrl = im_control.FluxVectorController(
            par, reference_gen, observer=observer, T_s=T_s
        )
        mdl = im_drive(sensors=model.DriveSensors(w_M=model.Sensor()))
    else:
        par = ipmsm_par()
        reference_gen = sm_control.ReferenceGenerator(par, i_s_max=6.5)
        observer = sm_control.SpeedFluxObserver(par, sensorless=False, J=J, T_s=T_s)
        vector_ctrl = sm_control.FluxVectorController(
            par, reference_gen, observer=observer, T_s=T_s
        )
        mdl = sm_drive(sensors=position_sensor())
    ctrl = speed_control(vector_ctrl)
    ctrl.set_speed_ref(lambda t: 50.0 * (t > 0.05))
    mdl.mechanics.set_external_load_torque(lambda t: 7.0 * (t > 0.3))
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=0.6)

    end = res.ctrl.t > 0.55
    w_M = np.interp(res.ctrl.t, res.mdl.t, res.mdl.machine.w_M)
    assert np.mean(w_M[end]) == pytest.approx(50.0, abs=0.5)
    assert res.ctrl.fbk.w_M[end] == pytest.approx(w_M[end], abs=0.5)
    if J is not None:
        assert np.mean(res.ctrl.fbk.tau_L[end]) == pytest.approx(7.0, abs=TAU_TOL)


def test_implicit_solver() -> None:
    """An implicit solver gives the same speed, although it leaves small imaginary parts
    in the real states."""
    w_M = []
    for method in ("RK45", "BDF"):
        ctrl = ipmsm_cvc()
        ctrl.set_speed_ref(50.0)
        sim = model.Simulation(sm_drive(), ctrl, show_progress=False, method=method)
        w_M.append(sim.simulate(t_stop=0.02).mdl.mechanics.w_M[-1])
    assert w_M[1] == pytest.approx(w_M[0], rel=0.01)


def test_flux_torque_controller_without_torque_control() -> None:
    """Without torque controllability, the torque reference is ignored."""
    # PM machine at a high flux and a small load angle (c_tau < 0): the flux is reduced
    par = ipmsm_par()
    ctrl = sm_control.FluxTorqueController(par, 10.0, alpha_psi=100.0, alpha_i=0)
    psi_s = 2.5 + 0j
    fbk = sm_control.ObserverOutputs(
        i_s=(psi_s - par.psi_f) / par.L_d,
        u_s_zoh=0j,
        psi_s=psi_s,
        tau_M=0.0,
        w_c=0.0,
        w_m=0.0,
        w_M=0.0,
        theta_c=0.0,
        theta_m=0.0,
    )
    u_s = [
        ctrl.compute_output(
            sm_control.References(tau_M=tau_M_ref, psi_s=psi_s_ref), fbk
        )
        for psi_s_ref in (1.0, 3.0)
        for tau_M_ref in (0.0, 10.0)
    ]
    assert u_s == pytest.approx([par.R_s * fbk.i_s - 100 * abs(psi_s)] * 4)


def test_reference_of_other_mode_is_rejected() -> None:
    """The control mode is given by the speed controller, not by the references."""
    with pytest.raises(ValueError):  # The speed controller gives the torque reference
        ipmsm_fvc(sensorless=True).set_torque_ref(1.0)
    ctrl = sm_control.VectorControlSystem(ipmsm_fvc(sensorless=True).inner_ctrl)
    with pytest.raises(ValueError):  # Speed control requires the speed controller
        ctrl.set_speed_ref(1.0)
    # Missing references are reported in both modes
    for system in (ctrl, ipmsm_fvc(sensorless=True)):
        sim = model.Simulation(sm_drive(), system, show_progress=False)
        with pytest.raises(ValueError, match="reference must be set"):
            sim.simulate(t_stop=0.001)


def sm_feedback(w_m: float, u_dc: float) -> sm_control.ObserverOutputs:
    """Feedback signals of the reference generators."""
    return sm_control.ObserverOutputs(
        i_s=0j,
        u_s_zoh=0j,
        psi_s=0j,
        tau_M=0.0,
        w_c=w_m,
        w_m=w_m,
        w_M=0.0,
        theta_c=0.0,
        theta_m=0.0,
        u_dc=u_dc,
    )


def test_current_reference_after_flying_start() -> None:
    """The current-reference state restarts from zero after a flying start."""
    ref_gen = sm_control.ReferenceGenerator(ipmsm_par(), i_s_max=6.5)
    ref_gen.i_s_ref = 1 + 1j
    fbk = replace(sm_feedback(w_m=0.0, u_dc=540), caught=True)
    assert ref_gen.compute_current_ref(0.0, fbk).i_s == 0


def test_flux_reference_limits() -> None:
    """The flux reference stays between `psi_s_min` and `psi_s_max`."""
    par, fbk = ipmsm_par(), sm_feedback(w_m=0.0, u_dc=540)
    ref_gen = sm_control.ReferenceGenerator(par, 6.5, psi_s_min=0.56, psi_s_max=0.58)
    psi_s_ref = [
        ref_gen.compute_flux_and_torque_refs(tau_M_ref, fbk).psi_s
        for tau_M_ref in (0.0, 15.0)
    ]
    assert psi_s_ref == [0.56, 0.58]  # The MTPA fluxes are 0.545 Vs and 0.594 Vs


def test_online_reference_after_deep_field_weakening() -> None:
    """After deep field weakening, the online torque limit follows the lookup table."""
    ref_gen = sm_control.ReferenceGeneratorOnline(ipmsm_par(), i_s_max=6.5)

    def run(n: int, fbk: sm_control.ObserverOutputs) -> list[float]:
        tau_M = []
        for _ in range(n):
            ref = ref_gen.compute_flux_and_torque_refs(14.0, fbk)
            ref.T_s = 250e-6
            ref_gen.update(ref, fbk)
            tau_M.append(ref.tau_M)
        return tau_M

    # The voltage limit leaves no torque at the current limit
    assert run(100, sm_feedback(2000.0, 540))[-1] == pytest.approx(0, abs=1e-6)
    fbk = sm_feedback(890.0, 540)
    tau_M = run(400, fbk)
    lut = sm_control.ReferenceGenerator(ipmsm_par(), i_s_max=6.5)
    tau_M_lut = lut.compute_flux_and_torque_refs(14.0, fbk).tau_M
    assert max(tau_M) < 2 * tau_M_lut
    assert tau_M[-1] == pytest.approx(tau_M_lut, rel=0.1)


@pytest.mark.parametrize(
    ("machine", "i_s_max", "domain"),
    [
        ("syrm", 20.0, 2.0),
        ("syrm", 20.0, 1.1),
        ("ipmsm", 20.0, 2.0),
        ("ipmsm", 20.0, 1.1),
        ("ipmsm", 15.0, 2.0),
    ],
)
def test_offline_torque_limit(machine: str, i_s_max: float, domain: float) -> None:
    """The offline torque limit is computed from a flux map known only near the current
    limit. At each flux, it is the maximum torque within the current limit, at most the
    MTPV torque reduced by the margin where the map is known at the MTPV. The margin
    also applies if the MTPV is beyond the current limit, as for the IPMSM below its
    characteristic current of 15.1 A."""
    par = syrm_par() if machine == "syrm" else ipmsm_par()
    L_d, L_q, psi_f, k_mtpv = par.L_d, par.L_q, par.psi_f, 0.85

    def psi_s_dq_fcn(i_s_dq: complex | np.ndarray) -> complex | np.ndarray:
        psi_s_dq = psi_f + L_d * np.real(i_s_dq) + 1j * L_q * np.imag(i_s_dq)
        return np.where(abs(i_s_dq) <= domain * i_s_max, psi_s_dq, np.nan)

    est_par = model.SaturatedSynchronousMachinePars(
        par.n_p, par.R_s, psi_s_dq_fcn=psi_s_dq_fcn
    )
    # The MTPV locus runs from zero flux to the current limit, if the MTPV exists there
    mtpv = MachineCharacteristics(est_par, i_s_max).mtpv
    assert (mtpv is None) == (L_d * i_s_max < psi_f)
    if mtpv is not None:
        assert abs(mtpv.psi_s_dq[0]) == pytest.approx(0, abs=1e-9)
        assert abs(mtpv.i_s_dq[-1]) == pytest.approx(i_s_max)
    psi_s_min = 0.1 if psi_f == 0 else None
    ref_gen = sm_control.ReferenceGenerator(
        est_par, i_s_max, psi_s_min, k_u=1.0, k_mtpv=k_mtpv
    )
    # Torque on flux circles up to the MTPA flux, with the current from the model
    psi_s_abs = np.linspace(0.02, 1, 50) * ref_gen.psi_s_mtpa(inf)
    psi_s = psi_s_abs[:, None] * np.exp(1j * np.linspace(0, pi, 20001))
    i_s = (psi_s.real - psi_f) / L_d + 1j * psi_s.imag / L_q
    tau_M = 1.5 * par.n_p * np.imag(i_s * np.conj(psi_s))
    tau_M_max = np.where(abs(i_s) <= i_s_max, tau_M, -inf).max(axis=1)
    tau_M_lim = np.minimum(tau_M_max, k_mtpv * tau_M.max(axis=1))
    # The map is known at the MTPV current everywhere with the wider domain and at
    # least within the current limit with the narrower domain
    i_s_mtpv = np.take_along_axis(abs(i_s), tau_M.argmax(axis=1)[:, None], 1)[:, 0]
    known = (i_s_mtpv <= i_s_max) | (domain == 2)
    # The speed sets the flux reference, the voltage utilization factor being one
    u_dc, tol = 540.0, 0.01 * max(tau_M_max)
    for k, psi in enumerate(psi_s_abs):
        fbk = sm_feedback(u_dc / sqrt(3) / psi, u_dc)
        tau_M_ref = ref_gen.compute_flux_and_torque_refs(inf, fbk).tau_M
        assert tau_M_lim[k] - tol < tau_M_ref < tau_M_max[k] + tol
        if known[k]:
            assert tau_M_ref == pytest.approx(tau_M_lim[k], abs=tol)


def test_mtpv_current_outside_domain() -> None:
    """No MTPV current is found where the map is not defined, although the map is
    defined at the ends of the range of the current angle."""
    par = syrm_par()

    def psi_s_dq_fcn(i_s_dq: complex | np.ndarray) -> complex | np.ndarray:
        inside = abs(np.real(i_s_dq)) + abs(np.imag(i_s_dq)) <= 10.5
        return np.where(inside, par.psi_s_dq(i_s_dq), np.nan)

    est_par = model.SaturatedSynchronousMachinePars(
        par.n_p, par.R_s, psi_s_dq_fcn=psi_s_dq_fcn
    )
    assert np.isnan(ControlLoci(est_par).compute_mtpv_current(10.0))


def test_characteristic_current_outside_domain() -> None:
    """An error is raised if the characteristic current is not found from the map."""
    par = ipmsm_par()
    i_s_char = par.psi_f / par.L_d

    def psi_s_dq_fcn(i_s_dq: complex | np.ndarray) -> complex | np.ndarray:
        hole = (abs(np.real(i_s_dq) + i_s_char) < 0.15) & (abs(np.imag(i_s_dq)) < 0.2)
        return np.where(hole, np.nan, par.psi_s_dq(i_s_dq))

    est_par = model.SaturatedSynchronousMachinePars(
        par.n_p, par.R_s, psi_s_dq_fcn=psi_s_dq_fcn
    )
    with pytest.raises(ValueError, match="Characteristic current"):
        ControlLoci(est_par).compute_mtpv_locus(20.0)


def test_zero_field_weakening_gain() -> None:
    """The field-weakening gain zero is used as such."""
    ref_gen = im_control.CurrentReferenceGenerator(im_par(), 1.04, 10.6, k_fw=0)
    assert ref_gen.k_fw == 0


def test_controllers_store_arguments() -> None:
    """The controllers and their parts keep their arguments as attributes of the same
    name, e.g., for exporting the controllers."""
    stored, T_s = assert_arguments_stored, 1e-4
    limits: dict[str, Any] = {"i_s_max": 6.5, "k_u": 0.8}
    sm_limits = limits | {"psi_s_min": 0.3, "psi_s_max": 0.8}
    sm_limits |= {"k_mtpv": 0.7, "alpha_ref": 100.0}
    im_limits = limits | {"psi_s_nom": 0.9}
    adaptation = im_control.StatorResistanceAdaptation(psi_r_min=0.5)
    cases: list[tuple[Any, ...]] = [
        (
            sm_control,
            ipmsm_par(),
            {"ReferenceGenerator": sm_limits, "ReferenceGeneratorOnline": sm_limits},
            {"k_o": abs, "k_f": float, "c_q": 0.9},
            {"alpha_o": 400.0, "k_o": abs},
        ),
        (
            im_control,
            im_par(),
            {
                "FluxReferenceGenerator": im_limits | {"tau_M_max": 10.0, "k_b": 0.7},
                "CurrentReferenceGenerator": im_limits
                | {"w_s_nom": 300.0, "k_fw": 10.0},
            },
            {"k_o": complex, "R_s_adaptation": adaptation},
            {"k_o": complex},
        ),
    ]
    for control, par, reference_gens, k_o, k_o_vhz in cases:
        flux_gen, current_gen = (
            stored(getattr(control, name), par=par, **kwargs)
            for name, kwargs in reference_gens.items()
        )
        observer_gains = {"sensorless": False, "alpha_o": 300.0, "J": 0.015} | k_o
        observer = stored(control.SpeedFluxObserver, par=par, **observer_gains, T_s=T_s)
        current_ctrl = stored(
            control.CurrentController, par=par, alpha_c=900.0, alpha_i=500.0
        )
        gains = {"alpha_tau": 300.0, "alpha_psi": 200.0}
        flux_torque_ctrl = stored(
            control.FluxTorqueController, par=par, **gains, alpha_i=100.0
        )
        stored(control.DiscreteCurrentController, par=par, alpha_c=900.0, T_s=T_s)
        shared = {"par": par, "observer": observer, "T_s": T_s}
        stored(
            control.CurrentVectorController,
            reference_gen=current_gen,
            current_ctrl=current_ctrl,
            **shared,
        )
        stored(
            control.FluxVectorController,
            reference_gen=flux_gen,
            flux_torque_ctrl=flux_torque_ctrl,
            **shared,
        )
        vhz_gains = gains | {"alpha_f": 5.0} | k_o_vhz
        vhz_ctrl = stored(
            control.ObserverBasedVHzController,
            par=par,
            reference_gen=flux_gen,
            **vhz_gains,
            T_s=T_s,
        )
        # The observer gain is passed on
        assert observer.flux_observer.k_o is observer.k_o
        assert vhz_ctrl.observer.k_o is vhz_ctrl.k_o
        # Default gains
        assert control.CurrentController(par, alpha_c=900).alpha_i == 900
        law = control.FluxTorqueController(par, alpha_tau=300)
        assert (law.alpha_psi, law.alpha_i) == (300, 300)
    injection: dict[str, Any] = {"U_inj": 100.0, "N_inj": 2, "alpha_o": 300.0}
    injection |= {"J": 0.015, "T_s": T_s}
    stored(sm_control.SignalInjectionObserver, par=ipmsm_par(), **injection)
    tests = (PulseTest(u_d=200, i_d_max=5),)
    stored(PulseTestController, tests=tests, theta=0.1, t_pause=0.01, T_s=T_s)
    steps = (CurrentStep(0, 0.01),)
    stored(
        SingleAxisTestController, steps=steps, L=0.05, alpha_c=100.0, theta=0.1, T_s=T_s
    )
    ctrl = sm_control.SpeedController(J=0.015, alpha_s=25.0)
    assert (ctrl.J, ctrl.alpha_s, ctrl.alpha_i, ctrl.u_max) == (0.015, 25.0, 25.0, inf)
    ctrl = sm_control.SpeedController(J=0.015, alpha_s=25.0, alpha_i=5.0, tau_M_max=14)
    assert (ctrl.J, ctrl.alpha_s, ctrl.alpha_i, ctrl.u_max) == (0.015, 25.0, 5.0, 14)
