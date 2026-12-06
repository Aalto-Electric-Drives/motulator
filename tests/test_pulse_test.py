"""
Tests for the standstill identification with bipolar voltage pulse tests.

The pulse tests are simulated for a 2.2-kW SyRM, whose magnetic model is the algebraic
saturation model with the parameters of [#Hin2017]_, and for the 5.6-kW PM-SyRM of the
examples, whose magnetic model is the saturation model with the rotor bridges or the
GradNet current map. The model fitted to the samples is compared with the model of the
machine.

References
----------
.. [#Hin2017] Hinkkanen, Pescetto, Mölsä, Saarakkala, Pellegrino, Bojoi, "Sensorless
   self-commissioning of synchronous reluctance motors at standstill without rotor
   locking," IEEE Trans. Ind. Appl., 2017, https://doi.org/10.1109/TIA.2016.2644624

"""

from dataclasses import asdict
from pathlib import Path

import numpy as np
import pytest

import motulator.drive.gradnet as gn
from motulator.drive import model, utils
from motulator.drive.commissioning import (
    CurrentStep,
    PulseTest,
    PulseTestController,
    PulseTestData,
    SingleAxisTestController,
    StandstillTestControlSystem,
    estimate_d_axis,
    fit_pmsyrm_saturation_model,
    fit_saturation_model,
    fit_stator_resistance,
    get_flux_integration_data,
    get_pulse_test_data,
    resolve_pm_polarity,
)

J_LOCKED = 1e3  # Inertia (kgm²) that keeps the rotor practically at standstill


def syrm_map() -> utils.SaturationModelSyRM:
    """Saturation model of the 2.2-kW SyRM, Table II of [#Hin2017]_."""
    return utils.SaturationModelSyRM(
        a_d0=2.41, a_dd=1.47, S=5, a_q0=12.8, a_qq=17.0, T=1, a_dq=13.2, U=1, V=0
    )


def syrm_tests() -> list[PulseTest]:
    """Test voltages and current limits of [#Hin2017]_."""
    return [
        PulseTest(u_d=200, i_d_max=20),
        PulseTest(u_q=200, i_q_max=14),
        PulseTest(u_d=200, u_q=200, i_d_max=20, i_q_max=8),
    ]


def pmsyrm_map() -> utils.SaturationModelPMSyRM:
    """Saturation model of the 5.6-kW PM-SyRM of the examples."""
    return utils.SaturationModelPMSyRM(
        a_d0=3.96,
        a_dd=28.5,
        S=4,
        a_q0=5.89,
        a_qq=2.67,
        T=6,
        a_dq=41.5,
        U=1,
        V=1,
        a_b=81.75,
        a_bp=1,
        k_q=0.1,
        psi_n=0.804,
        W=2,
    )


def pmsyrm_tests() -> list[PulseTest]:
    """Pulse tests of the 5.6-kW PM-SyRM, the current limits being 20 A."""
    return [
        PulseTest(u_d=200, i_d_max=20),
        PulseTest(u_q=200, i_q_max=20, k_pre=0.6),
        PulseTest(u_d=200, u_q=200, i_d_max=20, i_q_max=12, k_pre=0.6),
    ]


def run_tests(
    curr_map: utils.SaturationModelBase,
    R_s: float,
    J: float,
    tests: list[PulseTest],
    psi_f: float = 0.0,
    J_est: float | None = None,
    t_stop: float = 0.3,
) -> tuple[model.SimulationResults, PulseTestData]:
    """Simulate the pulse tests of a drive, with the sampling period of 100 µs."""
    par = model.SaturatedSynchronousMachinePars(n_p=2, R_s=R_s, i_s_dq_fcn=curr_map)
    mdl = model.Drive(
        model.SynchronousMachine(par),
        model.MechanicalSystem(J=J),
        model.VoltageSourceConverter(u_dc=540),
    )
    ctrl = StandstillTestControlSystem(PulseTestController(tests, T_s=100e-6))
    res = model.Simulation(mdl, ctrl, show_progress=False).simulate(t_stop=t_stop)
    return res, get_pulse_test_data(res.ctrl, psi_f=psi_f, n_p=2, J=J_est)


def baldor_map() -> gn.CurrentMap:
    """GradNet current map of the 5.6-kW PM-SyRM of the examples."""
    path = Path(__file__).parents[1] / "examples/drive/flux_vector/trained_models"
    return gn.CurrentMap(
        gn.load_gradnet(path / "baldor_meas_curr_map_squareplus_d12_sub10.npz")
    )


def baldor_par() -> model.SaturatedSynchronousMachinePars:
    """Parameters of the 5.6-kW PM-SyRM of the examples."""
    return model.SaturatedSynchronousMachinePars(2, R_s=0.63, i_s_dq_fcn=baldor_map())


def continue_simulation(
    mdl: model.Drive, ctrl: StandstillTestControlSystem, duration: float
) -> model.SimulationResults:
    """Continue the simulation of the drive with another control system."""
    sim = model.Simulation(mdl, ctrl, show_progress=False, t_start=mdl.t0)
    return sim.simulate(t_stop=mdl.t0 + duration)


def d_axis(mdl: model.Drive, i_max: float, pm: bool) -> tuple[float, float]:
    """
    Estimate the d axis modulo pi from pulse tests along the α and β axes.

    Returns the estimate and the rotor angle at the end of the tests.

    """
    tests = [PulseTest(u_d=200, i_d_max=i_max), PulseTest(u_q=200, i_q_max=i_max)]
    ctrl = StandstillTestControlSystem(PulseTestController(tests, T_s=100e-6))
    res = continue_simulation(mdl, ctrl, 0.1)
    data = get_pulse_test_data(res.ctrl)
    theta_m = np.interp(data.t[-1], res.mdl.t, res.mdl.machine.theta_m)
    return estimate_d_axis(data, pm=pm), float(theta_m)


def angle_error(theta: float, theta_ref: float, period: float = 2 * np.pi) -> float:
    """Difference of two angles, wrapped into [-period/2, period/2)."""
    return float((theta - theta_ref + period / 2) % period - period / 2)


def rms_error(fit, curr_map, psi_s_dq: np.ndarray) -> float:
    """RMS difference (A) of the currents of two models."""
    return float(np.sqrt(np.mean(np.abs(fit(psi_s_dq) - curr_map(psi_s_dq)) ** 2)))


# %%
def test_syrm_locked_rotor() -> None:
    """With a locked rotor, the resistance and the model are recovered."""
    curr_map = syrm_map()
    _, data = run_tests(curr_map, R_s=3.6, J=J_LOCKED, tests=syrm_tests())
    assert data.R_s == pytest.approx(3.6, rel=0.01)
    # About 300 samples per cycle of the d-axis test, as in [#Hin2017]_
    assert 500 < np.sum(data.test == 0) < 700
    fit = fit_saturation_model(data.i_s_dq, data.psi_s_dq)
    assert fit.S == 5
    for name in ("a_d0", "a_dd", "a_q0", "a_qq", "a_dq"):
        assert getattr(fit, name) == pytest.approx(getattr(curr_map, name), rel=0.01)


def test_syrm_free_rotor() -> None:
    """With a free rotor, the rotor stays almost still and the model is accurate."""
    curr_map = syrm_map()
    res, data = run_tests(curr_map, R_s=3.6, J=0.007, tests=syrm_tests())
    # Electrical rotor angle during the tests
    t_end = res.ctrl.t[res.ctrl.ref.test >= 0][-1]
    theta_m = res.mdl.machine.theta_m[res.mdl.t <= t_end]
    assert np.max(np.abs(theta_m)) < np.radians(10)
    # Currents of the fitted model in the range of the tests, the limits being 20 A
    fit = fit_saturation_model(data.i_s_dq, data.psi_s_dq)
    psi_d, psi_q = np.meshgrid(np.linspace(-1.6, 1.6, 33), np.linspace(-0.6, 0.6, 13))
    assert rms_error(fit, curr_map, psi_d + 1j * psi_q) < 1.0
    # With the inertia given, the rotor angle is computed from the samples, and the
    # rotor movement does not affect the fitted model
    data = get_pulse_test_data(res.ctrl, n_p=2, J=0.007)
    theta_m = np.interp(data.t, res.mdl.t, res.mdl.machine.theta_m)
    assert np.max(np.abs(data.theta_m - theta_m)) < np.radians(0.5)
    theta_m_end = res.mdl.machine.theta_m[-1]
    assert abs(angle_error(data.theta_m_end, theta_m_end)) < np.radians(0.5)
    fit = fit_saturation_model(data.i_s_dq, data.psi_s_dq)
    for name in ("a_d0", "a_dd", "a_q0", "a_qq", "a_dq"):
        assert getattr(fit, name) == pytest.approx(getattr(curr_map, name), rel=0.02)


def test_pmsyrm_locked_rotor() -> None:
    """With a locked rotor and the PM flux given, the model with PMs is recovered."""
    curr_map = pmsyrm_map()
    psi_f = model.SaturatedSynchronousMachinePars(2, 0.63, curr_map).psi_f
    _, data = run_tests(curr_map, 0.63, J_LOCKED, pmsyrm_tests(), psi_f=psi_f)
    fit = fit_pmsyrm_saturation_model(data.i_s_dq, data.psi_s_dq)
    # One percent of the current limits
    assert rms_error(fit, curr_map, data.psi_s_dq) < 0.2


def test_pmsyrm_fit() -> None:
    """The saturation model of the PM-SyRM is recovered from its samples."""
    curr_map = pmsyrm_map()
    rng = np.random.default_rng(0)
    # On the second grid, psi_n = 0.804 Vs is above the flux linkage magnitudes
    for d_max, q_max in ((0.9, 0.9), (0.65, 0.3)):
        psi_d, psi_q = np.meshgrid(
            np.linspace(0.15 * (d_max < 0.9), d_max, 10), np.linspace(-q_max, q_max, 10)
        )
        psi_s_dq = psi_d + 1j * psi_q
        i_s_dq = np.asarray(curr_map(psi_s_dq))
        # Errors at the level of rounding must not change the fit
        errors = [
            np.zeros(i_s_dq.shape),
            *1e-13 * rng.standard_normal((3, *i_s_dq.shape)),
        ]
        for e in errors:
            fit = fit_pmsyrm_saturation_model(i_s_dq * (1 + e), psi_s_dq)
            for name, value in asdict(curr_map).items():
                assert getattr(fit, name) == pytest.approx(value, rel=1e-3)
    with pytest.raises(ValueError, match="must match"):
        fit_pmsyrm_saturation_model(np.ones(1, dtype=complex), psi_s_dq)


def test_pmsyrm_free_rotor() -> None:
    """The samples and the fit of a PM machine with a free rotor are accurate."""
    curr_map = baldor_map()
    psi_f = model.SaturatedSynchronousMachinePars(2, 0.63, curr_map).psi_f
    res, data = run_tests(curr_map, 0.63, 0.05, pmsyrm_tests(), psi_f=psi_f, J_est=0.05)
    assert data.R_s == pytest.approx(0.63, rel=0.02)
    # The torque due to the PMs moves the rotor only slightly
    theta_m = np.interp(data.t, res.mdl.t, res.mdl.machine.theta_m)
    assert np.max(np.abs(theta_m)) < np.radians(5)
    assert np.max(np.abs(data.theta_m - theta_m)) < np.radians(0.5)
    # After the tests, the current induced by the PMs brakes the rotor
    theta_m_end = res.mdl.machine.theta_m[-1]
    assert abs(angle_error(data.theta_m_end, theta_m_end)) < np.radians(0.5)
    # Currents of the samples and of the current map, the limits being 20 A
    err = np.abs(curr_map(data.psi_s_dq) - data.i_s_dq)
    assert np.sqrt(np.mean(err**2)) < 0.5
    # The weighted fit is accurate at low currents, where the q-axis current divided
    # by a small q-axis flux linkage is the inverse incremental inductance
    fit = fit_pmsyrm_saturation_model(data.i_s_dq, data.psi_s_dq)
    psi_s_dq = 0.5 + 1e-4j
    i_q, i_q_act = np.imag(fit(psi_s_dq)), np.imag(curr_map(psi_s_dq))
    assert i_q == pytest.approx(i_q_act, rel=0.03)


# %%
def test_syrm_d_axis() -> None:
    """The d axis of a SyRM is found from the saliency at low currents."""
    par = model.SaturatedSynchronousMachinePars(n_p=2, R_s=3.6, i_s_dq_fcn=syrm_map())
    mdl = model.Drive(
        model.SynchronousMachine(par),
        model.MechanicalSystem(J=0.007),
        model.VoltageSourceConverter(u_dc=540),
    )
    mdl.machine.state.theta_m = 1.0
    theta_d, theta_m = d_axis(mdl, i_max=0.2, pm=False)  # 0.03 p.u.
    assert abs(angle_error(theta_d, theta_m, np.pi)) < np.radians(0.5)
    assert abs(angle_error(theta_m, 1.0)) < np.radians(0.1)


@pytest.mark.parametrize("theta_0", [-0.8, 2.0])
def test_pmsyrm_d_axis_and_polarity(theta_0: float) -> None:
    """The d axis and the direction of the PMs are found, the rotor turning slightly."""
    mdl = model.Drive(
        model.SynchronousMachine(baldor_par()),
        model.MechanicalSystem(J=0.05),
        model.VoltageSourceConverter(u_dc=540),
    )
    mdl.machine.state.theta_m = theta_0
    i_max = 1.2  # 0.1 p.u.
    theta_1, _ = d_axis(mdl, i_max, pm=True)
    # Positive and negative current steps of 0.05 p.u. along the estimated q axis
    steps = [
        CurrentStep(0, 0.005),
        CurrentStep(0.6, 0.04),
        CurrentStep(-0.6, 0.04),
        CurrentStep(0, 0.01),
    ]
    test_ctrl = SingleAxisTestController(steps, L=0.05, theta=theta_1 + np.pi / 2)
    continue_simulation(mdl, StandstillTestControlSystem(test_ctrl), test_ctrl.duration)
    theta_2, theta_m = d_axis(mdl, i_max, pm=True)
    assert abs(angle_error(theta_m, theta_0)) < np.radians(5)
    theta_d = resolve_pm_polarity(theta_1, theta_2)
    assert abs(angle_error(theta_d, theta_m)) < np.radians(1)


def test_syrm_parking_and_resistance() -> None:
    """A DC current parks a SyRM to the axis of the tests and gives the resistance."""
    par = model.SaturatedSynchronousMachinePars(n_p=2, R_s=3.6, i_s_dq_fcn=syrm_map())
    # Viscous friction damps the oscillation of the rotor
    mdl = model.Drive(
        model.SynchronousMachine(par),
        model.MechanicalSystem(J=0.007, B_L=0.5),
        model.VoltageSourceConverter(u_dc=540),
    )
    steps = [
        CurrentStep(0, 0.01),
        CurrentStep(2, 1),
        CurrentStep(0, 0.05),
        CurrentStep(4, 0.5),
    ]
    test_ctrl = SingleAxisTestController(steps, L=0.1, theta=0.5)
    ctrl = StandstillTestControlSystem(test_ctrl)
    res = continue_simulation(mdl, ctrl, test_ctrl.duration)
    assert abs(angle_error(res.mdl.machine.theta_m[-1], 0.5, np.pi)) < np.radians(1)
    data = get_flux_integration_data(res.ctrl)
    np.testing.assert_allclose(data.i_s, [2, 4], rtol=1e-3)
    assert fit_stator_resistance(data.i_s, data.u_s) == pytest.approx(3.6, rel=0.01)


# %%
def test_incomplete_test() -> None:
    """The samples of a test that has not been completed are not available."""
    with pytest.raises(ValueError, match="Test 0 was not completed"):
        run_tests(syrm_map(), R_s=3.6, J=J_LOCKED, tests=syrm_tests(), t_stop=0.05)


def test_polarity_without_rotation() -> None:
    """The direction of the PMs is not resolved if the rotor does not rotate."""
    with pytest.raises(ValueError, match="did not rotate enough"):
        resolve_pm_polarity(0.3, 0.3 + np.pi - np.radians(0.5))
