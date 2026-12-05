"""
Tests for the standstill identification of induction machines.

The tests of [#Mol2021]_ are simulated for the 5.6-kW induction machine of [#Mol2021]_,
with the saturable stator inductance and the cage impedance, and for a 2.2-kW induction
machine, whose parameters are based on the measured data in [#Qu2012]_ and whose rotor
time constant is shorter. The fitting functions are tested with exact samples.

References
----------
.. [#Mol2021] Mölsä, Tiitinen, Saarakkala, Peretti, Hinkkanen, "Standstill
   identification of an induction motor model including deep-bar and saturation
   characteristics," IEEE Trans. Ind. Appl., 2021,
   https://doi.org/10.1109/TIA.2021.3089458

.. [#Qu2012] Qu, Ranta, Hinkkanen, Luomi, "Loss-minimizing flux level control of
   induction motor drives," IEEE Trans. Ind. Appl., 2012,
   https://doi.org/10.1109/TIA.2012.2190818

"""

from collections.abc import Sequence
from math import pi

import numpy as np
import pytest

from motulator.drive import model, utils
from motulator.drive.commissioning import (
    CurrentStep,
    ImpedanceData,
    SingleAxisTestController,
    SinusoidalStep,
    StandstillTestControlSystem,
    fit_rotor_impedance,
    fit_stator_inductance,
    fit_stator_resistance,
    get_flux_integration_data,
    get_impedance_data,
    get_leakage_data,
    rotor_branch_impedance,
)

# 5.6-kW machine of [#Mol2021]_
BASE_6KW = utils.BaseValues.from_nominal(
    utils.NominalValues(U=460, I=9.5, f=60, P=5.6e3, tau=5.6e3 / (2 * pi * 1770 / 60)),
    n_p=2,
)
L_S_6KW = utils.StatorInductance(L_su=0.1857, c=1.4, S=6)
CAGE_6KW = model.CageImpedance(R=[0.64, 2.1], L=[3.6e-3])
L_ELL_6KW = 12.4e-3

# 2.2-kW machine of [#Qu2012]_
BASE_2KW = utils.BaseValues.from_nominal(
    utils.NominalValues(U=400, I=5, f=50, P=2.2e3, tau=14.6), n_p=2
)
L_S_2KW = utils.StatorInductance(L_su=0.34, c=1 / 0.84, S=7)


def simulate(
    par: model.InductionMachinePars,
    steps: Sequence[CurrentStep | SinusoidalStep],
    L: float,
    converter: model.VoltageSourceConverter | None = None,
    sensors: model.DriveSensors | None = None,
    t_stop: float | None = None,
) -> model.SimulationResults:
    """Simulate the tests, by default until they are completed."""
    mdl = model.Drive(
        model.InductionMachine(par),
        model.MechanicalSystem(J=0.1),
        converter if converter is not None else model.VoltageSourceConverter(540),
        sensors=sensors,
    )
    test_ctrl = SingleAxisTestController(steps, L=L)
    ctrl = StandstillTestControlSystem(test_ctrl)
    sim = model.Simulation(mdl, ctrl, show_progress=False)
    return sim.simulate(t_stop=test_ctrl.duration if t_stop is None else t_stop)


# %%
def test_flux_integration() -> None:
    """The flux linkage and the resistance are identified despite the dead time."""
    base = BASE_2KW
    par = model.InductionMachinePars(n_p=2, R_s=3.7, R_r=2.5, L_ell=0.023, L_s=L_S_2KW)

    def smooth_sign(i):
        return 2 / pi * np.arctan(i / (0.03 * base.i))

    converter = model.VoltageSourceConverter(
        u_dc=540, modulator=model.ZOH(t_d=2e-6), u_th=1.0, sign=smooth_sign
    )
    # The first test begins at the beginning of the tests
    steps = [CurrentStep(i * base.i, t) for i, t in ((0.5, 2), (0, 1), (1, 2), (0, 1))]
    res = simulate(par, steps, 0.2 * base.L, converter)
    assert np.max(np.abs(res.mdl.mechanics.w_M)) == 0
    data = get_flux_integration_data(res.ctrl)
    np.testing.assert_allclose(data.i_s, [0.5 * base.i, base.i], rtol=1e-3)
    np.testing.assert_allclose(data.psi_s, L_S_2KW.flux(data.i_s), rtol=0.01)
    # The incremental resistance of the converter is small at these currents
    R_s = fit_stator_resistance(data.i_s, data.u_s)
    assert R_s == pytest.approx(3.7, rel=0.03)


def test_current_offset() -> None:
    """The tests in both directions cancel the effect of a current offset."""
    base = BASE_2KW
    par = model.InductionMachinePars(n_p=2, R_s=3.7, R_r=2.5, L_ell=0.023, L_s=L_S_2KW)
    # Offset of 0.02 p.u. in phase a, i.e., of 0.0133 p.u. along the axis of the tests
    sensors = model.DriveSensors(i_c=model.Sensor(offset=[0.02 * base.i, 0, 0]))
    steps = [CurrentStep(0, 0.2)]
    for sign in (1, -1):
        steps += [CurrentStep(sign * base.i, 2), CurrentStep(0, 1)]
    res = simulate(par, steps, 0.2 * base.L, sensors=sensors)
    data = get_flux_integration_data(res.ctrl)
    np.testing.assert_allclose(data.i_s, [base.i], rtol=1e-3)
    np.testing.assert_allclose(data.psi_s, L_S_2KW.flux(data.i_s), rtol=0.005)


def test_rotor_impedance() -> None:
    """The cage impedance and the leakage inductance are identified."""
    base = BASE_6KW
    par = model.InductionMachinePars(
        n_p=2, R_s=0.93, R_r=CAGE_6KW, L_ell=L_ELL_6KW, L_s=L_S_6KW
    )
    steps: list[CurrentStep | SinusoidalStep] = [
        CurrentStep(0, 0.01),
        CurrentStep(0.4 * base.i, 1.6),
    ]
    steps += [
        SinusoidalStep(f, 0.008 * base.psi * 2 * pi * f, N=5, N_settle=3)
        for f in (10, 40, 100)
    ]
    res = simulate(par, steps, 0.2 * base.L)
    # The step to the DC bias is not a flux-integration test
    with pytest.raises(ValueError, match="No flux-integration tests"):
        get_flux_integration_data(res.ctrl)
    data = get_impedance_data(res.ctrl)
    np.testing.assert_allclose(data.f, [10, 40, 100])
    np.testing.assert_allclose(data.i_s, 0.4 * base.i, rtol=0.01)
    Z_0 = rotor_branch_impedance(data, 0.93, L_S_6KW)
    w = 2 * pi * data.f
    np.testing.assert_allclose(Z_0, CAGE_6KW.Z(1j * w) + 1j * w * L_ELL_6KW, rtol=0.01)
    cage, L_ell = fit_rotor_impedance(data.f, Z_0)
    np.testing.assert_allclose(cage.R, CAGE_6KW.R, rtol=0.03)
    np.testing.assert_allclose(cage.L, CAGE_6KW.L, rtol=0.03)
    assert L_ell == pytest.approx(L_ELL_6KW, rel=0.01)


def test_fit_stator_inductance() -> None:
    """The stator inductance is recovered from exact samples, also for a given S."""
    i_s = np.array([0.15, 0.3, 0.5, 0.75, 1.0, -0.5, -1.0]) * BASE_6KW.i
    fit = fit_stator_inductance(i_s, L_S_6KW.flux(i_s))
    assert fit.S == L_S_6KW.S
    assert fit.L_su == pytest.approx(L_S_6KW.L_su, rel=1e-6)
    assert fit.c == pytest.approx(L_S_6KW.c, rel=1e-6)
    # Two flux magnitudes determine the coefficients of a given exponent
    i_s = np.array([0.5, 1.0]) * BASE_6KW.i
    fit = fit_stator_inductance(i_s, L_S_6KW.flux(i_s), S=(L_S_6KW.S,))
    assert fit.L_su == pytest.approx(L_S_6KW.L_su, rel=1e-6)
    assert fit.c == pytest.approx(L_S_6KW.c, rel=1e-6)


def test_fit_resistance_and_rotor_impedance() -> None:
    """The resistance and the rotor impedance are recovered from exact samples."""
    i_s = np.array([2.0, 4.0, -3.0])
    R_s = fit_stator_resistance(i_s, 0.93 * i_s + 4.0 * np.sign(i_s))
    assert R_s == pytest.approx(0.93)
    f = np.array([10, 20, 40, 50, 80, 100])
    w = 2 * pi * f
    cage, L_ell = fit_rotor_impedance(f, CAGE_6KW.Z(1j * w) + 1j * w * L_ELL_6KW)
    np.testing.assert_allclose(cage.R, CAGE_6KW.R, rtol=1e-6)
    np.testing.assert_allclose(cage.L, CAGE_6KW.L, rtol=1e-6)
    assert L_ell == pytest.approx(L_ELL_6KW, rel=1e-6)
    cage, L_ell = fit_rotor_impedance(f, 2.5 + 1j * w * 0.023, order=0)
    np.testing.assert_allclose(cage.R, [2.5])
    assert L_ell == pytest.approx(0.023)


def test_rotor_branch_impedance() -> None:
    """The rotor-branch impedance is solved from the stator impedance."""
    i_s = np.array([5.0, 5.0])
    f = np.array([10.0, 100.0])
    s = 2j * pi * f
    Z_0 = CAGE_6KW.Z(s) + s * L_ELL_6KW
    Z_m = s * L_S_6KW.incremental(L_S_6KW.flux(i_s))
    Z_s = 0.93 + Z_m * Z_0 / (Z_m + Z_0)
    data = ImpedanceData(f=f, i_s=i_s, i_1=np.array([1.0, 2.0]), Z_s=Z_s)
    np.testing.assert_allclose(rotor_branch_impedance(data, 0.93, L_S_6KW), Z_0)
    leak = get_leakage_data(data, 0.93, L_S_6KW, CAGE_6KW)
    np.testing.assert_allclose(leak.L_ell, L_ELL_6KW)
    np.testing.assert_allclose(leak.i_r, np.abs(Z_m / (Z_m + Z_0)) * data.i_1)


def test_errors() -> None:
    """Invalid steps and incomplete tests are rejected."""
    with pytest.raises(ValueError, match="first step must be a current step"):
        SingleAxisTestController([SinusoidalStep(10, 1)], L=0.01)
    with pytest.raises(ValueError, match="u_1, and N must be positive"):
        SinusoidalStep(10, 0)
    with pytest.raises(ValueError, match="two different magnitudes"):
        fit_stator_resistance(np.array([2.0, -2.001]), np.array([4.0, -4.0]))
    i_s = np.array([3.0, 6.0, -6.001])
    with pytest.raises(ValueError, match="three different magnitudes"):
        fit_stator_inductance(i_s, L_S_6KW.flux(i_s))
    i_s = np.array([1.0, 2.0, 3.0])
    with pytest.raises(ValueError, match="three different magnitudes"):
        fit_stator_inductance(i_s, np.array([0.5, 1.0, 1.0]))
    with pytest.raises(ValueError, match="two different magnitudes"):
        fit_stator_inductance(i_s[:2], np.array([1.0, 1.0]), S=(6,))
    with pytest.raises(ValueError, match="do not determine the stator inductance"):
        fit_stator_inductance(-i_s, np.array([0.5, 1.0, 1.5]))
    with pytest.raises(ValueError, match="three different frequencies"):
        fit_rotor_impedance(np.array([10.0, 10.0, 20.0]), np.ones(3, complex))
    with pytest.raises(ValueError, match="Positive frequencies"):
        fit_rotor_impedance(np.array([0.0]), np.array([2.5 + 0j]), order=0)
    f, Z_0 = np.array([10.0, 20.0, 40.0]), np.array([-0.05, 0.6, 0.9])
    with pytest.raises(ValueError, match="resistive parts of the impedances"):
        fit_rotor_impedance(f, Z_0)
    # A resistance is fitted to noisy impedances with a positive mean resistive part
    cage, _ = fit_rotor_impedance(f, Z_0, order=0)
    assert cage.R[0] == pytest.approx(np.mean(Z_0))
    with pytest.raises(ValueError, match="mean resistive part"):
        fit_rotor_impedance(f, Z_0 - 1, order=0)
    par = model.InductionMachinePars(n_p=2, R_s=3.7, R_r=2.5, L_ell=0.023, L_s=0.34)
    res = simulate(par, [CurrentStep(0, 0.01), CurrentStep(5, 0.1)], 0.02, t_stop=0.05)
    with pytest.raises(ValueError, match="Step 1 was not completed"):
        get_flux_integration_data(res.ctrl)
    # The DC voltage of the converter does not suffice for the current
    res = simulate(par, [CurrentStep(0, 0.01), CurrentStep(200, 0.02)], 0.02)
    with pytest.raises(ValueError, match="current of step 1 did not reach"):
        get_flux_integration_data(res.ctrl)
    # The current sensor measures only noise
    sensor = model.Sensor(gain=0, std=0.01, rng=np.random.default_rng(seed=1))
    steps = [CurrentStep(0, 0.01), SinusoidalStep(100, 5, N=5, N_settle=1)]
    res = simulate(par, steps, 0.02, sensors=model.DriveSensors(i_c=sensor))
    with pytest.raises(ValueError, match="step 1 has no measurable sinusoid"):
        get_impedance_data(res.ctrl)
