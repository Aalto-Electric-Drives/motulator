"""Tests for the standstill identification of the voltage error of the converter."""

from math import pi, sqrt

import numpy as np
import pytest

from motulator.drive import model, utils
from motulator.drive.commissioning import (
    ConverterVoltageError,
    CurrentStep,
    SingleAxisTestController,
    StandstillTestControlSystem,
    fit_converter_voltage_error,
    get_dc_step_data,
)


def simulate(
    steps: list[CurrentStep], theta: float, sensors: model.DriveSensors | None = None
) -> tuple[model.SimulationResults, ConverterVoltageError]:
    """Simulate the current steps and return the actual voltage error."""
    # Saturation model of a 2.2-kW SyRM, whose rotor is locked
    i_s_dq_fcn = utils.SaturationModelSyRM(
        a_d0=2.41, a_dd=1.47, S=5, a_q0=12.8, a_qq=17.0, T=1, a_dq=13.2, U=1, V=0
    )
    par = model.SaturatedSynchronousMachinePars(n_p=2, R_s=3.6, i_s_dq_fcn=i_s_dq_fcn)
    # The dead time adds u_dc*t_d/(2*T_s) to the threshold voltage
    act = ConverterVoltageError(
        u_delta=1.0 + 540 * 2e-6 / (2 * 250e-6), sign=utils.SmoothSign(0.2)
    )
    converter = model.VoltageSourceConverter(
        u_dc=540, modulator=model.ZOH(t_d=2e-6), u_th=1.0, sign=act.sign
    )
    mdl = model.Drive(
        model.SynchronousMachine(par),
        model.MechanicalSystem(J=1e3),
        converter,
        sensors=sensors,
    )
    test_ctrl = SingleAxisTestController(steps, L=0.1, theta=theta)
    ctrl = StandstillTestControlSystem(test_ctrl)
    sim = model.Simulation(mdl, ctrl, show_progress=False)
    return sim.simulate(t_stop=test_ctrl.duration), act


def test_fit_converter_voltage_error() -> None:
    """The resistance and the voltage error are recovered from exact samples."""
    err = ConverterVoltageError(u_delta=3.0, sign=utils.SmoothSign(0.4))
    # Linear below the threshold current and approaching u_delta above it
    np.testing.assert_allclose(err.sign(np.array([-0.2, 0.4, 0.8])), [-0.25, 0.5, 0.75])
    # Along the β axis, phase b carries the current sqrt(3)/2*i and has the voltage
    # error at this current, which is sqrt(3)/2 times the voltage error along the axis
    np.testing.assert_allclose(err.voltage(0.8j / sqrt(3)), 2j / sqrt(3) * 1.5)
    # The duty-ratio error for the compensation by the PWM
    i_abc, d_abc = np.array([0.4, -0.2, -0.2]), np.array([0.6, 0.4, 0.4])
    np.testing.assert_allclose(
        err(i_abc, d_abc, 540, 1e-4), [1.5 / 540, -0.75 / 540, -0.75 / 540]
    )
    i = np.array([0.2, 0.5, 1.0, 2.0, 5.0, 10.0])
    for theta in (pi / 2, 0, 0.4):
        i_s = i * np.exp(1j * theta)
        R_s, fit = fit_converter_voltage_error(i_s, 0.93 * i_s + err.voltage(i_s))
        assert R_s == pytest.approx(0.93, rel=1e-4)
        assert fit.u_delta == pytest.approx(err.u_delta, rel=1e-4)
        assert fit.sign.i_th == pytest.approx(0.4, rel=1e-4)
    assert isinstance(fit.u_delta, float)
    # The residual has a narrow minimum if the currents are far from the threshold
    i_s = np.array([0.02, 0.04, 0.9, 0.95, 1.0]) * np.exp(0.2j)
    err = ConverterVoltageError(u_delta=3.0, sign=utils.SmoothSign(0.45))
    R_s, fit = fit_converter_voltage_error(i_s, 0.93 * i_s + err.voltage(i_s))
    assert R_s == pytest.approx(0.93, rel=1e-4)
    assert fit.sign.i_th == pytest.approx(0.45, rel=1e-4)
    with pytest.raises(ValueError, match="three different magnitudes"):
        fit_converter_voltage_error(i[:2], 0.93 * i[:2])
    with pytest.raises(ValueError, match="threshold current must be positive"):
        utils.SmoothSign(0)
    # Below the threshold current, and with an ideal converter, the DC voltages are
    # proportional to the currents
    i_s = 1j * np.array([0.1, 0.2, 0.3, 0.4])
    err = ConverterVoltageError(u_delta=3.0, sign=utils.SmoothSign(2.0))
    for u_s in (0.93 * i_s + err.voltage(i_s), 0.93 * i_s):
        with pytest.raises(ValueError, match="do not identify the threshold current"):
            fit_converter_voltage_error(i_s, u_s)

    # A saturating direction is constant above the threshold current, which all the
    # phase currents exceed along the α axis
    def saturating(x):
        return np.clip(x, -1, 1)

    err = ConverterVoltageError(u_delta=3.0, sign=utils.SmoothSign(0.4, saturating))
    i_s = np.array([1.0, 2.0, 3.0, 4.0])
    with pytest.raises(ValueError, match="do not identify the threshold current"):
        fit_converter_voltage_error(i_s, 0.93 * i_s + err.voltage(i_s), saturating)

    # Another current-direction function
    def shape(x):
        return 2 / pi * np.arctan(x)

    err = ConverterVoltageError(u_delta=3.0, sign=utils.SmoothSign(0.4, shape))
    i_s = 1j * i
    R_s, fit = fit_converter_voltage_error(i_s, 0.93 * i_s + err.voltage(i_s), shape)
    assert R_s == pytest.approx(0.93, rel=1e-4)
    assert fit.u_delta == pytest.approx(err.u_delta, rel=1e-4)
    assert fit.sign.i_th == pytest.approx(0.4, rel=1e-4)


@pytest.mark.parametrize("theta", [pi / 2, 0.3])
def test_converter_voltage_error(theta: float) -> None:
    """The voltage error is identified from the DC values of a current staircase."""
    i = np.array([0.1, 0.3, 0.6, 1.2, 3.0, 6.0])
    res, act = simulate([CurrentStep(i_k, 0.2) for i_k in i], theta)
    data = get_dc_step_data(res.ctrl)
    np.testing.assert_allclose(data.i_s, i * np.exp(1j * theta), rtol=1e-3)
    R_s, fit = fit_converter_voltage_error(data.i_s, data.u_s)
    assert R_s == pytest.approx(3.6, rel=0.01)
    assert fit.u_delta == pytest.approx(act.u_delta, rel=0.02)
    assert fit.sign.i_th == pytest.approx(act.sign.i_th, rel=0.02)


def test_current_offset() -> None:
    """Steps in both directions cancel the effect of a current offset."""
    # Offset of 0.05 A in phase b, which carries the current sqrt(3)/2*i_s
    sensors = model.DriveSensors(i_c=model.Sensor(offset=[0, 0.05, 0]))
    steps = [CurrentStep(sign * 0.3, 0.2) for sign in (1, -1)]
    res, act = simulate(steps, theta=pi / 2, sensors=sensors)
    data = get_dc_step_data(res.ctrl)
    np.testing.assert_allclose(data.i_s, [0.3j], rtol=1e-3)
    np.testing.assert_allclose(data.u_s, 3.6 * 0.3j + act.voltage(data.i_s), rtol=0.01)


def test_errors() -> None:
    """Unsettled currents are rejected."""
    # The current does not reach its reference within a step of one sampling period
    res, _ = simulate([CurrentStep(0.3, 250e-6), CurrentStep(0.6, 0.2)], theta=pi / 2)
    with pytest.raises(ValueError, match="step 0 did not reach its reference"):
        get_dc_step_data(res.ctrl)
