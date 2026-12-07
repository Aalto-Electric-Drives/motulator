"""
5.6-kW PM-SyRM, standstill identification, FVC
==============================================

This example simulates the self-commissioning of a 5.6-kW permanent-magnet synchronous
reluctance machine (PM-SyRM, Baldor ECS101M0H7EF4) with a free shaft. After the d axis
and the direction of the PMs are located, the stator resistance and the voltage error
of the converter are identified [#Bed2015]_, and a saturation model [#Lel2024]_ is
fitted to the flux linkages of bipolar voltage pulse tests [#Hin2017]_. The PM-flux
linkage, which induces no voltage at standstill, is estimated in a run of sensorless
flux-vector control (FVC) with the PM-flux adaptation [#Tuo2018]_. The model is then
refitted, compared with measured data, and used in sensorless FVC.

"""

# %%
from dataclasses import replace
from math import pi
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

import motulator.drive.control.sm as control
import motulator.drive.gradnet as gn
from motulator.drive import commissioning, model, utils

# %%
# Compute base values based on the nominal values.

nom = utils.NominalValues(U=460, I=8.8, f=60, P=5.6e3, tau=29.7)
base = utils.BaseValues.from_nominal(nom, n_p=2)

# %%
# Configure the system model using the GradNet current map [#Li2026]_ trained on the
# measured data. The friction is omitted, and the initial rotor angle is unknown to the
# control system. The converter has a dead time and a threshold voltage, whose voltage
# error is reduced at low currents by the output capacitance of the legs, see
# :doc:`/drive_examples/commissioning/plot_6kw_im_leakage_standstill`. The tests and the
# control use the same sampling period.

p = Path(__file__).resolve().parent if "__file__" in globals() else Path.cwd()
path = p.parent / "flux_vector/trained_models"
curr_map = gn.CurrentMap(
    gn.load_gradnet(path / "baldor_meas_curr_map_squareplus_d12_sub10.npz")
)
par = model.SaturatedSynchronousMachinePars(n_p=2, R_s=0.63, i_s_dq_fcn=curr_map)
T_s = 125e-6  # Sampling period (s) of the control system


def create_model(init: model.Drive | None = None) -> model.Drive:
    """Create the system model, in the state of the model `init` if given."""
    mdl = model.Drive(
        model.SynchronousMachine(par),
        model.MechanicalSystem(J=0.05),
        model.VoltageSourceConverter(
            u_dc=540,
            modulator=model.ZOH(t_d=2e-6),
            u_th=1.0,
            sign=utils.SmoothSign(0.03 * base.i),
        ),
    )
    if init is None:
        mdl.machine.state.theta_m = 2.0  # Electrical rotor angle (rad)
    else:
        mdl.set_states(init.get_states())
    return mdl


mdl = create_model()


def simulate(
    test_ctrl: commissioning.StandstillTestController,
    duration: float,
    d_err: commissioning.ConverterVoltageError | None = None,
) -> model.SimulationResults:
    """Continue the simulation with the test controller and the voltage error model."""
    pwm = control.PWM(d_err=d_err)
    ctrl = commissioning.StandstillTestControlSystem(test_ctrl, pwm)
    sim = model.Simulation(mdl, ctrl, show_progress=False, t_start=mdl.t0)
    return sim.simulate(t_stop=mdl.t0 + duration)


def estimate_angle() -> float:
    """Estimate the angle of the d axis modulo π, the current limits being 0.1 p.u."""
    i_max = 0.1 * base.i
    tests = [
        commissioning.PulseTest(u_d=200, i_d_max=i_max),
        commissioning.PulseTest(u_q=200, i_q_max=i_max),
    ]
    test_ctrl = commissioning.PulseTestController(tests, T_s=T_s)
    res = simulate(test_ctrl, 0.1)
    data = commissioning.get_pulse_test_data(res.ctrl, R_s=0)
    return commissioning.estimate_d_axis(data, pm=True)


# %%
# Estimate the direction of the d axis modulo π, where the d axis is the direction of
# the minimum incremental inductance. The resistive voltage drop is negligible at the
# low currents of these tests. Then, feed a positive and a negative current step of 0.05
# p.u. along the axis perpendicular to the estimated d axis. The PM torque turns the
# rotor by a few degrees, in the positive direction if the estimated d axis points to
# the PMs. The direction of the PMs is resolved from the rotation, which is estimated by
# repeating the estimation of the d axis.

theta_1 = estimate_angle()
steps = [
    commissioning.CurrentStep(0, 0.005),
    commissioning.CurrentStep(0.05 * base.i, 0.04),
    commissioning.CurrentStep(-0.05 * base.i, 0.04),
    commissioning.CurrentStep(0, 0.01),
]
test_ctrl = commissioning.SingleAxisTestController(
    steps, L=0.5 * base.L, T_s=T_s, theta=theta_1 + pi / 2
)
simulate(test_ctrl, test_ctrl.duration)
theta_d = commissioning.resolve_pm_polarity(theta_1, estimate_angle())
theta_m = (mdl.machine.state.theta_m.real + pi) % (2 * pi) - pi
print(f"d axis: {np.degrees(theta_d):.2f}° (actual {np.degrees(theta_m):.2f}°)")

# %%
# Identify the stator resistance and the voltage error of the converter from the DC
# voltages of a current staircase along the estimated d axis. The current is limited to
# 0.2 p.u., since the d axis is a stable equilibrium of the free rotor only at low
# currents, where the PM torque exceeds the reluctance torque.

steps = [
    commissioning.CurrentStep(i_s * base.i, 0.1)
    for i_s in (0.01, 0.02, 0.05, 0.1, 0.15, 0.2, 0)
]
test_ctrl = commissioning.SingleAxisTestController(
    steps, L=0.5 * base.L, T_s=T_s, theta=theta_d
)
res = simulate(test_ctrl, test_ctrl.duration)
dc = commissioning.get_dc_step_data(res.ctrl)
R_s, err = commissioning.fit_converter_voltage_error(dc.i_s, dc.u_s)
print(f"R_s: {R_s:.3f} Ω (actual {par.R_s}), u_delta: {err.u_delta:.2f} V")

# %%
# Simulate the tests in the coordinates fixed to the estimated d axis. The voltage error
# of the converter is compensated for. Due to the PMs, the q-axis current produces
# torque, which accelerates the free rotor. Therefore, the tests exciting the q axis
# begin and end with a lower q-axis pulse in the negative direction.

tests = [
    commissioning.PulseTest(u_d=200, i_d_max=1.6 * base.i),
    commissioning.PulseTest(u_q=200, i_q_max=1.6 * base.i, k_pre=0.6),
    commissioning.PulseTest(
        u_d=200, u_q=200, i_d_max=1.6 * base.i, i_q_max=base.i, k_pre=0.6
    ),
]
test_ctrl = commissioning.PulseTestController(tests, T_s=T_s, theta=theta_d)
res_tests = simulate(test_ctrl, 0.24, err)

# %%
# Compute the samples of the complete cycles. The inertia is known (see the speed
# controller below), but it is not used in computing the samples, so that the example
# shows the effect of the initial and final q-axis pulses alone. The PM-flux linkage,
# which is the flux linkage at zero current, induces no voltage at standstill.
# Therefore, its rough estimate, here half of the actual value, is used.

data = commissioning.get_pulse_test_data(res_tests.ctrl, R_s, psi_f=0.5 * par.psi_f)
commissioning.plot_pulse_tests(res_tests, data, base)

# %%
# Fit the saturation model to the samples. In addition to the self- and cross-saturation
# of the d and q axes, the model includes the saturation of the rotor bridges. The fit
# emphasizes the samples at low currents, since sensorless control at light load is
# sensitive to the errors of the model at low currents.

fit = commissioning.fit_pmsyrm_saturation_model(data.i_s_dq, data.psi_s_dq)


def flux_map(fit: utils.SaturationModelPMSyRM) -> utils.MagneticModel:
    """Flux map of the fitted model."""
    psi_d_range = np.linspace(-0.25 * base.psi, 1.25 * base.psi, 256)
    psi_q_range = np.linspace(-1.25 * base.psi, 1.25 * base.psi, 256)
    return fit.as_magnetic_model(psi_d_range, psi_q_range).invert()


# %%
# Estimate the PM-flux linkage in a no-load run of sensorless FVC, using the flux map of
# the fitted model, the identified resistance, and the compensation for the voltage
# error of the converter, starting from the state of the machine and the mechanics at
# the end of the tests. The rotor angle estimate of the observer is initialized with the
# estimated angle of the d axis, the tests having turned the rotor by a few degrees.
# Above 0.2 p.u. speed, the observer estimates the PM-flux linkage. Since the PM-flux
# linkage is not yet known, the minimum flux is set to 0.5 p.u. With the error of the
# PM-flux linkage, the rotor angle estimate drifts at standstill, so the rotor is
# accelerated to 0.5 p.u. immediately. The speed reference is set to zero at t = 0.6 s.
# The adaptation gain is chosen so that the estimate converges during the acceleration.
# With a slower adaptation, the remaining error would cause angle errors and torque
# oscillations at light load. The factor `c_q = 0.95` scales the q-axis flux linkage of
# the fitted model in the angle estimation, which gives a margin against an
# overestimated q-axis inductance, see :ref:`sm_obs_margin`.


def create_ctrl(
    fit: utils.SaturationModelPMSyRM,
    cfg: control.FluxVectorControllerCfg,
    theta_m: float,
    i_s_ab: complex,
) -> control.VectorControlSystem:
    """Create FVC, its observer initialized with the angle and the current."""
    est_par = control.SaturatedSynchronousMachinePars(
        n_p=2, R_s=R_s, psi_s_dq_fcn=flux_map(fit)
    )
    vector_ctrl = control.FluxVectorController(est_par, cfg)
    vector_ctrl.observer.flux_observer.initialize(theta_m, i_s_ab)
    speed_ctrl = control.SpeedController(J=0.05, alpha_s=2 * pi * 4)
    return control.VectorControlSystem(vector_ctrl, speed_ctrl, control.PWM(d_err=err))


cfg = control.FluxVectorControllerCfg(
    i_s_max=1.5 * base.i,
    psi_s_min=0.5 * base.psi,
    J=0.05,
    alpha_i=0,
    alpha_o=2 * pi * 8,
    k_f=lambda w_m: max(0.2 * (abs(w_m) - 0.2 * base.w), 0),
    c_q=0.95,
    sensorless=True,
    T_s=T_s,
)
ctrl = create_ctrl(fit, cfg, theta_d, 0j)
ctrl.set_speed_ref(lambda t: (t < 0.6) * 0.5 * base.w_M)
mdl = create_model(init=mdl)
res_pm = model.Simulation(mdl, ctrl).simulate(t_stop=1)

# %%
# Plot the PM-flux linkage estimate. The value at no load, before the deceleration at
# t = 0.6 s, is taken as the PM-flux linkage, since at nonzero torque, the errors of the
# flux map affect the estimate.

plt.figure()
plt.axhline(par.psi_f / base.psi, color="k", linestyle=":", label=r"$\psi_\mathrm{f}$")
plt.plot(
    res_pm.ctrl.t,
    res_pm.ctrl.fbk.psi_f / base.psi,
    ds="steps-post",
    label=r"$\hat{\psi}_\mathrm{f}$",
)
plt.xlabel("Time (s)")
plt.ylabel("Flux linkage (p.u.)")
plt.legend()
plt.xlim(0, 1)
plt.show()
psi_f = res_pm.ctrl.fbk.psi_f[res_pm.ctrl.t < 0.6][-1]
print(f"PM-flux linkage: {psi_f:.3f} Vs (actual {par.psi_f:.3f} Vs)")

# %%
# Compute the samples with the estimated PM-flux linkage, and fit the model again.
# Compare its flux map with the measured data, which were not used in the fit, within
# the current range of the tests (every 4 A within 20 A).

data = commissioning.get_pulse_test_data(res_tests.ctrl, R_s, psi_f=psi_f)
fit = commissioning.fit_pmsyrm_saturation_model(data.i_s_dq, data.psi_s_dq)
meas = np.load(p.parent / "data/baldor_400rpm_map.npz")
meas_flux_map = utils.MagneticModel(
    meas["i_s_dq"][::2, 3:-3:2], meas["psi_s_dq"][::2, 3:-3:2]
)
commissioning.plot_flux_map_comparison(flux_map(fit), meas_flux_map, base)

# %%
# Simulate sensorless FVC without the PM-flux adaptation and without the minimum flux,
# using the refitted model, which includes the estimated PM-flux linkage. The simulation
# continues from the state of the machine and the mechanics at the end of the PM-flux
# run, with the time starting from zero. The observer is initialized with its rotor
# angle estimate and the measured current at the end of the run. The rotor is at
# standstill until the speed reference step at t = 0.2 s.

fbk = res_pm.ctrl.fbk
i_s_ab = fbk.i_s[-1] * np.exp(1j * fbk.theta_c[-1])
cfg = replace(cfg, k_f=None, psi_s_min=None)
ctrl = create_ctrl(fit, cfg, fbk.theta_m[-1], i_s_ab)
ctrl.set_speed_ref(lambda t: (t > 0.2) * 0.5 * base.w_M)
mdl = create_model(init=mdl)
mdl.mechanics.set_external_load_torque(lambda t: (t > 1) * 0.7 * nom.tau)
res = model.Simulation(mdl, ctrl).simulate(t_stop=1.6)
utils.plot(res, base)

# %%
# .. rubric:: References
#
# .. [#Bed2015] Bedetti, Calligaro, Petrella, "Self-commissioning of inverter dead-time
#    compensation by multiple linear regression based on a physical model," IEEE Trans.
#    Ind. Appl., 2015, https://doi.org/10.1109/TIA.2015.2436882
#
# .. [#Hin2017] Hinkkanen, Pescetto, Mölsä, Saarakkala, Pellegrino, Bojoi, "Sensorless
#    self-commissioning of synchronous reluctance motors at standstill without rotor
#    locking," IEEE Trans. Ind. Appl., 2017, https://doi.org/10.1109/TIA.2016.2644624
#
# .. [#Lel2024] Lelli, Hinkkanen, Giulii Capponi, "A saturation model based on a
#    simplified equivalent magnetic circuit for permanent magnet machines," Proc. ICEM,
#    2024, https://doi.org/10.1109/ICEM60801.2024.10700403
#
# .. [#Tuo2018] Tuovinen, Awan, Kukkola, Saarakkala, Hinkkanen, "Permanent-magnet flux
#    adaptation for sensorless synchronous motor drives," Proc. IEEE SLED, 2018,
#    https://doi.org/10.1109/SLED.2018.8485899
#
# .. [#Li2026] Li, Foissner, Martin, Piippo, Hinkkanen, "Gradient networks for magnetic
#    modeling of synchronous machines," 2026, https://arxiv.org/abs/2602.14947
