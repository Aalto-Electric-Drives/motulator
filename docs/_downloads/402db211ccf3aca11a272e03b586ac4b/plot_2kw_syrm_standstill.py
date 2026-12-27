"""
2.2-kW saturated SyRM, standstill identification, FVC
=====================================================

This example simulates the standstill identification of a 2.2-kW synchronous
reluctance machine (SyRM) with a free shaft [#Hin2017]_, whose data, test voltages, and
current limits are taken from the same paper. After the d axis is located from the
saliency, the stator resistance and the voltage error of the converter are identified
[#Bed2015]_, and a saturation model is fitted to the flux linkages of bipolar voltage
pulse tests. The identified model is used in sensorless flux-vector control (FVC).

"""

# %%
from dataclasses import asdict
from math import pi

import matplotlib.pyplot as plt
import numpy as np

import motulator.drive.control.sm as control
from motulator.common.utils import wrap
from motulator.drive import commissioning, model, utils

nom = utils.NominalValues(U=400, I=5.1, f=50, P=2.2e3, tau=2.2e3 / (2 * pi * 1500 / 60))
base = utils.BaseValues.from_nominal(nom, n_p=2)

# %%
# Configure the system model. The friction is omitted, and the initial rotor angle is
# unknown to the control system. The converter has a dead time and a threshold voltage,
# whose voltage error is reduced at low currents by the output capacitance of the legs,
# see :doc:`/drive_examples/commissioning/plot_6kw_im_leakage_standstill`. The tests and
# the control use the same sampling period.

curr_map = utils.SaturationModelSyRM(
    a_d0=2.41, a_dd=1.47, S=5, a_q0=12.8, a_qq=17.0, T=1, a_dq=13.2, U=1, V=0
)
par = model.SaturatedSynchronousMachinePars(n_p=2, R_s=3.6, i_s_dq_fcn=curr_map)
T_s = 100e-6  # Sampling period (s) of the control system


def create_model(init: model.Drive | None = None) -> model.Drive:
    """Create the system model, in the state of the model `init` if given."""
    mdl = model.Drive(
        model.SynchronousMachine(par),
        model.MechanicalSystem(J=0.007),
        model.VoltageSourceConverter(
            u_dc=540,
            modulator=model.ZOH(t_d=2e-6),
            u_th=1.0,
            sign=utils.SmoothSign(0.03 * base.i),
        ),
    )
    if init is None:
        mdl.machine.state.theta_m = 1.0  # Electrical rotor angle (rad)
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
    ctrl = commissioning.StandstillTestControlSystem(test_ctrl, pwm=pwm)
    sim = model.Simulation(mdl, ctrl, show_progress=False)
    return sim.simulate(t_stop=mdl.t0 + duration)


# %%
# Estimate the direction of the d axis by means of pulse tests along the α and β axes.
# The tests locate the d axis, i.e., the direction of the maximum incremental
# inductance, modulo π. Limiting the current to 0.03 p.u. keeps the rotor of low inertia
# nearly still and makes the resistive voltage drop negligible.

i_max = 0.03 * base.i
tests = [
    commissioning.PulseTest(u_d=200, i_d_max=i_max),
    commissioning.PulseTest(u_q=200, i_q_max=i_max),
]
test_ctrl = commissioning.PulseTestController(tests, T_s=T_s)
res = simulate(test_ctrl, 0.1)
data = commissioning.get_pulse_test_data(res.ctrl, R_s=0)
theta_d = commissioning.estimate_d_axis(data)
theta_m = (mdl.machine.state.theta_m.real + pi / 2) % pi - pi / 2  # Modulo π
print(f"d axis: {np.degrees(theta_d):.2f}° (actual {np.degrees(theta_m):.2f}°)")

# %%
# Identify the stator resistance and the voltage error of the converter from the DC
# voltages of a current staircase along the estimated d axis, where the current
# produces no torque.

steps = [
    commissioning.CurrentStep(i_s * base.i, 0.1)
    for i_s in (0.02, 0.05, 0.1, 0.2, 0.5, 1.0, 0)
]
test_ctrl = commissioning.SingleAxisTestController(
    steps, L=base.L, theta=theta_d, T_s=T_s
)
res = simulate(test_ctrl, test_ctrl.duration)
dc = commissioning.get_dc_step_data(res.ctrl)
R_s, err = commissioning.fit_converter_voltage_error(dc.i_s, dc.u_s)
print(f"R_s: {R_s:.2f} Ω (actual {par.R_s}), u_delta: {err.u_delta:.2f} V")

# %%
# Simulate the tests in the coordinates fixed to the estimated d axis. The voltage error
# of the converter is compensated for.

tests = [
    commissioning.PulseTest(u_d=200, i_d_max=20),
    commissioning.PulseTest(u_q=200, i_q_max=14),
    commissioning.PulseTest(u_d=200, u_q=200, i_d_max=20, i_q_max=8),
]
test_ctrl = commissioning.PulseTestController(tests, theta=theta_d, T_s=T_s)
res = simulate(test_ctrl, 0.25, err)

# %%
# Compute the samples of the complete cycles and plot the tests. The torque turns the
# rotor, since the q axis is an unstable equilibrium for the current along it. The
# rotor angle is therefore solved from the equation of motion, the inertia being known,
# and the samples are transformed to rotor coordinates.

data = commissioning.get_pulse_test_data(res.ctrl, R_s, n_p=2, J=0.007)
commissioning.plot_pulse_tests(res, data, base)
plt.show()

# %%
# Fit the saturation model to the samples.

fit = commissioning.fit_saturation_model(data.i_s_dq, data.psi_s_dq)
for name, actual in asdict(curr_map).items():
    print(f"{name}: {getattr(fit, name):.3g} (actual {actual:.3g})")

# %%
# Compare the flux map of the fitted model with that of the actual model within the
# current range of the tests.

psi_d_range = np.linspace(-2 * base.psi, 2 * base.psi, 256)
psi_q_range = np.linspace(-base.psi, base.psi, 256)
flux_map = fit.as_magnetic_model(psi_d_range, psi_q_range).invert()
act_flux_map = curr_map.as_magnetic_model(psi_d_range, psi_q_range).invert(
    np.linspace(-20, 20, 11), np.linspace(-12, 12, 7)
)
commissioning.plot_flux_map_comparison(flux_map, act_flux_map, base)
plt.show()

# %%
# Simulate sensorless FVC using the identified model. The simulation continues from the
# actual state of the machine and the mechanics at the end of the tests, where the rotor
# rotates slowly, since the friction is omitted. The observer is initialized with the
# estimated rotor angle at the end of the tests, solved from the equation of motion.

theta_m = wrap(mdl.machine.state.theta_m.real)
theta_m_end = wrap(data.theta_m_end)
print(
    f"Rotor angle: {np.degrees(theta_m_end):.2f}° (actual {np.degrees(theta_m):.2f}°)"
)
est_par = control.SaturatedSynchronousMachinePars(n_p=2, R_s=R_s, psi_s_dq_fcn=flux_map)
reference_gen = control.ReferenceGenerator(
    est_par, i_s_max=1.5 * base.i, psi_s_min=0.5 * base.psi
)
observer = control.SpeedFluxObserver(est_par, T_s=T_s)
observer.flux_observer.initialize(data.theta_m_end, 0j)
vector_ctrl = control.FluxVectorController(
    est_par, reference_gen, observer=observer, T_s=T_s
)
speed_ctrl = control.SpeedController(J=0.007, alpha_s=2 * np.pi * 4)
ctrl = control.VectorControlSystem(vector_ctrl, speed_ctrl, pwm=control.PWM(d_err=err))
ctrl.set_speed_ref(lambda t: (t > 0.1) * base.w_M)
mdl = create_model(init=mdl)
mdl.mechanics.set_external_load_torque(lambda t: (t > 0.5) * nom.tau)
res = model.Simulation(mdl, ctrl).simulate(t_stop=1)
utils.plot(res, base)
plt.show()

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
