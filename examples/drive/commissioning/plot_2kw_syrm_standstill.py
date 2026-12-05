"""
2.2-kW saturated SyRM, standstill identification, FVC
=====================================================

This example simulates the standstill identification of the saturation characteristics
of a 2.2-kW synchronous reluctance machine (SyRM) [#Hin2017]_. The machine data, the
test voltages, and the current limits are taken from the same paper. The shaft is free,
and no motion sensor is used. First, the direction of the d axis is estimated from the
saliency at low currents. Then, the machine is fed with bipolar voltage pulses, first
along the d axis, then along the q axis, and finally along both axes. The stator flux
linkage is computed by integrating the induced voltage, and an algebraic saturation
model is fitted to the current and flux linkage samples by means of linear least
squares. The fitted model and the identified resistance are then used in sensorless
flux-vector control (FVC).

"""

# %%
from dataclasses import asdict
from math import pi

import numpy as np

import motulator.drive.control.sm as control
from motulator.drive import commissioning, model, utils

# %%
# Compute base values based on the nominal values. The nominal speed is 1500 r/min.

# Four poles and 50 Hz are assumed based on the nominal speed
nom = utils.NominalValues(U=400, I=5.1, f=50, P=2.2e3, tau=2.2e3 / (2 * pi * 1500 / 60))
base = utils.BaseValues.from_nominal(nom, n_p=2)

# %%
# Configure the system model. The friction is omitted. The initial rotor angle is
# unknown to the control system.

curr_map = utils.SaturationModelSyRM(
    a_d0=2.41, a_dd=1.47, S=5, a_q0=12.8, a_qq=17.0, T=1, a_dq=13.2, U=1, V=0
)
par = model.SaturatedSynchronousMachinePars(n_p=2, R_s=3.6, i_s_dq_fcn=curr_map)


def create_model(init: model.Drive | None = None) -> model.Drive:
    """Create the system model, in the state of the model `init` if given."""
    mdl = model.Drive(
        model.SynchronousMachine(par),
        model.MechanicalSystem(J=0.007),
        model.VoltageSourceConverter(u_dc=540),
    )
    if init is None:
        mdl.machine.state.theta_m = 1.0  # Electrical rotor angle (rad)
    else:
        mdl.machine.state.theta_m = init.machine.state.theta_m
        mdl.machine.state.psi_s_dq = init.machine.state.psi_s_dq
        mdl.mechanics.state.w_M = init.mechanics.state.w_M
    return mdl


mdl = create_model()


def simulate(
    ctrl: commissioning.StandstillTestControlSystem, duration: float
) -> model.SimulationResults:
    """Continue the simulation of the tests with the given control system."""
    sim = model.Simulation(mdl, ctrl, show_progress=False, t_start=mdl.t0)
    return sim.simulate(t_stop=mdl.t0 + duration)


# %%
# Estimate the direction of the d axis by means of pulse tests along the α and β axes.
# The d axis is the direction of the maximum incremental inductance, and its angle is
# determined modulo π. The current limits are 0.03 p.u., since the torque, which is
# proportional to the square of the current, would turn the rotor of low inertia at
# higher currents, which would leave the rotor rotating in the following tests.


def estimate_angle() -> float:
    """Estimate the angle of the d axis."""
    i_max = 0.03 * base.i
    tests = [
        commissioning.PulseTest(u_d=200, i_d_max=i_max),
        commissioning.PulseTest(u_q=200, i_q_max=i_max),
    ]
    test_ctrl = commissioning.PulseTestController(tests, T_s=100e-6)
    theta_m = [mdl.machine.state.theta_m.real]  # Actual angle at the start and the end
    res = simulate(commissioning.StandstillTestControlSystem(test_ctrl), 0.1)
    theta_m.append(mdl.machine.state.theta_m.real)
    theta_d = commissioning.estimate_d_axis(commissioning.get_pulse_test_data(res.ctrl))
    a, b = np.degrees((np.array(theta_m) + pi / 2) % pi - pi / 2)  # Modulo π
    print(f"d axis: {np.degrees(theta_d):.2f}° (actual from {a:.2f}° to {b:.2f}°)")
    return theta_d


theta_d = estimate_angle()

# %%
# Simulate the tests in the coordinates fixed to the estimated d axis.

tests = [
    commissioning.PulseTest(u_d=200, i_d_max=20),
    commissioning.PulseTest(u_q=200, i_q_max=14),
    commissioning.PulseTest(u_d=200, u_q=200, i_d_max=20, i_q_max=8),
]
test_ctrl = commissioning.PulseTestController(tests, T_s=100e-6, theta=theta_d)
res = simulate(commissioning.StandstillTestControlSystem(test_ctrl), 0.25)

# %%
# Compute the samples of the complete cycles, the resistance being solved from the
# energy balance of the tests, and plot the tests. The torque turns the rotor, since
# the q axis is an unstable equilibrium for the current along it. The rotor angle is
# therefore solved from the equation of motion, the inertia being known, and the
# samples are transformed to rotor coordinates.

data = commissioning.get_pulse_test_data(res.ctrl, n_p=2, J=0.007)
print(f"Resistance: {data.R_s:.2f} Ω")
commissioning.plot_pulse_tests(res, data, base)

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

# %%
# Estimate the direction of the d axis again, since the tests have turned the rotor.
# The tests leave the rotor rotating slowly, since the friction is omitted, so the
# actual angle is given at the start and the end of the estimation. Simulate sensorless
# FVC using the fitted model and the identified resistance, starting from the state of
# the machine and the mechanics at the end of the estimation. The rotor angle estimate
# of the observer is initialized with the estimated angle of the d axis.

theta_d = estimate_angle()
est_par = control.SaturatedSynchronousMachinePars(
    n_p=2, R_s=data.R_s, psi_s_dq_fcn=flux_map
)
cfg = control.FluxVectorControllerCfg(
    i_s_max=1.5 * base.i, psi_s_min=0.5 * base.psi, sensorless=True, T_s=100e-6
)
vector_ctrl = control.FluxVectorController(est_par, cfg)
vector_ctrl.observer.flux_observer.initialize(theta_d, 0j)
speed_ctrl = control.SpeedController(J=0.007, alpha_s=2 * np.pi * 4)
ctrl = control.VectorControlSystem(vector_ctrl, speed_ctrl)
ctrl.set_speed_ref(lambda t: (t > 0.1) * base.w_M)
mdl = create_model(init=mdl)
mdl.mechanics.set_external_load_torque(lambda t: (t > 0.5) * nom.tau)
sim = model.Simulation(mdl, ctrl)
res = sim.simulate(t_stop=1)
utils.plot(res, base)

# %%
# .. rubric:: References
#
# .. [#Hin2017] Hinkkanen, Pescetto, Mölsä, Saarakkala, Pellegrino, Bojoi, "Sensorless
#    self-commissioning of synchronous reluctance motors at standstill without rotor
#    locking," IEEE Trans. Ind. Appl., 2017, https://doi.org/10.1109/TIA.2016.2644624
