"""
2.2-kW IM, standstill identification, FVC
=========================================

This example simulates the standstill identification [#Mol2021]_ of a 2.2-kW induction
machine (IM), whose parameters are based on the measured data in [#Qu2012]_. The phase
currents are measured with offsets and noise. The identified model is then used in
sensorless flux-vector control (FVC) in the field-weakening region.

"""

# %%
from math import pi

import matplotlib.pyplot as plt
import numpy as np

import motulator.drive.control.im as control
from motulator.drive import commissioning, model, utils

nom = utils.NominalValues(U=400, I=5, f=50, P=2.2e3, tau=14.6)
base = utils.BaseValues.from_nominal(nom, n_p=2)

# %%
# Configure the system model. The Γ model with main-flux saturation is used, and the
# cage is modeled by a resistance. The current sensors have offsets and white Gaussian
# noise, given per phase.

L_s = utils.StatorInductance(L_su=0.34, c=1 / 0.84, S=7)
par = model.InductionMachinePars(n_p=2, R_s=3.7, R_r=2.5, L_ell=0.023, L_s=L_s)


def create_model() -> model.Drive:
    """Create the system model."""
    i_c_sensor = model.Sensor(
        offset=[0.02 * base.i, -0.01 * base.i, 0.0],
        std=0.005 * base.i,
        rng=np.random.default_rng(seed=1),
    )
    return model.Drive(
        model.InductionMachine(par),
        model.MechanicalSystem(J=0.015),
        model.VoltageSourceConverter(u_dc=540),
        sensors=model.DriveSensors(i_c=i_c_sensor),
    )


# %%
# Simulate the tests. The integration time of 1 s is about seven rotor time constants.
# The flux-integration tests are run in both current directions to mitigate the effect
# of the current offsets. The first test is also preceded by a zero-current step, so
# that all the tests start from the same state.

tau = 1.0
steps = [commissioning.CurrentStep(0, 2 * tau)]
steps += [
    commissioning.CurrentStep(i, 2 * tau)
    for i_s in (0.15, 0.3, 0.5, 0.75, 1.0)
    for i in (i_s * base.i, 0, -i_s * base.i, 0)
]
steps += [commissioning.CurrentStep(0.4 * base.i, 2 * tau)]
steps += [
    commissioning.SinusoidalStep(f, 0.008 * base.psi * 2 * pi * f)
    for f in (10, 20, 40, 50, 80, 100)
]
test_ctrl = commissioning.SingleAxisTestController(steps, L=0.2 * base.L)
ctrl = commissioning.StandstillTestControlSystem(test_ctrl)
sim = model.Simulation(create_model(), ctrl)
res = sim.simulate(t_stop=test_ctrl.duration)
commissioning.plot_single_axis_tests(res, base)
plt.show()

# %%
# Fit the stator resistance and the saturable stator inductance.

data = commissioning.get_flux_integration_data(res.ctrl)
R_s = commissioning.fit_stator_resistance(data.i_s, data.u_s)
L_s_fit = commissioning.fit_stator_inductance(data.i_s, data.psi_s)
print(f"R_s: {R_s:.3f} Ω (actual {par.R_s})")
print(f"L_su: {1e3 * L_s_fit.L_su:.1f} mH (actual {1e3 * L_s.L_su:.1f} mH)")
print(f"c: {L_s_fit.c:.3f} Vs (actual {L_s.c:.3f}), S: {L_s_fit.S} (actual {L_s.S})")
commissioning.plot_stator_inductance(data, L_s_fit, base, L_s_act=L_s)
plt.show()

# %%
# The real part of the rotor-branch impedance does not depend on the frequency, so the
# cage is modeled by a resistance.

imp = commissioning.get_impedance_data(res.ctrl)
Z_0 = commissioning.rotor_branch_impedance(imp, R_s, L_s_fit)
cage_fit, L_ell = commissioning.fit_rotor_impedance(imp.f, Z_0, order=0)
print(f"R_r: {cage_fit.R[0]:.3f} Ω (actual {par.cage.R[0]})")
print(f"L_ell: {1e3 * L_ell:.2f} mH (actual {1e3 * par.L_ell})")
commissioning.plot_rotor_impedance(
    imp.f, Z_0, cage_fit, L_ell, base, cage_act=par.cage, L_ell_act=par.L_ell
)
plt.show()

# %%
# Simulate sensorless FVC using the identified model, with the mechanical-model-based
# speed observer.

est_par = model.InductionMachinePars(
    n_p=2, R_s=R_s, R_r=cage_fit, L_ell=L_ell, L_s=L_s_fit
)
reference_gen = control.FluxReferenceGenerator(
    est_par, psi_s_nom=0.95 * base.psi, i_s_max=1.5 * base.i
)
flux_torque_ctrl = control.FluxTorqueController(est_par, alpha_i=0)
observer = control.SpeedFluxObserver(est_par, J=0.015)
vector_ctrl = control.FluxVectorController(
    est_par, reference_gen, flux_torque_ctrl=flux_torque_ctrl, observer=observer
)
speed_ctrl = control.SpeedController(J=0.015, alpha_s=2 * pi * 4)
ctrl = control.VectorControlSystem(vector_ctrl, speed_ctrl)
ctrl.set_speed_ref(lambda t: (t > 0.2) * 2 * base.w_M)
mdl = create_model()
mdl.mechanics.set_external_load_torque(lambda t: (t > 0.8) * 0.5 * nom.tau)
res = model.Simulation(mdl, ctrl).simulate(t_stop=1.5)
utils.plot(res, base)
plt.show()

# %%
# .. rubric:: References
#
# .. [#Mol2021] Mölsä, Tiitinen, Saarakkala, Peretti, Hinkkanen, "Standstill
#    identification of an induction motor model including deep-bar and saturation
#    characteristics," IEEE Trans. Ind. Appl., 2021,
#    https://doi.org/10.1109/TIA.2021.3089458
#
# .. [#Qu2012] Qu, Ranta, Hinkkanen, Luomi, "Loss-minimizing flux level control of
#    induction motor drives," IEEE Trans. Ind. Appl., 2012,
#    https://doi.org/10.1109/TIA.2012.2190818
