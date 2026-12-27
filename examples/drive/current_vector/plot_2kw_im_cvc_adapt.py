"""
2.2-kW IM, CVC, stator resistance adaptation
============================================

This example simulates sensorless current-vector control (CVC) of a 2.2-kW induction
machine (IM) drive at low speeds. The stator resistance adaptation is enabled
[#Hin2010]_. The initial stator resistance estimate is 10% smaller than the actual
value. Under the rated load torque, the speed is slowly reversed. Without the
adaptation, the drive would lose stability during the speed reversal.

"""

# %%
from math import pi

import matplotlib.pyplot as plt
import numpy as np

import motulator.drive.control.im as control
from motulator.drive import model, utils

nom = utils.NominalValues(U=400, I=5, f=50, P=2.2e3, tau=14.6)
base = utils.BaseValues.from_nominal(nom, n_p=2)

# %%
# Configure the system model.

par = model.InductionMachineInvGammaPars(
    n_p=2, R_s=3.7, R_R=2.1, L_sgm=0.021, L_M=0.224
)
machine = model.InductionMachine(par)
mechanics = model.MechanicalSystem(J=0.015)
converter = model.VoltageSourceConverter(u_dc=540)
mdl = model.Drive(machine, mechanics, converter)

# %%
# Configure the control system.

est_par = model.InductionMachineInvGammaPars(
    n_p=2, R_s=0.9 * 3.7, R_R=2.1, L_sgm=0.021, L_M=0.224
)
reference_gen = control.CurrentReferenceGenerator(
    est_par, psi_s_nom=base.psi, i_s_max=1.5 * base.i
)
R_s_adaptation = control.StatorResistanceAdaptation(psi_r_min=0.5 * base.psi)
observer = control.SpeedFluxObserver(est_par, R_s_adaptation=R_s_adaptation)
vector_ctrl = control.CurrentVectorController(est_par, reference_gen, observer=observer)
speed_ctrl = control.SpeedController(J=0.015, alpha_s=2 * pi * 4)
ctrl = control.VectorControlSystem(vector_ctrl, speed_ctrl)

# %%
# Set the speed reference and the external load torque. The speed reference is reversed
# from 0.05 p.u. to -0.05 p.u. at 2-3 s.

ctrl.set_speed_ref(
    lambda t: 0.05 * base.w_M * np.interp(t, [0.1, 0.1, 2, 3], [0, 1, 1, -1])
)
mdl.mechanics.set_external_load_torque(lambda t: (t > 0.5) * nom.tau)

# %%
# Simulate and plot the results in per-unit values.

sim = model.Simulation(mdl, ctrl)
res = sim.simulate(t_stop=4)
utils.plot(res, base)
plt.show()

# %%
# Plot the actual and estimated stator resistances.

plt.figure()
plt.axhline(par.R_s / base.Z, color="k", linestyle=":", label=r"$R_\mathrm{s}$")
plt.plot(res.ctrl.t, res.ctrl.fbk.R_s / base.Z, label=r"$\hat{R}_\mathrm{s}$")
plt.xlabel("Time (s)")
plt.ylabel("Resistance (p.u.)")
plt.legend()
plt.xlim(0, 4)

plt.show()

# %%
# .. rubric:: References
#
# .. [#Hin2010] Hinkkanen, Harnefors, Luomi, "Reduced-order flux observers with
#    stator-resistance adaptation for speed-sensorless induction motor drives," IEEE
#    Trans. Power Electron., 2010, https://doi.org/10.1109/TPEL.2009.2039650
