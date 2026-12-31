"""
12.5-kVA, DO-GFM with mode switching
====================================

This example simulates a 12.5-kVA disturbance-observer-based grid-forming (DO-GFM)
converter [#Nur2024]_, connected to a strong grid. The converter operates first in the
grid-forming mode, then in the grid-following mode, and finally in the grid-forming mode
again. The mode is changed during the operation by replacing the reference generator.

"""

# %%
import matplotlib.pyplot as plt

from motulator.grid import control, model, utils

nom = utils.NominalValues(U=400, I=18, f=50, P=12.5e3)
base = utils.BaseValues.from_nominal(nom)

# %%
# Configure the system model.

ac_filter = model.LFilter(L_f=0.15 * base.L, R_f=0.05 * base.Z)
ac_source = model.ThreePhaseSource(w_g=base.w, e_g=base.u)
converter = model.VoltageSourceConverter(u_dc=650)
mdl = model.GridConverterSystem(converter, ac_filter, ac_source)

# %%
# Configure the control system. The reference generator selects the mode, and the modes
# share the disturbance observer. The inductance and resistance estimates equal the
# filter parameters.

est_par = control.GridConverterPars(
    L=0.15 * base.L, R=0.05 * base.Z, u_nom=base.u, w_nom=base.w
)
i_max, R_a = 1.3 * base.i, 0.2 * base.Z
forming_gen = control.GridFormingReferenceGenerator(est_par, i_max, R_a)
following_gen = control.GridFollowingReferenceGenerator(est_par, i_max, R_a)
observer = control.DisturbanceObserver(est_par)
inner_ctrl = control.ObserverBasedGridController(est_par, forming_gen, observer)
ctrl = control.GridConverterControlSystem(inner_ctrl)

# %%
# Simulate the grid-forming mode, in which the converter voltage magnitude and the
# active power are controlled.

ctrl.set_ac_voltage_ref(base.u)
ctrl.set_power_ref(nom.P)
sim = model.Simulation(mdl, ctrl)
sim.simulate(t_stop=0.2)

# %%
# Change to the grid-following mode at t = 0.2 s. The reactive power is then controlled
# instead of the voltage magnitude, and its reference is stepped at t = 0.4 s.

inner_ctrl.reference_gen = following_gen
ctrl.set_reactive_power_ref(lambda t: -(t > 0.4) * 0.8 * nom.P)
sim.simulate(t_stop=0.8)

# %%
# Return to the grid-forming mode at t = 0.8 s, and plot the results in per-unit values.

inner_ctrl.reference_gen = forming_gen
res = sim.simulate(t_stop=1.0)
utils.plot_control_signals(res, base)
plt.show()

# %%
# .. rubric:: References
#
# .. [#Nur2024] Nurminen, Mourouvin, Hinkkanen, Kukkola, "Multifunctional grid-forming
#    converter control based on a disturbance observer," IEEE Trans. Power Electron.,
#    2024, https://doi.org/10.1109/TPEL.2024.3433503
