"""
10-kVA, GFL
===========

This example simulates a 10-kVA grid-following (GFL) converter connected to an L filter
and a strong grid. The control system includes a phase-locked loop (PLL) to synchronize
with the grid, a current reference generator, and a PI-based current controller.

"""

# %%
import matplotlib.pyplot as plt

from motulator.grid import control, model, utils

nom = utils.NominalValues(U=400, I=14.5, f=50, P=10e3)
base = utils.BaseValues.from_nominal(nom)

# %%
# Configure the system model.

ac_filter = model.LFilter(L_f=0.2 * base.L)
ac_source = model.ThreePhaseSource(w_g=base.w, e_g=base.u)
converter = model.VoltageSourceConverter(u_dc=650)
mdl = model.GridConverterSystem(converter, ac_filter, ac_source)

# %%
# Configure the control system.

reference_gen = control.CurrentReferenceGenerator(i_max=1.5 * base.i)
current_ctrl = control.CurrentController(L=0.2 * base.L)
inner_ctrl = control.CurrentVectorController(reference_gen, current_ctrl)
ctrl = control.GridConverterControlSystem(inner_ctrl)

# %%
# Set the active and reactive power references.

ctrl.set_power_ref(lambda t: (t > 0.02) * 5e3)
ctrl.set_reactive_power_ref(lambda t: (t > 0.04) * 4e3)

# Uncomment lines below to simulate an unbalanced fault (add negative sequence)
# from math import pi
# mdl.ac_source.e_g = 0.75 * base.u
# mdl.ac_source.e_g_neg = 0.25 * base.u
# mdl.ac_source.phi_neg = -pi / 3

# %%
# Simulate and plot the results in per-unit values.

sim = model.Simulation(mdl, ctrl)
res = sim.simulate(t_stop=0.08)
utils.plot_control_signals(res, base)
utils.plot_grid_waveforms(res, base, plot_pcc_voltage=False)
plt.show()
