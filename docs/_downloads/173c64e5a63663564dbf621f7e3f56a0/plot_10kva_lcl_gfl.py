"""
10-kVA, LCL filter, GFL
=======================

This example modifies :doc:`/grid_examples/grid_following/plot_10kva_gfl` by connecting
the converter to the grid through an LCL filter. The LCL-filter dynamics are not taken
into account in the control system.

"""

# %%
import matplotlib.pyplot as plt

from motulator.grid import control, model, utils

nom = utils.NominalValues(U=400, I=14.5, f=50, P=10e3)
base = utils.BaseValues.from_nominal(nom)

# %%
# Configure the system model.

ac_filter = model.LCLFilter(
    L_fc=0.073 * base.L, L_fg=0.073 * base.L, C_f=0.043 * base.C, u_f0_ab=base.u
)
ac_source = model.ThreePhaseSource(w_g=base.w, e_g=base.u)
converter = model.VoltageSourceConverter(u_dc=650)
mdl = model.GridConverterSystem(converter, ac_filter, ac_source)

# %%
# Configure the control system.

reference_gen = control.CurrentReferenceGenerator(i_max=1.5 * base.i)
current_ctrl = control.CurrentController(L=0.073 * base.L)
inner_ctrl = control.CurrentVectorController(reference_gen, current_ctrl, T_s=100e-6)
ctrl = control.GridConverterControlSystem(inner_ctrl)


# %%
# Set the active and reactive power references.

ctrl.set_power_ref(lambda t: (t > 0.02) * 5e3)
ctrl.set_reactive_power_ref(lambda t: (t > 0.04) * 4e3)

# %%
# Simulate and plot the results in per-unit values.

sim = model.Simulation(mdl, ctrl)
res = sim.simulate(t_stop=0.08)
utils.plot_control_signals(res, base)
utils.plot_grid_waveforms(res, base)
plt.show()
