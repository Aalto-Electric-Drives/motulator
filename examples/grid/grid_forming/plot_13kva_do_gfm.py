"""
12.5-kVA, DO-GFM
================

This example simulates a 12.5-kVA disturbance-observer-based grid-forming (DO-GFM)
converter, connected to a weak grid. The converter output voltage and the active power
are directly controlled. Grid synchronization is provided by the disturbance observer.
Transparent current control is used for current limitation. The simulation is continued
with a grid-voltage sag.

"""

# %%
import matplotlib.pyplot as plt

from motulator.grid import control, model, utils

nom = utils.NominalValues(U=400, I=18, f=50, P=12.5e3)
base = utils.BaseValues.from_nominal(nom)

# %%
# Configure the system model.

ac_filter = model.LFilter(L_f=0.15 * base.L, R_f=0.05 * base.Z, L_g=0.74 * base.L)
ac_source = model.ThreePhaseSource(w_g=base.w, e_g=base.u)
converter = model.VoltageSourceConverter(u_dc=650)
mdl = model.GridConverterSystem(converter, ac_filter, ac_source)

# %%
# Configure the control system. The controller consists of a reference generator and a
# disturbance observer, which share the parameter estimates.

est_par = control.GridConverterPars(
    L=0.35 * base.L, R=0.05 * base.Z, u_nom=base.u, w_nom=base.w
)
reference_gen = control.GridFormingReferenceGenerator(
    est_par, i_max=1.3 * base.i, alpha_p=0.6 * base.w
)
observer = control.DisturbanceObserver(est_par)
inner_ctrl = control.ObserverBasedGridController(est_par, reference_gen, observer)
ctrl = control.GridConverterControlSystem(inner_ctrl)

# %%
# Set the references for converter output voltage magnitude and active power.

ctrl.set_ac_voltage_ref(base.u)
ctrl.set_power_ref(
    lambda t: ((t > 0.2) / 3 + (t > 0.5) / 3 + (t > 0.8) / 3 - (t > 1.2)) * nom.P
)

# Uncomment line below to simulate operation in rectifier mode
# ctrl.set_power_ref(lambda t: ((t > 0.2) - (t > 0.7) * 2 + (t > 1.2)) * nom.P)

# %%
# Simulate and plot the results in per-unit values.

sim = model.Simulation(mdl, ctrl)
res = sim.simulate(t_stop=1.4)
utils.plot_control_signals(res, base)
utils.plot_grid_waveforms(res, base)
plt.show()

# %%
# Continue the simulation with a grid-voltage sag. The grid voltage drops to 0.5 p.u. at
# t = 1.8 s and recovers at t = 2.4 s, while the active-power reference is the nominal
# power. The controller limits the reference to a realizable level, prioritizing the
# reactive current, similarly to [#Maa2026]_.

ac_source.e_g = lambda t: (1 - (t > 1.8) * 0.5 + (t > 2.4) * 0.5) * base.u
ctrl.set_power_ref(lambda t: (t > 1.5) * nom.P)
res = sim.simulate(t_stop=2.8)
utils.plot_control_signals(res, base, t_lims=(1.4, 2.8))
utils.plot_grid_waveforms(res, base, t_lims=(1.4, 2.8))
plt.show()

# %%
# .. rubric:: References
#
# .. [#Maa2026] Määttä, Hinkkanen, Nurminen, Karaca, Mourouvin, Kukkola, Harnefors,
#    "Disturbance-observer-based grid-forming control for unbalanced grids," 2026,
#    https://arxiv.org/abs/2608.11857
