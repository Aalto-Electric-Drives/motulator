"""
5.1-kW saturated PM-SyRM, CVC
=============================

This example simulates sensorless current-vector control (CVC) of a saturated 5.1-kW
permanent-magnet synchronous reluctance machine (PM-SyRM). The flux maps of this example
machine, known as THOR, are from the SyR-e project:

    https://github.com/SyR-e/syre_public

The SyR-e project has been licensed under the Apache License, Version 2.0. We
acknowledge the developers of the SyR-e project. This example reads the file
`examples/drive/data/thor.mat`, so run it in a clone of the repository. The file has
only the flux maps of the original file.

The control system takes the saturation into account. This example also demonstrates the
mechanical-model-based speed observer [#Lor1991]_, which avoids the lag of the speed
estimate in accelerations.

"""

# %%
from math import pi
from pathlib import Path

import matplotlib.pyplot as plt

import motulator.drive.control.sm as control
from motulator.drive import model, utils

nom = utils.NominalValues(U=220, I=15.6, f=85, P=5.07e3, tau=19)
base = utils.BaseValues.from_nominal(nom, n_p=2)

# %%
# Load and plot the flux maps.

# Get the path of the MATLAB file and load the FEM data
p = Path(__file__).resolve().parent if "__file__" in globals() else Path.cwd()
fem_flux_map = utils.import_syre_data(p.parent / "data" / "thor.mat")
utils.plot_map(fem_flux_map, "d", base, lims={"x": (-2, 2), "y": (-2, 2)})
utils.plot_map(fem_flux_map, "q", base, lims={"x": (-2, 2), "y": (-2, 2)})
plt.show()

# %%
# Configure the system model.

fem_curr_map = fem_flux_map.invert()
par = model.SaturatedSynchronousMachinePars(n_p=2, R_s=0.2, i_s_dq_fcn=fem_curr_map)
machine = model.SynchronousMachine(par)
k = 0.1 * nom.tau / base.w_M**2  # Quadratic load torque profile
mechanics = model.MechanicalSystem(J=2 * 0.0042, B_L=lambda w_M: k * abs(w_M))
converter = model.VoltageSourceConverter(u_dc=310)
mdl = model.Drive(machine, mechanics, converter)

# %%
# Configure the control system. Since the inertia estimate `J` is given to the observer,
# the mechanical-model-based speed observer is used.

est_par = control.SaturatedSynchronousMachinePars(
    n_p=2, R_s=0.2, psi_s_dq_fcn=fem_flux_map
)
reference_gen = control.ReferenceGenerator(est_par, i_s_max=2 * base.i)
observer = control.SpeedFluxObserver(est_par, J=2 * 0.0042)
vector_ctrl = control.CurrentVectorController(est_par, reference_gen, observer=observer)
speed_ctrl = control.SpeedController(J=2 * 0.0042, alpha_s=2 * pi * 4)
ctrl = control.VectorControlSystem(vector_ctrl, speed_ctrl)


# %%
# Plot the control loci.

# sphinx_gallery_thumbnail_number = 4
i_s_vals = [1, 1.5, 2]  # Current values for the plots
mc = utils.MachineCharacteristics(est_par, i_s_vals, base)
mc.plot_flux_vs_torque()
mc.plot_current_vs_torque()
mc.plot_current_loci()
mc.plot_flux_loci()
plt.show()

# %%
# Set the speed reference and the external load torque.

ctrl.set_speed_ref(lambda t: (t > 0.2) * 2 * base.w_M)
mdl.mechanics.set_external_load_torque(lambda t: (t > 0.8) * 0.4 * nom.tau)

# %%
# Simulate and plot the results in per-unit values.

sim = model.Simulation(mdl, ctrl)
res = sim.simulate(t_stop=1.4)
utils.plot(res, base)
plt.show()

# %%
# .. rubric:: References
#
# .. [#Lor1991] Lorenz, Van Patten, "High-resolution velocity estimation for
#    all-digital, AC servo drives," IEEE Trans. Ind. Appl., 1991,
#    https://doi.org/10.1109/28.85485
